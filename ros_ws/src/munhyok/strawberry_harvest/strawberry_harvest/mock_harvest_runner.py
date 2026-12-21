"""End-to-end Step 1 runner:
  Scan Pose sweep -> multi-frame /vision/get_grasp_point median fusion
  -> foreground-filtered /depth stem refinement -> /motion/harvest_stem.

Works identically with BOTH mock_grasp_point_server and Hoteasik's live grasp_point_detector.py.
"""

from __future__ import annotations

import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64
from strawberry_harvest_msgs.action import HarvestStem
from strawberry_msgs.srv import GetGraspPoint
from tf2_ros import Buffer, TransformException, TransformListener

from strawberry_harvest.depth_refiner import (
    fuse_grasp_frames,
    refine_stem_depth_foreground,
    tf_to_matrix,
)
from strawberry_harvest.m0609_kinematics import ARM_JOINTS, build_horizontal_approach_quat


def _depth_msg_to_meters(msg: Image) -> np.ndarray | None:
    if msg.encoding == "32FC1":
        dtype, scale = np.float32, 1.0
    elif msg.encoding == "16UC1":
        dtype, scale = np.uint16, 0.001
    else:
        return None
    item = np.dtype(dtype).itemsize
    img = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // item)
    return img[:, : msg.width].astype(np.float64) * scale


class MockHarvestRunner(Node):
    def __init__(self) -> None:
        super().__init__("mock_harvest_runner")
        self.declare_parameter("min_ripeness", 0.5)
        self.declare_parameter("move_to_scan_pose", True)
        self.declare_parameter("scan_settle_sec", 1.2)
        self.declare_parameter("fusion_samples", 3)
        self.declare_parameter("fusion_interval_sec", 0.15)
        self.declare_parameter("enable_fg_depth_refine", True)
        self.declare_parameter("stem_probe_z_offset_m", 0.020)
        self.declare_parameter("base_frame", "m0609_base")
        self.declare_parameter("camera_frame", "sim_camera")
        # Close-range (~28 cm) scan poses (deg): starts dead-center on [0.47, 0, 0.42], then sweeps 0.35 -> 0.28 -> 0.51 m
        self.declare_parameter(
            "scan_sweep_poses_deg",
            [
                0.0, -66.0, 138.0, 0.0, 26.0, 90.0,
                0.0, -70.0, 140.0, 0.0, 34.0, 90.0,
                0.0, -74.0, 142.0, 0.0, 42.0, 90.0,
                0.0, -62.0, 134.0, 0.0, 18.0, 90.0,
            ],
        )

        self._current_arm: np.ndarray | None = None
        self._latest_depth: Image | None = None
        self._camera_k: np.ndarray | None = None

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._pub_arm = self.create_publisher(JointState, "/adapter/arm_joint_target", 10)
        self._pub_gripper = self.create_publisher(Float64, "/adapter/gripper_joint_target", 10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self.create_subscription(Image, "/depth", self._on_depth, 10)
        self.create_subscription(CameraInfo, "/camera_info", self._on_camera_info, 10)

        self._grasp_client = self.create_client(GetGraspPoint, "/vision/get_grasp_point")
        self._harvest_client = ActionClient(self, HarvestStem, "/motion/harvest_stem")

    def _on_joint_states(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        if all(j in name_to_pos for j in ARM_JOINTS):
            self._current_arm = np.array([float(name_to_pos[j]) for j in ARM_JOINTS], dtype=float)

    def _on_depth(self, msg: Image) -> None:
        self._latest_depth = msg

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self._camera_k = np.array(msg.k, dtype=float).reshape(3, 3)

    def _spin_sleep(self, duration_sec: float) -> None:
        t0 = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t0) < duration_sec:
            rclpy.spin_once(self, timeout_sec=0.03)
            time.sleep(0.02)

    def _move_to_pose_deg(self, pose_deg: list[float], label: str) -> None:
        t0 = time.monotonic()
        while rclpy.ok() and self._current_arm is None and (time.monotonic() - t0) < 3.0:
            rclpy.spin_once(self, timeout_sec=0.05)

        q_start = np.zeros(6) if self._current_arm is None else self._current_arm.copy()
        q_scan = np.radians(pose_deg)
        settle_sec = float(self.get_parameter("scan_settle_sec").value)

        self.get_logger().info(f"[{label}] Moving to Scan Pose (deg): {np.round(pose_deg, 1)}")
        self._pub_gripper.publish(Float64(data=0.0))
        steps = 45
        for i in range(1, steps + 1):
            frac = i / float(steps)
            q_cmd = q_start * (1.0 - frac) + q_scan * frac
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(ARM_JOINTS)
            msg.position = [float(v) for v in q_cmd]
            self._pub_arm.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.02)

        self.get_logger().info(f"[{label}] Settling {settle_sec:.1f}s for RGB-D + TF...")
        self._spin_sleep(settle_sec)

    def _query_grasp_points(self) -> GetGraspPoint.Response | None:
        req = GetGraspPoint.Request()
        req.scan_trigger = True
        req.min_ripeness = float(self.get_parameter("min_ripeness").value)
        future = self._grasp_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        return future.result()

    def _collect_and_fuse(self, first_res: GetGraspPoint.Response):
        n_samples = max(1, int(self.get_parameter("fusion_samples").value))
        interval = float(self.get_parameter("fusion_interval_sec").value)

        responses = [first_res]
        for _ in range(n_samples - 1):
            self._spin_sleep(interval)
            r = self._query_grasp_points()
            if r is not None and r.success:
                responses.append(r)

        batches = []
        for r in responses:
            batch = []
            for bid, pt, conf, rip in zip(
                r.berry_ids, r.grasp_points, r.confidences, r.ripeness_scores
            ):
                xyz = np.array([pt.point.x, pt.point.y, pt.point.z], dtype=float)
                batch.append((bid, xyz, float(conf), float(rip)))
            batches.append(batch)

        fused = fuse_grasp_frames(batches, match_radius_m=0.025)

        # Optional foreground-filtered /depth refinement at the Scan Pose (before moving arm!)
        if (
            bool(self.get_parameter("enable_fg_depth_refine").value)
            and self._latest_depth is not None
            and self._camera_k is not None
        ):
            depth_m = _depth_msg_to_meters(self._latest_depth)
            base_frame = str(self.get_parameter("base_frame").value)
            cam_frame = self._latest_depth.header.frame_id or str(self.get_parameter("camera_frame").value)
            probe_z = float(self.get_parameter("stem_probe_z_offset_m").value)
            try:
                tf = self._tf_buffer.lookup_transform(
                    base_frame, cam_frame, rclpy.time.Time(), Duration(seconds=0.2)
                )
                tr = tf.transform.translation
                ro = tf.transform.rotation
                T_base_cam = tf_to_matrix(tr.x, tr.y, tr.z, ro.x, ro.y, ro.z, ro.w)
                if depth_m is not None:
                    for t in fused:
                        refined, ok, detail = refine_stem_depth_foreground(
                            t.xyz_base, depth_m, self._camera_k, T_base_cam, stem_probe_z_offset_m=probe_z
                        )
                        if ok:
                            self.get_logger().info(
                                f"  [DepthRefine] {t.berry_id}: {np.round(t.xyz_base, 3)} -> "
                                f"{np.round(refined, 3)} ({detail})"
                            )
                            t.xyz_base = refined
                        else:
                            self.get_logger().info(
                                f"  [DepthRefine] {t.berry_id}: kept fused point ({detail})"
                            )
            except TransformException as exc:
                self.get_logger().warn(f"  [DepthRefine] TF lookup skipped: {exc}")

        return fused

    def run_once(self) -> bool:
        self.get_logger().info("Waiting for /vision/get_grasp_point and /motion/harvest_stem...")
        if not self._grasp_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("/vision/get_grasp_point service not available")
            return False
        if not self._harvest_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("/motion/harvest_stem action server not available")
            return False

        first_res = None
        if bool(self.get_parameter("move_to_scan_pose").value):
            flat = list(self.get_parameter("scan_sweep_poses_deg").value)
            poses = [flat[i : i + 6] for i in range(0, len(flat), 6) if len(flat[i : i + 6]) == 6]
            for step_idx, pose_deg in enumerate(poses):
                self._move_to_pose_deg(pose_deg, f"Scan {step_idx + 1}/{len(poses)}")
                r = self._query_grasp_points()
                if r is not None and r.success:
                    first_res = r
                    self.get_logger().info(
                        f"Detected {len(r.berry_ids)} target(s) at Scan step {step_idx + 1} -> fusing frames..."
                    )
                    break
                msg = r.message if r is not None else "call failed"
                self.get_logger().warn(
                    f"Scan step {step_idx + 1}/{len(poses)} found no target ({msg}) -> next scan pose..."
                )
        else:
            first_res = self._query_grasp_points()

        if first_res is None or not first_res.success:
            msg = first_res.message if first_res is not None else "call failed"
            self.get_logger().warn(f"GetGraspPoint returned no targets after scan sweep: {msg}")
            return False

        targets = self._collect_and_fuse(first_res)
        base_frame = str(self.get_parameter("base_frame").value)
        self.get_logger().info(
            f"Fused {len(targets)} target(s): "
            + ", ".join(
                f"{t.berry_id}(n={t.n_frames}, sigma={t.sigma_mm:.1f}mm, conf={t.confidence:.2f})"
                for t in targets
            )
        )

        all_ok = True
        for t in targets:
            pos = t.xyz_base
            quat_xyzw = build_horizontal_approach_quat(pos)

            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = base_frame
            pose.pose.position.x = float(pos[0])
            pose.pose.position.y = float(pos[1])
            pose.pose.position.z = float(pos[2])
            pose.pose.orientation.x = float(quat_xyzw[0])
            pose.pose.orientation.y = float(quat_xyzw[1])
            pose.pose.orientation.z = float(quat_xyzw[2])
            pose.pose.orientation.w = float(quat_xyzw[3])

            goal = HarvestStem.Goal()
            goal.berry_id = t.berry_id
            goal.target_pose_base = pose
            goal.max_reapproach_retries = 3
            goal.max_shake_retries = 2

            self.get_logger().info(
                f"Sending HarvestStem goal for {t.berry_id} (conf={t.confidence:.2f}, sigma={t.sigma_mm:.1f}mm) @ {np.round(pos, 3)}"
            )
            send_future = self._harvest_client.send_goal_async(
                goal,
                feedback_callback=lambda fb: self.get_logger().info(
                    f"  [Feedback] stage={fb.feedback.current_stage}"
                ),
            )
            rclpy.spin_until_future_complete(self, send_future)
            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                self.get_logger().error(f"Goal rejected for {t.berry_id}")
                all_ok = False
                continue

            res_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_future)
            action_res = res_future.result().result
            self.get_logger().info(
                f"Finished {t.berry_id}: success={action_res.success}, "
                f"elapsed={action_res.elapsed_sec:.2f}s, fail_reason='{action_res.fail_reason}'"
            )
            all_ok = all_ok and bool(action_res.success)

        return all_ok


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockHarvestRunner()
    try:
        node.run_once()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
