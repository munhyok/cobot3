"""Harvest motion Action server (/motion/harvest_stem) for Step 1 ROS2 integration.

Executes the validated prismatic_nipper + dynamic_split sequence:
  1. Set approach aperture (0.90 rad for half-cone nipper cluster parting)
  2. Move smoothly to Pre-approach (10 cm back along approach axis)
  3. Straight-line Cartesian approach to grasp target (11 waypoints, 1 cm spacing)
  4. Call /gripper/cut_and_shake (Stage 1 pre-grasp 1.06 rad + 0.2s -> Stage 2 cut 1.165 rad)
  5. Straight-line horizontal retreat (8 cm back while keeping 1.165 rad grip)

Also provides /motion/run_unit_test (std_srvs/srv/Trigger) so Step 1 can be tested directly
against `harvest_test/run_ros2_test.sh --sponge prismatic_nipper --cut-mode dynamic_split --ros2-manual`.
"""

from __future__ import annotations

import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger
from strawberry_harvest_msgs.action import HarvestStem
from strawberry_harvest_msgs.srv import GripCutShake

from strawberry_harvest.m0609_kinematics import (
    ARM_JOINTS,
    DEFAULT_APPROACH_QUAT_XYZW,
    M0609Kinematics,
    build_horizontal_approach_quat,
)
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat


class StrawberryMotionNode(Node):
    def __init__(self) -> None:
        super().__init__("strawberry_motion_node")

        self.declare_parameter("control_hz", 60.0)
        self.declare_parameter("approach_finger_rad", 0.90)
        self.declare_parameter("pre_approach_dist_m", 0.10)
        self.declare_parameter("retreat_dist_m", 0.08)
        self.declare_parameter("grasp_z_offset_m", 0.0)
        self.declare_parameter("grasp_forward_offset_m", 0.010)
        self.declare_parameter("cartesian_steps", 10)
        self.declare_parameter("move_to_pre_duration_sec", 1.5)
        self.declare_parameter("approach_duration_sec", 1.25)
        self.declare_parameter("retreat_duration_sec", 1.0)
        self.declare_parameter("unit_test_target_xyz", [0.46, 0.00, 0.36])
        self.declare_parameter("unit_test_carry_xyz", [0.36, -0.22, 0.44])
        self.declare_parameter("unit_test_include_carry_release", False)

        self._cb_group = ReentrantCallbackGroup()
        self._kin = M0609Kinematics()
        self._lock = threading.Lock()
        self._current_arm_rad: np.ndarray | None = None
        self._gripper_holding: bool = False

        self._pub_arm = self.create_publisher(JointState, "/adapter/arm_joint_target", 10)
        self._pub_gripper = self.create_publisher(Float64, "/adapter/gripper_joint_target", 10)

        self.create_subscription(
            JointState, "/joint_states", self._on_joint_states, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            Bool, "/adapter/gripper_holding", self._on_holding, 10, callback_group=self._cb_group
        )

        self._cut_client = self.create_client(
            GripCutShake, "/gripper/cut_and_shake", callback_group=self._cb_group
        )

        self._action_server = ActionServer(
            self,
            HarvestStem,
            "/motion/harvest_stem",
            execute_callback=self._execute_harvest_goal,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self._cb_group,
        )

        self.create_service(
            Trigger, "/motion/run_unit_test", self._handle_unit_test, callback_group=self._cb_group
        )

        self.get_logger().info(
            "strawberry_motion_node ready (action=/motion/harvest_stem, trigger=/motion/run_unit_test)"
        )

    def _on_joint_states(self, msg: JointState) -> None:
        name_to_pos = dict(zip(msg.name, msg.position))
        if all(j in name_to_pos for j in ARM_JOINTS):
            with self._lock:
                self._current_arm_rad = np.array([float(name_to_pos[j]) for j in ARM_JOINTS], dtype=float)

    def _on_holding(self, msg: Bool) -> None:
        with self._lock:
            self._gripper_holding = bool(msg.data)

    def _on_goal(self, _goal_request: HarvestStem.Goal) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _sleep_sim(self, duration_sec: float) -> None:
        if duration_sec <= 0.0:
            return
        start_ns = self.get_clock().now().nanoseconds
        target_ns = start_ns + int(duration_sec * 1e9)
        while rclpy.ok() and self.get_clock().now().nanoseconds < target_ns:
            time.sleep(0.005)

    def _publish_arm(self, q_rad: np.ndarray) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ARM_JOINTS)
        msg.position = [float(v) for v in q_rad]
        self._pub_arm.publish(msg)

    def _ramp_arm(self, q_from: np.ndarray, q_to: np.ndarray, duration_sec: float) -> None:
        hz = float(self.get_parameter("control_hz").value)
        steps = max(1, int(round(duration_sec * hz)))
        dt = duration_sec / float(steps)
        for i in range(1, steps + 1):
            frac = i / float(steps)
            self._publish_arm(q_from * (1.0 - frac) + q_to * frac)
            self._sleep_sim(dt)

    def _follow_joint_waypoints(self, waypoints: list[np.ndarray], total_duration_sec: float) -> None:
        if len(waypoints) < 2:
            if waypoints:
                self._publish_arm(waypoints[0])
            return
        seg_dur = total_duration_sec / float(len(waypoints) - 1)
        for k in range(len(waypoints) - 1):
            self._ramp_arm(waypoints[k], waypoints[k + 1], seg_dur)

    def _call_grip_cut(self, mode: int, shake_count: int = 0) -> tuple[bool, str]:
        if not self._cut_client.wait_for_service(timeout_sec=3.0):
            return False, "Service /gripper/cut_and_shake unavailable"
        req = GripCutShake.Request()
        req.mode = mode
        req.shake_count = shake_count
        future = self._cut_client.call_async(req)
        while rclpy.ok() and not future.done():
            time.sleep(0.01)
        res = future.result()
        if res is None:
            return False, "GripCutShake call failed"
        return bool(res.success), str(res.message)

    def _run_harvest_sequence(
        self,
        target_pos: np.ndarray,
        target_quat_xyzw: np.ndarray,
        warm_start: np.ndarray | None = None,
        publish_feedback=None,
    ) -> tuple[bool, str, float]:
        t0 = self.get_clock().now().nanoseconds
        with self._lock:
            q_cur = None if self._current_arm_rad is None else self._current_arm_rad.copy()
        if q_cur is None:
            return False, "NO_JOINT_STATES", 0.0

        approach_finger = float(self.get_parameter("approach_finger_rad").value)
        pre_dist = float(self.get_parameter("pre_approach_dist_m").value)
        retreat_dist = float(self.get_parameter("retreat_dist_m").value)
        z_offset = float(self.get_parameter("grasp_z_offset_m").value)
        fwd_offset = float(self.get_parameter("grasp_forward_offset_m").value)
        cart_steps = int(self.get_parameter("cartesian_steps").value)
        t_pre = float(self.get_parameter("move_to_pre_duration_sec").value)
        t_app = float(self.get_parameter("approach_duration_sec").value)
        t_ret = float(self.get_parameter("retreat_duration_sec").value)

        adj_target = target_pos.copy()
        adj_target[2] += z_offset

        # Tool +Z is the forward approach direction; retry ±10 deg yaw candidates if initial IK fails
        approach_path: list[np.ndarray] = []
        chosen_quat = target_quat_xyzw
        pre_pos = adj_target
        retreat_pos = adj_target
        for yaw_off in (0.0, 10.0, -10.0, 20.0, -20.0):
            cand_quat = (
                target_quat_xyzw
                if yaw_off == 0.0
                else build_horizontal_approach_quat(adj_target, yaw_offset_deg=yaw_off)
            )
            R = quat_xyzw_to_rotmat(cand_quat)
            approach_dir = R[:, 2]
            cand_target = adj_target + approach_dir * fwd_offset
            cand_pre = cand_target - approach_dir * pre_dist
            cand_ret = cand_target - approach_dir * retreat_dist
            path, ok = self._kin.plan_cartesian_line(
                cand_pre, cand_target, cand_quat, steps=cart_steps, warm_start=warm_start
            )
            if ok:
                approach_path = path
                chosen_quat = cand_quat
                adj_target = cand_target
                pre_pos = cand_pre
                retreat_pos = cand_ret
                break

        if not approach_path:
            self.get_logger().error(f"[Harvest] IK_FAIL_APPROACH for adj_target={np.round(adj_target, 3)}")
            return False, "IK_FAIL_APPROACH", 0.0

        retreat_path, ok = self._kin.plan_cartesian_line(
            adj_target, retreat_pos, chosen_quat, steps=cart_steps, warm_start=approach_path[-1]
        )
        if not ok:
            return False, "IK_FAIL_RETREAT", 0.0

        # 1. Set half-cone nipper approach aperture & move to Pre-approach
        if publish_feedback:
            publish_feedback("APPROACHING_LIN", 0.0)
        self._pub_gripper.publish(Float64(data=approach_finger))
        self.get_logger().info(f"[Harvest] Moving to Pre-approach {np.round(pre_pos, 3)} (finger={approach_finger:.2f} rad)")
        self._ramp_arm(q_cur, approach_path[0], t_pre)
        self._sleep_sim(0.25)

        # 2. Straight-line horizontal approach
        self.get_logger().info(f"[Harvest] Straight-line approach to {np.round(target_pos, 3)}")
        self._follow_joint_waypoints(approach_path, t_app)
        self._sleep_sim(0.15)

        # 3. Two-stage pre-grasp + shear cut (prismatic_nipper + dynamic_split)
        if publish_feedback:
            publish_feedback("GRIP_AND_CUT", 0.0)
        cut_ok, cut_msg = self._call_grip_cut(GripCutShake.Request.MODE_GRIP_CUT_SHAKE, shake_count=0)
        if not cut_ok:
            elapsed = (self.get_clock().now().nanoseconds - t0) * 1e-9
            return False, f"CUT_FAIL: {cut_msg}", elapsed

        # 4. Straight-line horizontal retreat (8 cm) to clear upper stem before PlaceBerry
        self.get_logger().info(f"[Harvest] Straight-line retreat {retreat_dist*100:.0f} cm to {np.round(retreat_pos, 3)}")
        self._follow_joint_waypoints(retreat_path, t_ret)

        elapsed = (self.get_clock().now().nanoseconds - t0) * 1e-9
        return True, "", elapsed

    def _execute_harvest_goal(self, goal_handle) -> HarvestStem.Result:
        goal: HarvestStem.Goal = goal_handle.request
        p = goal.target_pose_base.pose.position
        o = goal.target_pose_base.pose.orientation
        target_pos = np.array([p.x, p.y, p.z], dtype=float)

        q_norm = float(np.linalg.norm([o.x, o.y, o.z, o.w]))
        if q_norm < 1e-3:
            target_quat = build_horizontal_approach_quat(target_pos)
        else:
            target_quat = np.array([o.x, o.y, o.z, o.w], dtype=float) / q_norm

        warm = np.array(goal.backup_joints, dtype=float) if len(goal.backup_joints) == 6 else None

        def _fb(stage: str, err_px: float) -> None:
            fb = HarvestStem.Feedback()
            fb.current_stage = stage
            fb.bbox_offset_error = float(err_px)
            goal_handle.publish_feedback(fb)

        ok, fail_reason, elapsed = self._run_harvest_sequence(
            target_pos, target_quat, warm_start=warm, publish_feedback=_fb
        )

        result = HarvestStem.Result()
        result.success = ok
        result.fail_reason = fail_reason
        result.reapproach_count = 0
        result.shake_retry_count = 0
        result.elapsed_sec = float(elapsed)

        if ok:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    def _handle_unit_test(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        target_xyz = np.array(self.get_parameter("unit_test_target_xyz").value, dtype=float)
        ok, fail_reason, elapsed = self._run_harvest_sequence(target_xyz, DEFAULT_APPROACH_QUAT_XYZW)

        if ok and bool(self.get_parameter("unit_test_include_carry_release").value):
            carry_xyz = np.array(self.get_parameter("unit_test_carry_xyz").value, dtype=float)
            with self._lock:
                q_cur = self._current_arm_rad.copy() if self._current_arm_rad is not None else None
            if q_cur is not None:
                q_carry, ik_ok = self._kin.inverse_kinematics(
                    carry_xyz, DEFAULT_APPROACH_QUAT_XYZW, warm_start=q_cur
                )
                if ik_ok:
                    self._ramp_arm(q_cur, q_carry, 1.25)
                    self._sleep_sim(0.5)
                    self._pub_gripper.publish(Float64(data=0.0))
                    self._sleep_sim(0.5)

        response.success = ok
        response.message = (
            f"Step 1 unit test succeeded in {elapsed:.2f}s"
            if ok
            else f"Step 1 unit test failed: {fail_reason}"
        )
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StrawberryMotionNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
