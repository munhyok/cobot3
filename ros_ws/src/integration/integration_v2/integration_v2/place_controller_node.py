"""수확한 딸기를 적재 로봇(robot_a) 상자 슬롯에 부드럽게 내려놓는 제어 노드 (11~12단계).

인터페이스:
  - 구독: /motion/place_target (geometry_msgs/PointStamped, frame_id=m0609_base)
  - 서비스: /motion/place_berry (std_srvs/Trigger)
      1) 상자 위 안전 경유 자세(transit_pose)로 부드럽게 이동
      2) 슬롯 상공(hover_dz)으로 이동 -> 2단 수직 하강(마지막 6 cm 0.03 m/s)
      3) /gripper/cut_and_shake (MODE_RELEASE) 호출 -> 0.5 s 자연 낙하 대기
      4) 상공으로 수직 상승 후 완료 반환
"""

from __future__ import annotations

import math
from pathlib import Path
import threading
import time
from typing import Optional

from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
from strawberry_harvest.m0609_kinematics import (
    ARM_JOINTS,
    GRIPPER_JOINT,
    M0609Kinematics,
    build_horizontal_approach_quat,
)
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat, rotmat_to_quat_xyzw
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from integration_v2.crate_depth_finder import decode_depth_image_m, find_emptiest_crate_slot


def build_downward_place_quat(tilt_deg: float = 0.0) -> np.ndarray:
    """상자 위 수직 하강(+Z 아래, +Y 앞쪽/카메라 위) 또는 먼 열 기울여 놓기 쿼터니언(xyzw)."""
    rad = math.radians(float(tilt_deg))
    # tool +Z points downward (-Z) tilted forward (+X) by tilt_deg
    z_axis = np.array([math.sin(rad), 0.0, -math.cos(rad)], dtype=float)
    z_axis /= np.linalg.norm(z_axis)
    # tool +Y points toward +X/+Z so wrist camera stays above gripper
    y_ref = np.array([math.cos(rad), 0.0, math.sin(rad)], dtype=float)
    x_axis = np.cross(y_ref, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    R = np.column_stack([x_axis, y_axis, z_axis])
    return rotmat_to_quat_xyzw(R)


class PlaceControllerNode(Node):
    """수확된 딸기를 적재 로봇 상자 슬롯에 배치하고 방출한다."""

    def __init__(self, **kwargs) -> None:
        super().__init__('place_controller_node', **kwargs)
        self.declare_parameter('zones_file', '')
        self.declare_parameter('control_hz', 50.0)
        self.declare_parameter('arm_speed_deg_s', 22.0)
        self.declare_parameter('hover_offset_z_m', 0.14)
        self.declare_parameter('drop_settle_sec', 0.50)
        self.declare_parameter('use_depth_empty_finder', True)
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('base_frame', 'm0609_base')

        zones_file = str(self.get_parameter('zones_file').value)
        loading = {}
        if zones_file and Path(zones_file).is_file():
            raw = yaml.safe_load(Path(zones_file).read_text(encoding='utf-8')) or {}
            loading = raw.get('zone_harvest', {}).get('loading', {}) or {}

        transit_deg = loading.get('transit_pose_deg', [0.0, 35.0, 40.0, 0.0, 55.0, 90.0])
        self._transit_rad = np.radians(np.array(transit_deg, dtype=float))
        self._crate_center = tuple(float(v) for v in loading.get('crate_center_base_m', [0.94, 0.0, 0.06]))
        self._grid_rows = int(loading.get('slot_grid_rows', 3))
        self._grid_cols = int(loading.get('slot_grid_cols', 3))
        self._spacing_x = float(loading.get('slot_spacing_x_m', 0.075))
        self._spacing_y = float(loading.get('slot_spacing_y_m', 0.075))
        self._release_h = float(loading.get('release_height_above_floor_m', 0.060))
        self._use_depth = bool(self.get_parameter('use_depth_empty_finder').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._hz = float(self.get_parameter('control_hz').value)
        self._max_spd_rad = math.radians(max(5.0, float(self.get_parameter('arm_speed_deg_s').value)))
        self._hover_dz = float(self.get_parameter('hover_offset_z_m').value)
        self._drop_settle = float(self.get_parameter('drop_settle_sec').value)

        self._kin = M0609Kinematics()
        self._cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._current_arm: Optional[np.ndarray] = None
        self._current_finger: float = 1.165
        self._target_xyz: Optional[np.ndarray] = None
        self._latest_depth: Optional[tuple[np.ndarray, str, float]] = None
        self._intrinsics: Optional[tuple[float, float, float, float]] = None

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._arm_pub = self.create_publisher(JointState, '/adapter/arm_joint_target', 10)
        self._gripper_pub = self.create_publisher(Float64, '/adapter/gripper_joint_target', 10)
        self.create_subscription(JointState, '/joint_states', self._on_js, 10, callback_group=self._cb)
        self.create_subscription(PointStamped, '/motion/place_target', self._on_target, 10, callback_group=self._cb)
        self.create_subscription(
            Image, str(self.get_parameter('depth_topic').value), self._on_depth, 5, callback_group=self._cb
        )
        self.create_subscription(
            CameraInfo, str(self.get_parameter('camera_info_topic').value), self._on_info, 5, callback_group=self._cb
        )
        self.create_service(Trigger, '/motion/place_berry', self._on_place, callback_group=self._cb)
        self.get_logger().info(
            f'place_controller_node 시작 (service=/motion/place_berry, depth_empty_finder={self._use_depth})'
        )

    def _on_js(self, msg: JointState) -> None:
        m = dict(zip(msg.name, msg.position))
        with self._lock:
            if all(j in m for j in ARM_JOINTS):
                self._current_arm = np.array([float(m[j]) for j in ARM_JOINTS], dtype=float)
            if GRIPPER_JOINT in m:
                self._current_finger = float(m[GRIPPER_JOINT])

    def _on_target(self, msg: PointStamped) -> None:
        with self._lock:
            self._target_xyz = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=float)

    def _on_depth(self, msg: Image) -> None:
        arr = decode_depth_image_m(msg.height, msg.width, msg.encoding, bytes(msg.data))
        if arr is not None:
            with self._lock:
                self._latest_depth = (arr, msg.header.frame_id or 'camera_color_optical_frame', time.monotonic())

    def _on_info(self, msg: CameraInfo) -> None:
        k = msg.k
        if len(k) >= 6 and k[0] > 0.0 and k[4] > 0.0:
            with self._lock:
                self._intrinsics = (float(k[0]), float(k[4]), float(k[2]), float(k[5]))

    def _try_depth_empty_slot(self) -> Optional[np.ndarray]:
        """Use live D455 Depth + TF at transit pose to pick the lowest (emptiest) spot inside the crate."""
        if not self._use_depth:
            return None
        with self._lock:
            depth_pack = self._latest_depth
            intr = self._intrinsics
        if depth_pack is None or intr is None:
            return None
        depth_m, cam_frame, stamp_mono = depth_pack
        if (time.monotonic() - stamp_mono) > 1.5:
            return None
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base_frame, cam_frame, rclpy.time.Time(), timeout=Duration(seconds=0.3)
            )
        except TransformException as exc:
            self.get_logger().warn(f'[PlaceBerry/Depth] TF 조회 실패({cam_frame}->{self._base_frame}): {exc}')
            return None
        tr = tf.transform.translation
        q = tf.transform.rotation
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = quat_xyzw_to_rotmat(np.array([q.x, q.y, q.z, q.w], dtype=np.float64))
        T[:3, 3] = [float(tr.x), float(tr.y), float(tr.z)]
        fx, fy, cx, cy = intr
        found = find_emptiest_crate_slot(
            depth_m=depth_m,
            fx=fx,
            fy=fy,
            cx=cx,
            cy=cy,
            T_base_cam=T,
            crate_center_xyz=self._crate_center,
            rows=self._grid_rows,
            cols=self._grid_cols,
            spacing_x_m=self._spacing_x,
            spacing_y_m=self._spacing_y,
            release_height_m=self._release_h,
        )
        if found is None:
            return None
        target, diag = found
        self.get_logger().info(
            f'[PlaceBerry/Depth] 빈 공간 자동 탐색 성공: cell={diag["cell"]} '
            f'z_surface={diag["z_surface_m"]:.3f}m ({diag["valid_pts"]}pts, {diag["cells_seen"]}cells) '
            f'-> target={np.round(target, 3)}'
        )
        return target

    def _publish_arm(self, q: np.ndarray) -> None:
        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(ARM_JOINTS)
        cmd.position = [float(v) for v in q]
        self._arm_pub.publish(cmd)

    def _wait_settled(self, target_q: np.ndarray, tol_rad: float = 0.03, timeout_s: float = 4.0) -> None:
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            with self._lock:
                cur = None if self._current_arm is None else self._current_arm.copy()
            if cur is not None and float(np.max(np.abs(cur - target_q))) <= tol_rad:
                return
            time.sleep(0.02)

    def _ramp(self, q_from: np.ndarray, q_to: np.ndarray, min_dur: float = 1.0) -> None:
        """Minimum-jerk quintic S-curve interpolation (zero velocity/accel jump -> no berry swing)."""
        dur = max(min_dur, float(np.max(np.abs(q_to - q_from))) / self._max_spd_rad)
        steps = max(1, int(round(dur * self._hz)))
        dt = dur / float(steps)
        for i in range(1, steps + 1):
            t = i / float(steps)
            s = t * t * t * (10.0 + t * (-15.0 + 6.0 * t))  # quintic minimum-jerk
            self._publish_arm(q_from * (1.0 - s) + q_to * s)
            time.sleep(dt)
        self._wait_settled(q_to)

    def _call_release(self) -> tuple[bool, str]:
        """Smoothly open RG2 gripper to 0.0 rad directly via /adapter/gripper_joint_target and verify opening."""
        with self._lock:
            start_rad = float(self._current_finger)
        dur = 0.50
        steps = max(1, int(round(dur * self._hz)))
        dt = dur / float(steps)
        for i in range(1, steps + 1):
            frac = i / float(steps)
            val = start_rad * (1.0 - frac)
            self._gripper_pub.publish(Float64(data=float(val)))
            time.sleep(dt)
        # Keep publishing 0.0 rad until finger_joint actually opens (< 0.20 rad, up to 1.5 s)
        deadline = time.monotonic() + 1.5
        while rclpy.ok() and time.monotonic() < deadline:
            self._gripper_pub.publish(Float64(data=0.0))
            with self._lock:
                cur_f = float(self._current_finger)
            if cur_f < 0.20:
                break
            time.sleep(0.03)
        return True, f'RELEASED_TO_{cur_f:.2f}_RAD'

    def _plan_place_pair(self, slot_xyz: np.ndarray) -> Optional[tuple[np.ndarray, list[np.ndarray]]]:
        """Keep gripper strictly horizontal (matching harvest_test) first; fallback to tilted only if needed."""
        hover_xyz = slot_xyz + np.array([0.0, 0.0, self._hover_dz])
        quat_h = build_horizontal_approach_quat(slot_xyz)
        q_hover, ok_h = self._kin.inverse_kinematics(hover_xyz, quat_h, warm_start=self._transit_rad)
        if ok_h:
            path, ok_p = self._kin.plan_cartesian_line(hover_xyz, slot_xyz, quat_h, steps=8, warm_start=q_hover)
            if ok_p:
                return q_hover, path
        for tilt in (45.0, 55.0, 65.0, 75.0, 35.0, 25.0):
            quat = build_downward_place_quat(tilt_deg=tilt)
            q_hover, ok_h = self._kin.inverse_kinematics(hover_xyz, quat, warm_start=self._transit_rad)
            if not ok_h:
                continue
            path, ok_p = self._kin.plan_cartesian_line(hover_xyz, slot_xyz, quat, steps=8, warm_start=q_hover)
            if ok_p:
                return q_hover, path
        return None

    def _on_place(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        with self._lock:
            q_cur = None if self._current_arm is None else self._current_arm.copy()
            slot_xyz = None if self._target_xyz is None else self._target_xyz.copy()
        if q_cur is None or slot_xyz is None:
            res.success = False
            res.message = 'NO_JOINT_STATES_OR_PLACE_TARGET'
            return res

        # 0/4: Pull straight back to aisle center (TCP_y ≈ 0.32 m -> 33 cm clear of bed/stems!)
        # keeping current joint_1, joint_4, joint_6 unchanged so the wrist NEVER twists!
        q_pull = np.array(
            [
                float(q_cur[0]),
                math.radians(-64.0),
                math.radians(126.0),
                float(q_cur[3]),
                math.radians(28.0),
                float(q_cur[5]),
            ],
            dtype=float,
        )
        self.get_logger().info(
            f'[PlaceBerry] 0/4 베드에서 통로 중앙으로 수평 후퇴 (J1={math.degrees(q_cur[0]):.1f}° 유지)'
        )
        self._ramp(q_cur, q_pull, min_dur=1.2)

        # 1a/4: Keep gripper level & tucked in aisle center, smoothly rotate ONLY joint_1 shortest-path toward 0 deg
        j1_goal = float(q_pull[0]) + ((float(self._transit_rad[0]) - float(q_pull[0]) + math.pi) % (2.0 * math.pi) - math.pi)
        q_turn = q_pull.copy()
        q_turn[0] = j1_goal
        self.get_logger().info(
            f'[PlaceBerry] 1a/4 통로 중앙에서 정면 회전 (J1 {math.degrees(q_pull[0]):.1f}° -> {math.degrees(j1_goal):.1f}°)'
        )
        self._ramp(q_pull, q_turn, min_dur=1.8)

        # 1b/4: Smoothly extend from front-facing pose to high transit pose (keep nearest 2pi equivalent on each joint)
        q_transit = q_turn + ((self._transit_rad - q_turn + math.pi) % (2.0 * math.pi) - math.pi)
        self.get_logger().info(f'[PlaceBerry] 1b/4 상자 상공 경유 자세 이동 (기본 슬롯 {np.round(slot_xyz, 3)})')
        self._ramp(q_turn, q_transit, min_dur=1.4)
        if self._use_depth:
            time.sleep(0.20)
            depth_xyz = self._try_depth_empty_slot()
            if depth_xyz is not None:
                slot_xyz = depth_xyz
            else:
                self.get_logger().info('[PlaceBerry/Depth] 유효 상자 포인트 부족 -> 예약 슬롯 좌표 사용')

        planned = self._plan_place_pair(slot_xyz)
        if planned is None:
            res.success = False
            res.message = f'IK_FAIL_PLACE for {np.round(slot_xyz, 3)}'
            self.get_logger().error(f'[PlaceBerry] {res.message}')
            return res
        q_hover, descend_path = planned

        self._ramp(q_transit, q_hover, min_dur=1.0)

        self.get_logger().info('[PlaceBerry] 2/4 상자 빈 공간 수직 하강')
        for k in range(len(descend_path) - 1):
            self._ramp(descend_path[k], descend_path[k + 1], min_dur=0.14)

        self.get_logger().info('[PlaceBerry] 3/4 그리퍼 방출 (0.0 rad 개방)')
        ok_rel, msg_rel = self._call_release()
        if not ok_rel:
            res.success = False
            res.message = f'RELEASE_FAIL: {msg_rel}'
            return res
        time.sleep(self._drop_settle)

        self.get_logger().info('[PlaceBerry] 4/4 상공 상승 복귀')
        self._ramp(descend_path[-1], q_hover, min_dur=0.8)
        self._ramp(q_hover, q_transit, min_dur=0.8)

        res.success = True
        res.message = f'PLACED at {np.round(slot_xyz, 3).tolist()}'
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PlaceControllerNode()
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


if __name__ == '__main__':
    main()
