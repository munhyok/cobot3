"""수확한 딸기를 적재 로봇(front/back) 상자 빈 공간에 Depth 측정 기반 저속 하강으로 부드럽게 내려놓는 제어 노드.

인터페이스:
  - 구독: /motion/place_target (geometry_msgs/PointStamped, frame_id=m0609_base)
  - 서비스: /motion/place_berry (std_srvs/Trigger)
      0) 통로 중앙 수평 후퇴 (저속 S-커브, 딸기 관성 탈락 방지)
      1) front(0°)/back(±180°) 회전 후 하향 45° 상자 스캔 자세 이동 -> D455 Depth로 가장 빈 셀 선택
      2) 하향 30° 틸트(9/9셀 도달 + D455 상자 지속 시야)로 저속 하강하면서 매 스텝 Depth로 바닥/딸기 표면 높이 측정
         -> 표면 위 release_height(약 1 cm 딸기 끝 여유) 도달 시 즉시 하강 정지 (딸기 손상 방지)
      3) 그리퍼 0.0 rad 부드럽게 개방 -> 자연 안착 대기
      4) 빈손 고속 상승 복귀
"""

from __future__ import annotations

import math
from pathlib import Path
import threading
from typing import Optional

from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger
from strawberry_harvest.m0609_kinematics import (
    ARM_JOINTS,
    GRIPPER_JOINT,
    M0609Kinematics,
    PAD_JOINTS,
    build_horizontal_approach_quat,
)
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat, rotmat_to_quat_xyzw
from tf2_ros import Buffer, TransformException, TransformListener
import yaml

from integration_v4.sim_state import node_clock, sleep_on, wait_clock_started
from integration_v4.crate_depth_finder import (
    decode_depth_image_m,
    decode_rgb_image_bgr,
    detect_green_crate_pose_3d,
    find_emptiest_crate_slot,
    measure_slot_surface_z,
)


def build_downward_place_quat(tilt_deg: float = 60.0, x_dir: float = 1.0) -> np.ndarray:
    """상자 위 하향 틸트 자세 쿼터니언(xyzw).

    tilt_deg=90 이면 수평(하향 0°), tilt_deg=60 이면 하향 30° (D455가 상자를 보면서 하강).
    x_dir=+1.0 이면 front(+X), x_dir=-1.0 이면 back(-X) 방향.
    """
    rad = math.radians(float(tilt_deg))
    sign = 1.0 if float(x_dir) >= 0.0 else -1.0
    z_axis = np.array([sign * math.sin(rad), 0.0, -math.cos(rad)], dtype=float)
    z_axis /= np.linalg.norm(z_axis)
    y_ref = np.array([sign * math.cos(rad), 0.0, math.sin(rad)], dtype=float)
    x_axis = np.cross(y_ref, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    R = np.column_stack([x_axis, y_axis, z_axis])
    return rotmat_to_quat_xyzw(R)


class PlaceControllerNode(Node):
    """수확된 딸기를 저속 이송 + Depth 측정 기반 부드러운 하강으로 적재한다."""

    def __init__(self, **kwargs) -> None:
        super().__init__('place_controller_node', **kwargs)
        self.declare_parameter('zones_file', '')
        self.declare_parameter('control_hz', 50.0)
        self.declare_parameter('carry_speed_deg_s', 9.0)
        self.declare_parameter('descent_speed_deg_s', 7.0)
        self.declare_parameter('return_speed_deg_s', 28.0)
        # 0 이상이면 zones 파일 값보다 우선한다 (config/sim_time_tuning.yaml 에서 쓴다). 음수면 zones 파일 값.
        self.declare_parameter('carry_speed_override_deg_s', -1.0)
        self.declare_parameter('descent_speed_override_deg_s', -1.0)
        self.declare_parameter('return_speed_override_deg_s', -1.0)
        # 코드에 박힌 동작 시간(구간 최소 시간, 집게 열기, 스캔 전 대기)에 곱하는 배율. 0.25 면 4 배 빠르다.
        self.declare_parameter('motion_time_scale', 1.0)
        self.declare_parameter('hover_offset_z_m', 0.16)
        self.declare_parameter('drop_settle_sec', 0.55)
        self.declare_parameter('use_depth_empty_finder', True)
        self.declare_parameter('use_opencv_crate_tracker', True)
        self.declare_parameter('enable_drop_detection', True)
        self.declare_parameter('sim_holding_topic', '/sim/berry_holding')
        self.declare_parameter('drop_debounce_sec', 0.75)
        self.declare_parameter('pad_drop_delta_m', 0.0022)
        self.declare_parameter('rgb_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('base_frame', 'm0609_base')

        zones_file = str(self.get_parameter('zones_file').value)
        loading = {}
        if zones_file and Path(zones_file).is_file():
            raw = yaml.safe_load(Path(zones_file).read_text(encoding='utf-8')) or {}
            loading = raw.get('zone_harvest', {}).get('loading', {}) or {}

        transit_front_deg = loading.get(
            'transit_pose_front_deg', loading.get('transit_pose_deg', [0.0, 5.0, 85.0, 0.0, 45.0, 90.0])
        )
        transit_back_deg = loading.get('transit_pose_back_deg', [180.0, 5.0, 85.0, 0.0, 45.0, 90.0])
        self._transit_by_loader = {
            'front': np.radians(np.array(transit_front_deg, dtype=float)),
            'back': np.radians(np.array(transit_back_deg, dtype=float)),
        }
        self._transit_rad = self._transit_by_loader['front']
        front_center = loading.get(
            'crate_center_front_base_m', loading.get('crate_center_base_m', [0.94, 0.0, 0.06])
        )
        back_center = loading.get('crate_center_back_base_m', [-0.94, 0.0, 0.06])
        self._crate_center_by_loader = {
            'front': tuple(float(v) for v in front_center),
            'back': tuple(float(v) for v in back_center),
        }
        self._crate_center = self._crate_center_by_loader['front']
        self._grid_rows = int(loading.get('slot_grid_rows', 3))
        self._grid_cols = int(loading.get('slot_grid_cols', 3))
        self._spacing_x = float(loading.get('slot_spacing_x_m', 0.075))
        self._spacing_y = float(loading.get('slot_spacing_y_m', 0.075))
        self._berry_len_offset = float(loading.get('berry_length_offset_m', 0.055))
        self._release_h = max(
            float(loading.get('release_height_above_floor_m', 0.067)),
            self._berry_len_offset + 0.008,
        )
        self._place_tilt_deg = float(loading.get('place_tilt_deg', 45.0))
        self._use_depth = bool(self.get_parameter('use_depth_empty_finder').value)
        self._use_opencv = bool(self.get_parameter('use_opencv_crate_tracker').value)
        self._enable_drop_detect = bool(self.get_parameter('enable_drop_detection').value)
        self._drop_debounce_s = max(0.05, float(self.get_parameter('drop_debounce_sec').value))
        self._pad_drop_delta_m = max(0.0005, float(self.get_parameter('pad_drop_delta_m').value))
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._hz = float(self.get_parameter('control_hz').value)
        carry_deg = float(loading.get('carry_speed_deg_s', self.get_parameter('carry_speed_deg_s').value))
        desc_deg = float(loading.get('descent_speed_deg_s', self.get_parameter('descent_speed_deg_s').value))
        ret_deg = float(loading.get('return_speed_deg_s', self.get_parameter('return_speed_deg_s').value))
        carry_ovr = float(self.get_parameter('carry_speed_override_deg_s').value)
        desc_ovr = float(self.get_parameter('descent_speed_override_deg_s').value)
        ret_ovr = float(self.get_parameter('return_speed_override_deg_s').value)
        carry_deg = carry_ovr if carry_ovr >= 0.0 else carry_deg
        desc_deg = desc_ovr if desc_ovr >= 0.0 else desc_deg
        ret_deg = ret_ovr if ret_ovr >= 0.0 else ret_deg
        self._carry_spd_rad = math.radians(max(4.0, carry_deg))
        self._descent_spd_rad = math.radians(max(3.0, desc_deg))
        self._return_spd_rad = math.radians(max(10.0, ret_deg))
        self._hover_dz = float(self.get_parameter('hover_offset_z_m').value)
        self._drop_settle = float(self.get_parameter('drop_settle_sec').value)
        self._time_scale = max(0.05, float(self.get_parameter('motion_time_scale').value))

        self._kin = M0609Kinematics()
        self._cb = ReentrantCallbackGroup()
        # 대기·보간·시간 제한은 전부 노드 시계로 잰다 (use_sim_time 이면 시뮬레이션 시간).
        self._now = node_clock(self)
        self._lock = threading.Lock()
        self._current_arm: Optional[np.ndarray] = None
        self._current_finger: float = 1.165
        self._current_pad_comp: float = 0.0
        self._has_pad_joints: bool = False
        self._sim_holding: Optional[tuple[bool, float]] = None
        self._target_xyz: Optional[np.ndarray] = None
        self._latest_rgb: Optional[tuple[np.ndarray, float]] = None
        self._latest_depth: Optional[tuple[np.ndarray, str, float]] = None
        self._intrinsics: Optional[tuple[float, float, float, float]] = None

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._arm_pub = self.create_publisher(JointState, '/adapter/arm_joint_target', 10)
        self._gripper_pub = self.create_publisher(Float64, '/adapter/gripper_joint_target', 10)
        latched_img_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._crate_dbg_pub = self.create_publisher(Image, '/place/crate_debug_image', latched_img_qos)
        self._crate_dbg_file = Path('/tmp/crate_debug_latest.png')
        self.create_subscription(JointState, '/joint_states', self._on_js, 10, callback_group=self._cb)
        self.create_subscription(
            Bool, str(self.get_parameter('sim_holding_topic').value),
            self._on_sim_holding, 10, callback_group=self._cb,
        )
        self.create_subscription(PointStamped, '/motion/place_target', self._on_target, 10, callback_group=self._cb)
        self.create_subscription(
            Image, str(self.get_parameter('rgb_topic').value), self._on_rgb, 5, callback_group=self._cb
        )
        self.create_subscription(
            Image, str(self.get_parameter('depth_topic').value), self._on_depth, 5, callback_group=self._cb
        )
        self.create_subscription(
            CameraInfo, str(self.get_parameter('camera_info_topic').value), self._on_info, 5, callback_group=self._cb
        )
        self.create_service(Trigger, '/motion/place_berry', self._on_place, callback_group=self._cb)
        self.get_logger().info(
            f'place_controller_node 시작 (carry={carry_deg:.1f}°/s, descent={desc_deg:.1f}°/s, '
            f'return={ret_deg:.1f}°/s, tilt={self._place_tilt_deg:.0f}°, '
            f'opencv_crate={self._use_opencv}, depth={self._use_depth})'
        )

    def _on_js(self, msg: JointState) -> None:
        m = dict(zip(msg.name, msg.position))
        with self._lock:
            if all(j in m for j in ARM_JOINTS):
                self._current_arm = np.array([float(m[j]) for j in ARM_JOINTS], dtype=float)
            if GRIPPER_JOINT in m:
                self._current_finger = float(m[GRIPPER_JOINT])
            if all(p in m for p in PAD_JOINTS):
                self._has_pad_joints = True
                self._current_pad_comp = sum(abs(float(m[p])) for p in PAD_JOINTS)

    def _on_sim_holding(self, msg: Bool) -> None:
        with self._lock:
            self._sim_holding = (bool(msg.data), self._now())

    def _on_target(self, msg: PointStamped) -> None:
        with self._lock:
            self._target_xyz = np.array([msg.point.x, msg.point.y, msg.point.z], dtype=float)

    def _on_rgb(self, msg: Image) -> None:
        bgr = decode_rgb_image_bgr(msg.height, msg.width, msg.step, msg.encoding, bytes(msg.data))
        if bgr is not None:
            with self._lock:
                self._latest_rgb = (bgr, self._now())

    def _on_depth(self, msg: Image) -> None:
        arr = decode_depth_image_m(msg.height, msg.width, msg.encoding, bytes(msg.data))
        if arr is not None:
            with self._lock:
                self._latest_depth = (arr, msg.header.frame_id or 'camera_color_optical_frame', self._now())

    def _on_info(self, msg: CameraInfo) -> None:
        k = msg.k
        if len(k) >= 6 and k[0] > 0.0 and k[4] > 0.0:
            with self._lock:
                self._intrinsics = (float(k[0]), float(k[4]), float(k[2]), float(k[5]))

    def _snapshot_depth_and_tf(self) -> Optional[tuple[np.ndarray, tuple[float, float, float, float], np.ndarray]]:
        if not self._use_depth:
            return None
        with self._lock:
            depth_pack = self._latest_depth
            intr = self._intrinsics
        if depth_pack is None or intr is None:
            return None
        depth_m, cam_frame, stamp_mono = depth_pack
        if (self._now() - stamp_mono) > 1.5:
            return None
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base_frame, cam_frame, rclpy.time.Time(), timeout=Duration(seconds=0.3)
            )
        except TransformException as exc:
            if cam_frame != 'camera_color_optical_frame':
                try:
                    tf = self._tf_buffer.lookup_transform(
                        self._base_frame, 'camera_color_optical_frame',
                        rclpy.time.Time(), timeout=Duration(seconds=0.2),
                    )
                except TransformException:
                    self.get_logger().warn(f'[PlaceBerry/Depth] TF 조회 실패({cam_frame}->{self._base_frame}): {exc}')
                    return None
            else:
                self.get_logger().warn(f'[PlaceBerry/Depth] TF 조회 실패({cam_frame}->{self._base_frame}): {exc}')
                return None
        tr = tf.transform.translation
        q = tf.transform.rotation
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = quat_xyzw_to_rotmat(np.array([q.x, q.y, q.z, q.w], dtype=np.float64))
        T[:3, 3] = [float(tr.x), float(tr.y), float(tr.z)]
        return depth_m, intr, T

    def _publish_debug_bgr(self, bgr: np.ndarray) -> None:
        """스캔 시점 1프레임을 latched 토픽(/place/crate_debug_image)과 PNG 파일로 저장해 언제든 확인 가능."""
        dh, dw = bgr.shape[:2]
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height, msg.width = dh, dw
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = dw * 3
        msg.data = bgr.tobytes()
        self._crate_dbg_pub.publish(msg)
        try:
            import cv2
            cv2.imwrite(str(self._crate_dbg_file), bgr)
        except Exception:
            pass

    def _try_depth_empty_slot(self, loader_id: str = 'front') -> Optional[tuple[np.ndarray, float]]:
        """OpenCV 초록 상자 테두리 실시간 검출 + D455 Depth로 실제 상자 내부의 가장 빈 셀을 탐색한다."""
        snap = self._snapshot_depth_and_tf()
        if snap is None:
            return None
        depth_m, (fx, fy, cx, cy), T = snap
        crate_center = self._crate_center_by_loader.get(loader_id, self._crate_center)
        crate_yaw = 0.0
        inner_size = None
        detected_via = 'fixed_roi'

        if self._use_opencv:
            with self._lock:
                rgb_pack = self._latest_rgb
            if rgb_pack is not None and (self._now() - rgb_pack[1]) <= 1.5:
                det = detect_green_crate_pose_3d(
                    bgr=rgb_pack[0],
                    depth_m=depth_m,
                    fx=fx,
                    fy=fy,
                    cx=cx,
                    cy=cy,
                    T_base_cam=T,
                    expected_center_xyz=crate_center,
                    draw_debug=True,
                )
                if det is not None:
                    crate_center = det['center_xyz']
                    crate_yaw = float(det['yaw_rad'])
                    inner_size = det['inner_size_xy']
                    detected_via = 'opencv_rgb_depth'
                    self.get_logger().info(
                        f'[PlaceBerry/OpenCV][{loader_id}] 초록 상자 테두리 실시간 검출: '
                        f'center=({crate_center[0]:.3f},{crate_center[1]:.3f},{crate_center[2]:.3f}) '
                        f'yaw={math.degrees(crate_yaw):+.1f}° '
                        f'size={det["size_xy"][0]:.2f}x{det["size_xy"][1]:.2f}m '
                        f'(내부 안전={inner_size[0]:.2f}x{inner_size[1]:.2f}m)'
                    )
                    dbg = det.get('debug_bgr')
                    if dbg is not None:
                        self._publish_debug_bgr(dbg)
                else:
                    self.get_logger().info(
                        f'[PlaceBerry/OpenCV][{loader_id}] 초록 상자 미검출 -> 기본 좌표 Depth 탐색 폴백'
                    )
                    try:
                        import cv2
                        vis = rgb_pack[0].copy()
                        cv2.putText(
                            vis, f'NO CRATE DETECTED ({loader_id})', (10, 24),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2,
                        )
                        self._publish_debug_bgr(vis)
                    except Exception:
                        pass

        found = find_emptiest_crate_slot(
            depth_m=depth_m,
            fx=fx,
            fy=fy,
            cx=cx,
            cy=cy,
            T_base_cam=T,
            crate_center_xyz=crate_center,
            rows=self._grid_rows,
            cols=self._grid_cols,
            spacing_x_m=self._spacing_x,
            spacing_y_m=self._spacing_y,
            release_height_m=self._release_h,
            crate_yaw_rad=crate_yaw,
            inner_size_xy=inner_size,
        )
        if found is None:
            return None
        target, diag = found
        z_surf = float(diag['z_surface_m'])
        self.get_logger().info(
            f'[PlaceBerry/Depth][{loader_id}][{detected_via}] 빈 공간 탐색 성공: cell={diag["cell"]} '
            f'z_surface={z_surf:.3f}m ({diag["valid_pts"]}pts, {diag["cells_seen"]}cells) '
            f'-> target={np.round(target, 3)}'
        )
        return target, z_surf

    def _measure_live_surface_z(
        self,
        slot_xy: tuple[float, float],
        crate_floor_z: float,
        z_max_override: Optional[float] = None,
    ) -> Optional[tuple[float, int]]:
        """하강 도중 목표 (x, y) 바로 아래의 실제 표면 높이(상자 바닥 또는 기존 딸기 상단)를 실시간 측정한다."""
        snap = self._snapshot_depth_and_tf()
        if snap is None:
            return None
        depth_m, (fx, fy, cx, cy), T = snap
        z_max = crate_floor_z + 0.14 if z_max_override is None else float(z_max_override)
        return measure_slot_surface_z(
            depth_m=depth_m,
            fx=fx,
            fy=fy,
            cx=cx,
            cy=cy,
            T_base_cam=T,
            slot_xy=slot_xy,
            z_min_m=crate_floor_z - 0.14,
            z_max_m=z_max,
        )

    def _publish_arm(self, q: np.ndarray) -> None:
        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(ARM_JOINTS)
        cmd.position = [float(v) for v in q]
        self._arm_pub.publish(cmd)

    def _sleep(self, seconds: float) -> None:
        sleep_on(self._now, seconds, rclpy.ok)

    def _wait_settled(self, target_q: np.ndarray, tol_rad: float = 0.025, timeout_s: float = 4.0) -> None:
        deadline = self._now() + timeout_s
        while rclpy.ok() and self._now() < deadline:
            with self._lock:
                cur = None if self._current_arm is None else self._current_arm.copy()
            if cur is not None and float(np.max(np.abs(cur - target_q))) <= tol_rad:
                return
            self._sleep(0.02)

    def _check_drop(self, pad_ref: float, drop_state: dict) -> tuple[bool, str]:
        """이송 중 딸기 탈락 여부를 판별한다 (1순위: /sim/berry_holding, 2순위: 패드 압축량 급감 Δpad_comp)."""
        if not self._enable_drop_detect:
            return False, ''
        now = self._now()
        with self._lock:
            sim_pack = self._sim_holding
            has_pads = self._has_pad_joints
            cur_pad = self._current_pad_comp

        lost = False
        reason = ''
        if sim_pack is not None and (now - sim_pack[1]) <= 1.5:
            lost = not sim_pack[0]
            reason = 'sim_berry_holding=False'
        elif has_pads and pad_ref > 0.002:
            delta = pad_ref - cur_pad
            if delta >= self._pad_drop_delta_m:
                lost = True
                reason = f'pad_comp_drop={delta * 1000.0:.1f}mm'

        if lost:
            if drop_state.get('lost_since') is None:
                drop_state['lost_since'] = now
            if (now - float(drop_state['lost_since'])) >= self._drop_debounce_s:
                return True, reason
        else:
            drop_state['lost_since'] = None
        return False, ''

    def _ramp(
        self,
        q_from: np.ndarray,
        q_to: np.ndarray,
        min_dur: float = 1.0,
        speed_rad_s: Optional[float] = None,
        settle: bool = True,
        drop_guard: Optional[tuple[float, dict]] = None,
    ) -> tuple[bool, str]:
        """Minimum-jerk quintic S-curve interpolation (zero velocity/accel jump -> no berry swing).

        drop_guard=(pad_ref, drop_state)가 주어지면 매 스텝 탈락을 감시해 탈락 시 즉시 중단(False, reason)한다.
        """
        spd = self._carry_spd_rad if speed_rad_s is None else float(speed_rad_s)
        dur = max(min_dur * self._time_scale, float(np.max(np.abs(q_to - q_from))) / max(1e-3, spd))
        steps = max(1, int(round(dur * self._hz)))
        dt = dur / float(steps)
        t0 = self._now()
        for i in range(1, steps + 1):
            if drop_guard is not None:
                dropped, reason = self._check_drop(drop_guard[0], drop_guard[1])
                if dropped:
                    return False, reason
            t = i / float(steps)
            s = t * t * t * (10.0 + t * (-15.0 + 6.0 * t))  # quintic minimum-jerk
            self._publish_arm(q_from * (1.0 - s) + q_to * s)
            # 시작 시각 기준으로 맞춘다: 스텝마다 dt 씩 쉬면 시계 갱신 간격만큼 밀려 전체가 느려진다.
            self._sleep(t0 + i * dt - self._now())
        if settle:
            self._wait_settled(q_to)
        return True, ''

    def _call_release(self) -> tuple[bool, str]:
        """Smoothly open RG2 gripper to 0.0 rad directly via /adapter/gripper_joint_target and verify opening."""
        with self._lock:
            start_rad = float(self._current_finger)
        dur = 0.60 * self._time_scale
        steps = max(1, int(round(dur * self._hz)))
        dt = dur / float(steps)
        for i in range(1, steps + 1):
            frac = i / float(steps)
            val = start_rad * (1.0 - frac)
            self._gripper_pub.publish(Float64(data=float(val)))
            self._sleep(dt)
        deadline = self._now() + 1.5
        cur_f = start_rad
        while rclpy.ok() and self._now() < deadline:
            self._gripper_pub.publish(Float64(data=0.0))
            with self._lock:
                cur_f = float(self._current_finger)
            if cur_f < 0.20:
                break
            self._sleep(0.03)
        return True, f'RELEASED_TO_{cur_f:.2f}_RAD'

    def _plan_tilted_descent(
        self,
        hover_xyz: np.ndarray,
        bottom_xyz: np.ndarray,
        warm_start: np.ndarray,
        steps: int = 12,
    ) -> Optional[tuple[np.ndarray, list[np.ndarray], float]]:
        """가능한 수직에 가까운 하향각 순으로 탐색하되, 급격한 관절 점프(팔꿈치 뒤집힘)가 없는 해를 우선 선택한다."""
        x_dir = -1.0 if float(hover_xyz[0]) < 0.0 else 1.0
        tilt_candidates = []
        for t in (self._place_tilt_deg, 45.0, 50.0, 55.0, 60.0, 65.0, 70.0):
            if t not in tilt_candidates:
                tilt_candidates.append(t)

        smooth_jump_limit = math.radians(95.0)
        step_jump_limit = math.radians(35.0)
        fallback_best: Optional[tuple[float, np.ndarray, list[np.ndarray], float]] = None

        def _max_jump(a: np.ndarray, b: np.ndarray) -> float:
            diff = (b - a + math.pi) % (2.0 * math.pi) - math.pi
            return float(np.max(np.abs(diff)))

        def _eval_candidate(quat: np.ndarray, tilt_val: float):
            nonlocal fallback_best
            q_hover, ok_h = self._kin.inverse_kinematics(hover_xyz, quat, warm_start=warm_start)
            if not ok_h:
                return None
            path, ok_p = self._kin.plan_cartesian_line(hover_xyz, bottom_xyz, quat, steps=steps, warm_start=q_hover)
            if not ok_p or not path:
                return None
            hover_jump = _max_jump(warm_start, q_hover)
            path_jump = max((_max_jump(path[k], path[k + 1]) for k in range(len(path) - 1)), default=0.0)
            worst_jump = max(hover_jump, path_jump)
            if hover_jump <= smooth_jump_limit and path_jump <= step_jump_limit:
                return q_hover, path, float(tilt_val)
            if fallback_best is None or worst_jump < fallback_best[0]:
                fallback_best = (worst_jump, q_hover, path, float(tilt_val))
            return None

        for tilt in tilt_candidates:
            quat = build_downward_place_quat(tilt_deg=tilt, x_dir=x_dir)
            res = _eval_candidate(quat, tilt)
            if res is not None:
                return res
        # 최종 폴백: 수평 자세
        quat_h = build_horizontal_approach_quat(bottom_xyz)
        res_h = _eval_candidate(quat_h, 90.0)
        if res_h is not None:
            return res_h
        if fallback_best is not None:
            return fallback_best[1], fallback_best[2], fallback_best[3]
        return None

    def _on_place(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        wait_clock_started(self._now, rclpy.ok)
        with self._lock:
            q_cur = None if self._current_arm is None else self._current_arm.copy()
            slot_xyz = None if self._target_xyz is None else self._target_xyz.copy()
            pad_ref = float(self._current_pad_comp)
        if q_cur is None or slot_xyz is None:
            res.success = False
            res.message = 'NO_JOINT_STATES_OR_PLACE_TARGET'
            return res

        loader_id = 'back' if float(slot_xyz[0]) < 0.0 else 'front'
        transit_nom = self._transit_by_loader[loader_id]
        crate_floor_z = float(self._crate_center_by_loader[loader_id][2])
        drop_state: dict = {'lost_since': None}
        drop_guard = (pad_ref, drop_state)

        def _abort_dropped(stage_tag: str, reason: str, lift_to_q: Optional[np.ndarray] = None) -> Trigger.Response:
            self.get_logger().warn(
                f'[PlaceBerry][{loader_id}] 이송 중 딸기 탈락 감지 ({stage_tag}: {reason}) -> '
                '즉시 적재 중단·그리퍼 개방 (상자 슬롯 미커밋)'
            )
            self._call_release()
            if lift_to_q is not None:
                with self._lock:
                    q_now = None if self._current_arm is None else self._current_arm.copy()
                if q_now is not None:
                    self._ramp(q_now, lift_to_q, min_dur=0.6, speed_rad_s=self._return_spd_rad)
            res.success = False
            res.message = f'DROPPED_IN_TRANSIT({stage_tag}:{reason})'
            return res

        # 이송 출발 직전 이미 떨어졌는지 빠른 확인 (절단 후퇴 중 탈락 방지)
        if self._enable_drop_detect:
            t_chk = self._now() + self._drop_debounce_s + 0.02
            while rclpy.ok() and self._now() < t_chk:
                dropped, reason = self._check_drop(pad_ref, drop_state)
                if dropped:
                    return _abort_dropped('PRE_CARRY', reason)
                if drop_state['lost_since'] is None:
                    break
                self._sleep(0.02)

        # 0/4: 저고도 콤팩트 접힘 자세 (반경 33.5 cm, 하향 40° 유지 -> 천장으로 팔 들지 않고 바로 회전)
        q_pull = np.array(
            [
                float(q_cur[0]),
                math.radians(-45.0),
                math.radians(115.0),
                0.0,
                math.radians(60.0),
                math.radians(90.0),
            ],
            dtype=float,
        )
        self.get_logger().info(
            f'[PlaceBerry][{loader_id}] 0/4 저고도 콤팩트 접힘 (J1={math.degrees(q_cur[0]):.1f}° 유지)'
        )
        ok_step, drop_reason = self._ramp(
            q_cur, q_pull, min_dur=1.2, speed_rad_s=self._carry_spd_rad, drop_guard=drop_guard
        )
        if not ok_step:
            return _abort_dropped('PULL_BACK', drop_reason)

        # 1a/4: 통로 중앙에서 최단각 회전 (팔 반경 33.5 cm -> 양쪽 베드 간섭 0)
        j1_goal = float(q_pull[0]) + ((float(transit_nom[0]) - float(q_pull[0]) + math.pi) % (2.0 * math.pi) - math.pi)
        q_turn = q_pull.copy()
        q_turn[0] = j1_goal
        self.get_logger().info(
            f'[PlaceBerry][{loader_id}] 1a/4 중앙 회전 (J1 {math.degrees(q_pull[0]):.1f}° -> {math.degrees(j1_goal):.1f}°)'
        )
        ok_step, drop_reason = self._ramp(
            q_pull, q_turn, min_dur=1.8, speed_rad_s=self._carry_spd_rad, drop_guard=drop_guard
        )
        if not ok_step:
            return _abort_dropped('CENTER_TURN', drop_reason)

        # 1b/4: 저고도 하향 45° 상자 스캔 자세로 짧게 전개 -> D455 Depth로 빈 공간 & 표면 높이 탐색
        q_transit = q_turn + ((transit_nom - q_turn + math.pi) % (2.0 * math.pi) - math.pi)
        self.get_logger().info(
            f'[PlaceBerry][{loader_id}] 1b/4 저고도 하향 45° 상자 Depth 스캔 이동 (기본 슬롯 {np.round(slot_xyz, 3)})'
        )
        ok_step, drop_reason = self._ramp(
            q_turn, q_transit, min_dur=1.4, speed_rad_s=self._carry_spd_rad, drop_guard=drop_guard
        )
        if not ok_step:
            return _abort_dropped('TRANSIT', drop_reason)

        measured_surface_z = crate_floor_z
        if self._use_depth:
            self._sleep(0.35 * self._time_scale)
            dropped, drop_reason = self._check_drop(pad_ref, drop_state)
            if dropped:
                return _abort_dropped('CRATE_SCAN', drop_reason)
            found = self._try_depth_empty_slot(loader_id=loader_id)
            if found is not None:
                slot_xyz, measured_surface_z = found
            else:
                self.get_logger().info(
                    f'[PlaceBerry/Depth][{loader_id}] 상자 스캔 포인트 부족 -> 예약 슬롯 + 하강 중 실시간 Depth 측정'
                )

        # 2/4: 하향 45°~30° 틸트 호버 -> 실제 Depth 바닥/표면 + 딸기 길이 오프셋(5.5cm)까지 부드럽게 하강
        surface_base_z = min(measured_surface_z, crate_floor_z)
        hover_z = max(float(slot_xyz[2]) + self._hover_dz, measured_surface_z + self._berry_len_offset + 0.16)
        floor_limit_z = surface_base_z + self._berry_len_offset + 0.005
        hover_xyz = np.array([float(slot_xyz[0]), float(slot_xyz[1]), hover_z], dtype=float)
        bottom_xyz = np.array([float(slot_xyz[0]), float(slot_xyz[1]), floor_limit_z], dtype=float)

        planned = self._plan_tilted_descent(hover_xyz, bottom_xyz, warm_start=q_transit, steps=16)
        if planned is None:
            res.success = False
            res.message = f'IK_FAIL_PLACE for {np.round(slot_xyz, 3)}'
            self.get_logger().error(f'[PlaceBerry] {res.message}')
            return res
        q_hover, descend_path, used_tilt = planned
        self.get_logger().info(
            f'[PlaceBerry][{loader_id}] 2/4 하향 {90.0 - used_tilt:.0f}° 틸트 호버 이동 '
            f'({np.round(hover_xyz, 3)}) -> Depth 바닥 밀착 하강 시작 '
            f'(측정 표면={measured_surface_z:.3f}m, 목표 방출={measured_surface_z + self._release_h:.3f}m)'
        )
        ok_step, drop_reason = self._ramp(
            q_transit, q_hover, min_dur=1.8, speed_rad_s=self._carry_spd_rad, drop_guard=drop_guard
        )
        if not ok_step:
            return _abort_dropped('HOVER', drop_reason)

        slot_xy = (float(slot_xyz[0]), float(slot_xyz[1]))
        live_surface_z = measured_surface_z
        stop_tcp_z = float(np.clip(live_surface_z + self._release_h, floor_limit_z, hover_z - 0.03))
        depth_locked = False
        reached_idx = 0
        for k in range(len(descend_path) - 1):
            cur_pos, _ = self._kin.forward_kinematics(descend_path[k])
            cur_z = float(cur_pos[2])
            # D455 근거리 사각지대(표면 위 14 cm 이하) 진입 전까지만 실시간 Depth 갱신 후 락인(Lock-in)
            if self._use_depth and not depth_locked:
                if cur_z <= live_surface_z + 0.14:
                    depth_locked = True
                    self.get_logger().info(
                        f'[PlaceBerry/Depth][{loader_id}] 근접 구간 진입 -> 표면 높이 락인 '
                        f'(surface_z={live_surface_z:.3f}m, 목표 방출 TCP z={stop_tcp_z:.3f}m)'
                    )
                else:
                    # 자기 그리퍼/들고 있는 딸기 자체를 바닥으로 오인하지 않도록 cur_z - 0.06 m 이하만 측정
                    z_cap = min(cur_z - 0.06, measured_surface_z + 0.08)
                    probe = self._measure_live_surface_z(slot_xy, surface_base_z, z_max_override=z_cap)
                    if probe is not None:
                        z_meas, n_pts = probe
                        z_bounded = float(np.clip(z_meas, surface_base_z - 0.03, measured_surface_z + 0.06))
                        live_surface_z = 0.5 * live_surface_z + 0.5 * z_bounded
                        stop_tcp_z = float(np.clip(live_surface_z + self._release_h, floor_limit_z, hover_z - 0.03))
                        self.get_logger().info(
                            f'[PlaceBerry/Depth][{loader_id}] step {k + 1}/{len(descend_path) - 1}: '
                            f'표면 z={z_meas:.3f}m (보정 {live_surface_z:.3f}m, {n_pts}pts) -> 목표 정지 TCP z={stop_tcp_z:.3f}m'
                        )
            next_pos, _ = self._kin.forward_kinematics(descend_path[k + 1])
            next_z = float(next_pos[2])
            ok_step, drop_reason = self._ramp(
                descend_path[k],
                descend_path[k + 1],
                min_dur=0.35,
                speed_rad_s=self._descent_spd_rad,
                settle=False,
                drop_guard=drop_guard,
            )
            if not ok_step:
                return _abort_dropped(f'DESCENT_{k + 1}', drop_reason, lift_to_q=q_hover)
            reached_idx = k + 1
            if next_z <= stop_tcp_z:
                self._wait_settled(descend_path[reached_idx])
                self.get_logger().info(
                    f'[PlaceBerry/Depth][{loader_id}] 소프트 착지 높이 도달 '
                    f'(tcp_z={next_z:.3f}m, surface_z={live_surface_z:.3f}m, 여유={(next_z - live_surface_z) * 1000:.0f}mm) -> 하강 정지'
                )
                break
        else:
            self._wait_settled(descend_path[reached_idx])

        # 3/4: 부드럽게 그리퍼 개방 (딸기 충격 최소화)
        self.get_logger().info(f'[PlaceBerry][{loader_id}] 3/4 그리퍼 소프트 방출 (0.0 rad 개방)')
        ok_rel, msg_rel = self._call_release()
        if not ok_rel:
            res.success = False
            res.message = f'RELEASE_FAIL: {msg_rel}'
            return res
        self._sleep(self._drop_settle)

        # 4/4: 빈손 고속 상승 복귀
        self.get_logger().info(f'[PlaceBerry][{loader_id}] 4/4 빈손 상승 복귀')
        self._ramp(descend_path[reached_idx], q_hover, min_dur=0.6, speed_rad_s=self._return_spd_rad)
        self._ramp(q_hover, q_transit, min_dur=0.7, speed_rad_s=self._return_spd_rad)

        final_pos, _ = self._kin.forward_kinematics(descend_path[reached_idx])
        res.success = True
        res.message = f'PLACED({loader_id}) at {np.round(final_pos, 3).tolist()} (surf_z={live_surface_z:.3f}m)'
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
