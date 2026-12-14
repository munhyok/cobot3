"""
3단계: 구역 진입 판정(2D AABB + 히스테리시스 + FSM), 저속 전환 및 RGB-D 스트림 감시 노드.

실행: ros2 run taewon_nav_vision zone_camera_bridge
"""

import math
from pathlib import Path
from typing import Optional

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

try:
    from dsr_msgs2.srv import MoveJoint
except ImportError:
    MoveJoint = None

from taewon_nav_vision.nav_exception_handler import (
    ERR_CAMERA_FRAME_DROP,
    NavExceptionHandler,
)
from taewon_nav_vision.zone_manager import DEFAULT_ZONES_YAML, ZoneManager
from tf2_ros import Buffer, TransformException, TransformListener

# ============================================================
# 1. 상수
# ============================================================
DEFAULT_CHECK_RATE_HZ = 15.0  # Hz
DEFAULT_NORMAL_SPEED_MPS = 0.50  # m/s
M0609_JOINT_NAMES = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
DEFAULT_SCAN_POSE_DEG = [78.0, -25.0, 95.0, 0.0, 50.0, 90.0]  # deg (1.30m 통로용 전방 12도 측면 조준)
DEFAULT_RIGHT_SCAN_POSE_DEG = [-78.0, -25.0, 95.0, 0.0, 50.0, 90.0]  # deg (우측 -78도 대칭)
DEFAULT_HOME_POSE_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]  # deg
DEFAULT_ARM_PRE_SCAN_MARGIN_M = 0.8  # m (구역 진입 전 미리 Scan Pose 전환 여유 거리)
DEFAULT_ARM_SWITCH_SETTLE_SEC = 1.6  # s (Home(0도) 경유 후 반대편 회전 대기 시간)
DEFAULT_ARM_RAMP_DURATION_SEC = 1.5  # s (차체 흔들림 방지를 위한 관절 보간 시간)
DEFAULT_ARM_RAMP_RATE_HZ = 30.0  # Hz (관절 보간 발행 주기)
SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """쿼터니언에서 평면 yaw(rad)를 계산한다."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


# ============================================================
# 2. ZoneCameraBridgeNode 클래스
# ============================================================
class ZoneCameraBridgeNode(Node):
    """구역 진입 시 저속 전환 신호와 RGB-D 프레임 헬스 상태를 발행한다."""

    def __init__(self) -> None:
        super().__init__('zone_camera_bridge')

        self.declare_parameter('zones_yaml', str(DEFAULT_ZONES_YAML))
        self.declare_parameter('normal_speed_mps', DEFAULT_NORMAL_SPEED_MPS)
        self.declare_parameter('check_rate_hz', DEFAULT_CHECK_RATE_HZ)
        self.declare_parameter('use_arm_scan_pose', False)
        self.declare_parameter('arm_control_mode', 'joint_state')
        self.declare_parameter('arm_pre_scan_margin_m', DEFAULT_ARM_PRE_SCAN_MARGIN_M)
        self.declare_parameter('arm_switch_settle_sec', DEFAULT_ARM_SWITCH_SETTLE_SEC)
        self.declare_parameter('arm_ramp_duration_sec', DEFAULT_ARM_RAMP_DURATION_SEC)
        self.declare_parameter('arm_ramp_rate_hz', DEFAULT_ARM_RAMP_RATE_HZ)
        self.declare_parameter('scan_pose_deg', DEFAULT_SCAN_POSE_DEG)
        self.declare_parameter('right_scan_pose_deg', DEFAULT_RIGHT_SCAN_POSE_DEG)
        self.declare_parameter('home_pose_deg', DEFAULT_HOME_POSE_DEG)

        zones_path = Path(self.get_parameter('zones_yaml').get_parameter_value().string_value)
        self._normal_speed_mps = (
            self.get_parameter('normal_speed_mps').get_parameter_value().double_value
        )
        check_rate_hz = self.get_parameter('check_rate_hz').get_parameter_value().double_value
        self._use_arm_scan_pose = (
            self.get_parameter('use_arm_scan_pose').get_parameter_value().bool_value
        )
        self._arm_control_mode = (
            self.get_parameter('arm_control_mode').get_parameter_value().string_value
        )
        self._arm_pre_scan_margin_m = (
            self.get_parameter('arm_pre_scan_margin_m').get_parameter_value().double_value
        )
        self._arm_switch_settle_sec = (
            self.get_parameter('arm_switch_settle_sec').get_parameter_value().double_value
        )
        self._arm_ramp_duration_sec = (
            self.get_parameter('arm_ramp_duration_sec').get_parameter_value().double_value
        )
        self._arm_ramp_rate_hz = (
            self.get_parameter('arm_ramp_rate_hz').get_parameter_value().double_value
        )
        self._scan_pose_deg = list(
            self.get_parameter('scan_pose_deg').get_parameter_value().double_array_value
        )
        self._right_scan_pose_deg = list(
            self.get_parameter('right_scan_pose_deg').get_parameter_value().double_array_value
        )
        self._home_pose_deg = list(
            self.get_parameter('home_pose_deg').get_parameter_value().double_array_value
        )
        self._joint_cmd_pub = self.create_publisher(JointState, 'joint_command', 10)
        self._move_joint_client = (
            self.create_client(MoveJoint, 'dsr01/motion/move_joint')
            if (
                self._use_arm_scan_pose
                and self._arm_control_mode == 'move_joint'
                and MoveJoint is not None
            )
            else None
        )

        self._zone_manager = ZoneManager(zones_path)
        self._exception_handler = NavExceptionHandler()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._latest_pose: Optional[tuple] = None
        self._last_active_state: Optional[bool] = None
        self._arm_in_scan_pose: Optional[bool] = None
        self._arm_scan_side_state: Optional[str] = None
        self._arm_locked = False
        self._pending_arm_pose: Optional[tuple] = None  # (target_sec, target_deg, unlock_after)
        self._current_arm_deg: list = list(self._home_pose_deg)
        self._arm_ramp: Optional[tuple] = None  # (start_sec, dur_sec, start_deg, target_deg)

        self._active_pub = self.create_publisher(Bool, 'zone/active', 10)
        self._speed_pub = self.create_publisher(Float32, 'zone/speed_limit', 10)
        self._zone_id_pub = self.create_publisher(String, 'zone/active_id', 10)
        self._scan_side_pub = self.create_publisher(String, 'arm/scan_side', 10)

        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(JointState, 'joint_states', self._on_joint_states, 10)
        self.create_subscription(Bool, 'arm/harvest_lock', self._on_harvest_lock, 10)
        self.create_subscription(Bool, 'nav/resume_event', self._on_resume_event, 10)
        self.create_subscription(
            Image, 'camera/color/image_raw', self._on_camera_frame, SENSOR_QOS
        )
        self.create_subscription(
            Image, 'camera/depth/image_raw', self._on_camera_frame, SENSOR_QOS
        )

        self._switch_right_srv = self.create_service(
            Trigger, 'arm/switch_to_right_scan', self._on_switch_to_right_scan
        )
        self._restore_left_srv = self.create_service(
            Trigger, 'arm/restore_left_scan', self._on_restore_left_scan
        )

        self._timer = self.create_timer(1.0 / check_rate_hz, self._on_timer)
        self._ramp_timer = self.create_timer(
            1.0 / max(1.0, self._arm_ramp_rate_hz), self._on_arm_ramp_timer
        )
        self.get_logger().info(f'구역 감시 시작: {zones_path.name}')

    def _now_sec(self) -> float:
        """현재 ROS 시각을 초(s) 단위로 반환한다."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        """Odometry에서 로봇 평면 좌표 (x, y, yaw)를 갱신한다."""
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = _yaw_from_quaternion(ori.x, ori.y, ori.z, ori.w)
        self._latest_pose = (float(pos.x), float(pos.y), yaw)
        self._exception_handler.mark_received('odom', self._now_sec())

    def _on_camera_frame(self, _msg: Image) -> None:
        """RGB-D 카메라 프레임 수신 시각을 갱신한다."""
        self._exception_handler.mark_received('camera', self._now_sec())

    def _on_joint_states(self, msg: JointState) -> None:
        """현재 매니퓰레이터 관절 각도(deg)를 갱신해 보간 시작점으로 사용한다."""
        if self._arm_ramp is not None or not msg.name:
            return
        name_to_pos = dict(zip(msg.name, msg.position))
        if all(j in name_to_pos for j in M0609_JOINT_NAMES):
            self._current_arm_deg = [
                math.degrees(float(name_to_pos[j])) for j in M0609_JOINT_NAMES
            ]

    def _publish_arm_joint_deg(self, deg_list: list) -> None:
        """지정된 6축 각도(deg)를 /joint_command로 발행한다."""
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = list(M0609_JOINT_NAMES)
        js.position = [math.radians(float(v)) for v in deg_list]
        self._joint_cmd_pub.publish(js)
        self._current_arm_deg = [float(v) for v in deg_list]

    def _on_arm_ramp_timer(self) -> None:
        """Smoothstep 보간으로 관절 목표를 분할 발행해 반작용 흔들림을 억제한다."""
        if self._arm_ramp is None:
            return
        start_sec, dur_sec, start_deg, target_deg = self._arm_ramp
        elapsed = self._now_sec() - start_sec
        if elapsed >= dur_sec or dur_sec <= 0.0:
            self._publish_arm_joint_deg(target_deg)
            self._arm_ramp = None
            return
        s = max(0.0, min(1.0, elapsed / dur_sec))
        alpha = s * s * (3.0 - 2.0 * s)  # Smoothstep (시작·끝 가감속=0)
        interp = [a + (b - a) * alpha for a, b in zip(start_deg, target_deg)]
        self._publish_arm_joint_deg(interp)

    def _on_harvest_lock(self, msg: Bool) -> None:
        """수확 중 팔 자동 제어 잠금 상태를 갱신한다."""
        self._arm_locked = bool(msg.data)

    def _on_resume_event(self, msg: Bool) -> None:
        """주행 재개 시 팔 잠금을 해제하고 좌측 Scan Pose 복귀를 허용한다."""
        if msg.data:
            self._arm_locked = False
            self._pending_arm_pose = None
            self._arm_in_scan_pose = None

    def _schedule_via_home(self, target_deg: list, side_label: str, unlock_after: bool) -> None:
        """Home Pose(0도) 경유 후 목표 스캔 자세로 안전 회전하도록 예약한다."""
        self._arm_locked = True
        self._send_arm_pose(self._home_pose_deg)
        self._scan_side_pub.publish(String(data='home'))
        due_sec = self._now_sec() + max(
            0.0, self._arm_switch_settle_sec, self._arm_ramp_duration_sec
        )
        self._pending_arm_pose = (due_sec, list(target_deg), side_label, unlock_after)
        self.get_logger().info(f'Home(0도) 경유 -> {side_label} 스캔 전환 예약')

    def _on_switch_to_right_scan(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """차체 정지 상태에서 Home(0도) 경유 우측(-60도) 스캔 자세로 전환한다."""
        self._schedule_via_home(self._right_scan_pose_deg, 'right', unlock_after=False)
        response.success = True
        response.message = 'Home(0도) 경유 우측(-60도) 스캔 전환 시작'
        return response

    def _on_restore_left_scan(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """Home(0도) 경유 좌측(+60도) 스캔 자세로 복귀하고 잠금을 해제한다."""
        self._schedule_via_home(self._scan_pose_deg, 'left', unlock_after=True)
        response.success = True
        response.message = 'Home(0도) 경유 좌측(+60도) 스캔 복귀 시작'
        return response

    def _send_arm_pose(self, target_deg: list) -> None:
        """Scan Pose / Home Pose 전환을 설정된 제어 모드(joint_state / move_joint)로 요청한다."""
        if not self._use_arm_scan_pose:
            return

        if self._arm_control_mode == 'joint_state':
            if self._arm_ramp_duration_sec <= 0.0:
                self._publish_arm_joint_deg(target_deg)
            else:
                self._arm_ramp = (
                    self._now_sec(),
                    self._arm_ramp_duration_sec,
                    list(self._current_arm_deg),
                    [float(v) for v in target_deg],
                )
            return

        if self._move_joint_client is None or not self._move_joint_client.service_is_ready():
            return
        req = MoveJoint.Request()
        req.pos = [float(v) for v in target_deg]
        req.vel = 30.0
        req.acc = 30.0
        req.time = 0.0
        req.sync_type = 0
        self._move_joint_client.call_async(req)

    def _get_robot_pose_2d(self) -> Optional[tuple]:
        """TF2(map -> base_link)를 우선 조회하고, 미수신 시 /odom 좌표로 폴백한다."""
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                self._zone_manager.frame_id, 'base_link', rclpy.time.Time()
            )
            tr = tf_msg.transform.translation
            rot = tf_msg.transform.rotation
            yaw = _yaw_from_quaternion(rot.x, rot.y, rot.z, rot.w)
            self._exception_handler.mark_received('tf', self._now_sec())
            return (float(tr.x), float(tr.y), yaw)
        except TransformException:
            return self._latest_pose

    def _target_scan_zone_side(
        self, x_m: float, y_m: float, active_zone: Optional[object]
    ) -> Optional[str]:
        """구역 활성 중이거나 진입 전 여유 거리 이내일 때 목표 스캔 방향(left/right)을 반환한다."""
        if active_zone is not None:
            return 'right' if active_zone.side == 'right_pass' else 'left'
        margin = self._arm_pre_scan_margin_m
        if margin <= 0.0:
            return None
        for z in self._zone_manager.zones.values():
            if z.status == 'DONE':
                continue
            if (
                (z.x1 - margin) <= x_m <= (z.x2 + margin)
                and (z.y1 - margin) <= y_m <= (z.y2 + margin)
            ):
                return 'right' if z.side == 'right_pass' else 'left'
        return None

    def _on_timer(self) -> None:
        """주기적으로 구역 진입 여부를 판정하고 저속 전환 및 E3 드롭을 확인한다."""
        pose_2d = self._get_robot_pose_2d()
        if pose_2d is None:
            return

        x_m, y_m, yaw_rad = pose_2d
        active_zone = self._zone_manager.update(x_m, y_m, yaw_rad)
        is_active = active_zone is not None
        speed_limit = active_zone.max_speed_mps if is_active else self._normal_speed_mps

        self._active_pub.publish(Bool(data=is_active))
        self._speed_pub.publish(Float32(data=float(speed_limit)))
        self._zone_id_pub.publish(String(data=active_zone.zone_id if is_active else ''))

        if is_active != self._last_active_state:
            if is_active:
                self.get_logger().info(
                    f'구역 진입({active_zone.zone_id}): 저속 전환 {speed_limit:.2f} m/s'
                )
            else:
                self.get_logger().info(
                    f'구역 이탈: 일반 주행 {speed_limit:.2f} m/s 복귀'
                )
            self._last_active_state = is_active

        if self._pending_arm_pose is not None:
            due_sec, target_deg, side_label, unlock_after = self._pending_arm_pose
            if self._now_sec() >= due_sec:
                self._send_arm_pose(target_deg)
                self._scan_side_pub.publish(String(data=side_label))
                self._pending_arm_pose = None
                self._arm_in_scan_pose = True
                if unlock_after:
                    self._arm_locked = False
                self.get_logger().info(f'{side_label} Scan Pose 전환 완료: {target_deg}')

        target_side = self._target_scan_zone_side(x_m, y_m, active_zone)
        want_scan = target_side is not None
        if not self._arm_locked and (
            want_scan != self._arm_in_scan_pose
            or (want_scan and target_side != self._arm_scan_side_state)
        ):
            if want_scan:
                pose_deg = (
                    self._right_scan_pose_deg if target_side == 'right' else self._scan_pose_deg
                )
                self.get_logger().info(f'Scan Pose 전환({target_side}): {pose_deg}')
                self._send_arm_pose(pose_deg)
                self._scan_side_pub.publish(String(data=target_side))
                self._arm_scan_side_state = target_side
            else:
                self.get_logger().info('Home Pose 복귀')
                self._send_arm_pose(self._home_pose_deg)
                self._scan_side_pub.publish(String(data='home'))
                self._arm_scan_side_state = 'home'
            self._arm_in_scan_pose = want_scan

        health = self._exception_handler.check_health(self._now_sec(), in_active_zone=is_active)
        if health.error_code == ERR_CAMERA_FRAME_DROP:
            self.get_logger().warn(
                f'[E3] {health.detail} (누적 {self._exception_handler.camera_drop_count}회)'
            )


def main(args: Optional[list] = None) -> None:
    """ROS 2 노드를 실행한다."""
    rclpy.init(args=args)
    node = ZoneCameraBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
