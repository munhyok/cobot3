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
DEFAULT_SCAN_POSE_DEG = [60.0, -25.0, 95.0, 0.0, 50.0, 90.0]  # deg (전방 30도 대각선 + 하향 30도 딸기 조준)
DEFAULT_HOME_POSE_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]  # deg
DEFAULT_ARM_PRE_SCAN_MARGIN_M = 0.8  # m (구역 진입 전 미리 Scan Pose 전환 여유 거리)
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
        self.declare_parameter('scan_pose_deg', DEFAULT_SCAN_POSE_DEG)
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
        self._scan_pose_deg = list(
            self.get_parameter('scan_pose_deg').get_parameter_value().double_array_value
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

        self._active_pub = self.create_publisher(Bool, 'zone/active', 10)
        self._speed_pub = self.create_publisher(Float32, 'zone/speed_limit', 10)
        self._zone_id_pub = self.create_publisher(String, 'zone/active_id', 10)

        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(
            Image, 'camera/color/image_raw', self._on_camera_frame, SENSOR_QOS
        )
        self.create_subscription(
            Image, 'camera/depth/image_raw', self._on_camera_frame, SENSOR_QOS
        )

        self._timer = self.create_timer(1.0 / check_rate_hz, self._on_timer)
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

    def _send_arm_pose(self, target_deg: list) -> None:
        """Scan Pose / Home Pose 전환을 설정된 제어 모드(joint_state / move_joint)로 요청한다."""
        if not self._use_arm_scan_pose:
            return

        if self._arm_control_mode == 'joint_state':
            js = JointState()
            js.header.stamp = self.get_clock().now().to_msg()
            js.name = list(M0609_JOINT_NAMES)
            js.position = [math.radians(float(v)) for v in target_deg]
            self._joint_cmd_pub.publish(js)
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

    def _should_arm_scan(self, x_m: float, y_m: float, is_active: bool) -> bool:
        """구역 활성 중이거나 진입 전 여유 거리 이내일 때 Scan Pose 유지를 요청한다."""
        if is_active:
            return True
        margin = self._arm_pre_scan_margin_m
        if margin <= 0.0:
            return False
        for z in self._zone_manager.zones.values():
            if z.status == 'DONE':
                continue
            if (
                (z.x1 - margin) <= x_m <= (z.x2 + margin)
                and (z.y1 - margin) <= y_m <= (z.y2 + margin)
            ):
                return True
        return False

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

        want_scan = self._should_arm_scan(x_m, y_m, is_active)
        if want_scan != self._arm_in_scan_pose:
            if want_scan:
                self.get_logger().info(f'Scan Pose 전환: {self._scan_pose_deg}')
                self._send_arm_pose(self._scan_pose_deg)
            else:
                self.get_logger().info('Home Pose 복귀')
                self._send_arm_pose(self._home_pose_deg)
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
