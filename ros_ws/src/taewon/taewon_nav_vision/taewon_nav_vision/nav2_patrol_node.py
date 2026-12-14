"""
2·5단계: 통로 주행, 구역 저속 전환, 딸기 확정 시 정지 및 /robot/world_pose 인계 노드.

실행: ros2 run taewon_nav_vision nav2_patrol_node
"""

import math
from pathlib import Path
from typing import List, Optional

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
from taewon_nav_vision.nav_exception_handler import ERR_NONE, NavExceptionHandler
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray
import yaml

# ============================================================
# 1. 상수
# ============================================================
STATE_MOVING = 'NAV_MOVING'
STATE_STOPPING = 'NAV_STOPPING'
STATE_STOPPED_BY_TARGET = 'NAV_STOPPED_BY_TARGET'
STATE_ROW_COMPLETED = 'NAV_ROW_COMPLETED'
STATE_ERROR_STOP = 'ERR_STOP'
STATE_MANUAL = 'NAV_MANUAL'

DEFAULT_CONTROL_HZ = 20.0  # Hz
DEFAULT_NORMAL_SPEED_MPS = 0.50  # m/s
DEFAULT_ZONE_SPEED_MPS = 0.25  # m/s
DEFAULT_STOP_VEL_MPS = 0.005  # m/s
DEFAULT_GOAL_X_M = 2.0  # m (1m 접근 + 1m 구역 종점)
DEFAULT_IMAGE_WIDTH_PX = 1280.0  # px (Isaac Sim D455 해상도)
DEFAULT_BBOX_X_TOL_PX = 40.0  # px
DEFAULT_ALIGN_SPEED_MPS = 0.05  # m/s
DEFAULT_MAX_ALIGN_SEC = 2.0  # s (정렬 무한 진동 방지)
DEFAULT_SENSOR_TIMEOUT_SEC = 0.200  # s (200ms)
DEFAULT_WP_PASS_RADIUS_M = 0.25  # m (Waypoint 통과 판정 반경)
DEFAULT_WAYPOINTS_YAML = Path(__file__).resolve().parents[1] / 'config' / 'nav_waypoints.yaml'

WORLD_POSE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


# ============================================================
# 2. Nav2PatrolNode 클래스
# ============================================================
class Nav2PatrolNode(Node):
    """1m 테스트 및 통로 주행 제어, 정지 안정화, /robot/world_pose 발행을 수행한다."""

    def __init__(self) -> None:
        super().__init__('nav2_patrol_node')

        self.declare_parameter('goal_x_m', DEFAULT_GOAL_X_M)
        self.declare_parameter('normal_speed_mps', DEFAULT_NORMAL_SPEED_MPS)
        self.declare_parameter('zone_speed_mps', DEFAULT_ZONE_SPEED_MPS)
        self.declare_parameter('stop_vel_threshold_mps', DEFAULT_STOP_VEL_MPS)
        self.declare_parameter('align_enabled', False)
        self.declare_parameter('image_width_px', DEFAULT_IMAGE_WIDTH_PX)
        self.declare_parameter('bbox_x_tol_px', DEFAULT_BBOX_X_TOL_PX)
        self.declare_parameter('max_align_sec', DEFAULT_MAX_ALIGN_SEC)
        self.declare_parameter('sensor_timeout_sec', DEFAULT_SENSOR_TIMEOUT_SEC)
        self.declare_parameter('auto_recover_sensor_timeout', True)
        self.declare_parameter('use_nav2_action', False)
        self.declare_parameter('waypoints_yaml', str(DEFAULT_WAYPOINTS_YAML))
        self.declare_parameter('wp_pass_radius_m', DEFAULT_WP_PASS_RADIUS_M)

        self._goal_x_m = self.get_parameter('goal_x_m').get_parameter_value().double_value
        self._normal_speed_mps = (
            self.get_parameter('normal_speed_mps').get_parameter_value().double_value
        )
        self._zone_speed_mps = (
            self.get_parameter('zone_speed_mps').get_parameter_value().double_value
        )
        self._stop_vel_mps = (
            self.get_parameter('stop_vel_threshold_mps').get_parameter_value().double_value
        )
        self._align_enabled = (
            self.get_parameter('align_enabled').get_parameter_value().bool_value
        )
        self._image_width_px = (
            self.get_parameter('image_width_px').get_parameter_value().double_value
        )
        self._bbox_x_tol_px = (
            self.get_parameter('bbox_x_tol_px').get_parameter_value().double_value
        )
        self._max_align_sec = (
            self.get_parameter('max_align_sec').get_parameter_value().double_value
        )
        sensor_timeout_sec = (
            self.get_parameter('sensor_timeout_sec').get_parameter_value().double_value
        )
        self._auto_recover = (
            self.get_parameter('auto_recover_sensor_timeout').get_parameter_value().bool_value
        )
        self._use_nav2_action = (
            self.get_parameter('use_nav2_action').get_parameter_value().bool_value
        )
        wp_path = Path(self.get_parameter('waypoints_yaml').get_parameter_value().string_value)
        self._wp_pass_radius_m = (
            self.get_parameter('wp_pass_radius_m').get_parameter_value().double_value
        )
        self._waypoints: List[PoseStamped] = (
            self._load_waypoints(wp_path) if self._use_nav2_action else []
        )
        self._next_wp_idx: int = 0
        self._sent_start_idx: int = 0
        self._sent_wp_count: int = 0
        self._nav2_goal_handle = None
        self._nav2_goal_sent = False

        self._state = STATE_MOVING
        self._zone_active = False
        self._speed_limit_mps = self._normal_speed_mps
        self._latest_odom: Optional[Odometry] = None
        self._latest_bbox_x_px: Optional[float] = None
        self._latest_scan_side: Optional[str] = None
        self._stopping_start_sec: Optional[float] = None
        self._world_pose_sent = False
        self._last_err_log_sec = 0.0
        self._exception_handler = NavExceptionHandler(sensor_timeout_sec=sensor_timeout_sec)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._speed_limit_pub = self.create_publisher(SpeedLimit, 'speed_limit', 10)
        self._world_pose_pub = self.create_publisher(
            PoseStamped, 'robot/world_pose', WORLD_POSE_QOS
        )
        self._resume_event_pub = self.create_publisher(Bool, 'nav/resume_event', 10)
        self._nav2_client = (
            ActionClient(self, NavigateThroughPoses, 'navigate_through_poses')
            if self._use_nav2_action
            else None
        )

        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(Bool, 'zone/active', self._on_zone_active, 10)
        self.create_subscription(Float32, 'zone/speed_limit', self._on_speed_limit, 10)
        self.create_subscription(
            Bool, 'vision/strawberry_detected', self._on_strawberry_detected, 10
        )
        self.create_subscription(
            Detection2DArray, 'vision/strawberry_1st_det', self._on_detections, 10
        )
        self.create_subscription(String, 'arm/scan_side', self._on_scan_side, 10)
        self.create_subscription(Bool, 'nav/manual_override', self._on_manual_override, 10)

        self._resume_srv = self.create_service(
            Trigger, 'nav/resume_patrol', self._on_resume_patrol
        )
        self._timer = self.create_timer(1.0 / DEFAULT_CONTROL_HZ, self._on_control_loop)
        self.get_logger().info(f'주행 제어 노드 시작 (목표 x={self._goal_x_m:.2f} m)')

    @staticmethod
    def _load_waypoints(wp_path: Path) -> List[PoseStamped]:
        """nav_waypoints.yaml에서 map 기준 PoseStamped 목록을 로드한다."""
        if not wp_path.exists():
            return []
        with wp_path.open('r', encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
        cfg = raw.get('patrol_waypoints', {})
        frame_id = str(cfg.get('frame_id', 'map'))
        poses: List[PoseStamped] = []
        for item in cfg.get('waypoints', []):
            pose = PoseStamped()
            pose.header.frame_id = frame_id
            pose.pose.position.x = float(item['x'])
            pose.pose.position.y = float(item['y'])
            yaw_rad = math.radians(float(item.get('yaw_deg', 0.0)))
            pose.pose.orientation.z = math.sin(yaw_rad * 0.5)
            pose.pose.orientation.w = math.cos(yaw_rad * 0.5)
            poses.append(pose)
        return poses

    def remaining_waypoints(self) -> List[PoseStamped]:
        """아직 통과하지 않은 남은 Waypoint 목록을 반환한다."""
        return list(self._waypoints[self._next_wp_idx:])

    def _update_passed_waypoints(self, x_m: float, y_m: float) -> None:
        """현재 로봇 위치 기준으로 통과 완료한 Waypoint 인덱스를 전진시킨다."""
        while self._next_wp_idx < len(self._waypoints) - 1:
            wp = self._waypoints[self._next_wp_idx].pose.position
            if math.hypot(x_m - float(wp.x), y_m - float(wp.y)) <= self._wp_pass_radius_m:
                self._next_wp_idx += 1
            else:
                break

    def _send_nav2_goal(self) -> None:
        """남은 Waypoint 목록으로 Nav2 NavigateThroughPoses 액션을 비동기 요청한다."""
        if self._nav2_client is None or not self._waypoints:
            return
        if not self._nav2_client.server_is_ready():
            return
        remaining = self.remaining_waypoints()
        if not remaining:
            self._state = STATE_ROW_COMPLETED
            return
        goal = NavigateThroughPoses.Goal()
        now = self.get_clock().now().to_msg()
        for wp in remaining:
            wp.header.stamp = now
        goal.poses = remaining
        self._sent_start_idx = self._next_wp_idx
        self._sent_wp_count = len(remaining)
        self._nav2_goal_sent = True
        future = self._nav2_client.send_goal_async(
            goal, feedback_callback=self._on_nav2_feedback
        )
        future.add_done_callback(self._on_nav2_goal_response)

    def _on_nav2_feedback(self, feedback_msg: object) -> None:
        """Nav2 피드백의 남은 포즈 수로 통과한 Waypoint 인덱스를 보정한다."""
        rem = getattr(feedback_msg.feedback, 'number_of_poses_remaining', None)
        if rem is None or self._sent_wp_count <= 0:
            return
        passed = max(0, self._sent_wp_count - int(rem))
        target_idx = min(len(self._waypoints) - 1, self._sent_start_idx + passed)
        if target_idx > self._next_wp_idx:
            self._next_wp_idx = target_idx

    def _on_nav2_goal_response(self, future: object) -> None:
        """Nav2 Goal 수락 여부를 처리한다."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self._nav2_goal_sent = False
            self.get_logger().warn('Nav2 NavigateThroughPoses Goal 거부됨')
            return
        self._nav2_goal_handle = goal_handle
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(self._on_nav2_result)

    def _on_nav2_result(self, future: object) -> None:
        """Nav2 주행 완료/차단 결과를 상태 머신에 반영한다."""
        status = future.result().status
        self._nav2_goal_handle = None
        if status == GoalStatus.STATUS_SUCCEEDED and self._state == STATE_MOVING:
            self._state = STATE_ROW_COMPLETED
            self.get_logger().info('Nav2 통로 주행 완료 -> NAV_ROW_COMPLETED')
        elif status == GoalStatus.STATUS_ABORTED and self._state == STATE_MOVING:
            self._exception_handler.mark_nav_blocked()

    def _cancel_nav2_goal(self) -> None:
        """실행 중인 Nav2 Goal을 취소한다."""
        if self._nav2_goal_handle is not None:
            self._nav2_goal_handle.cancel_goal_async()
            self._nav2_goal_handle = None
        self._nav2_goal_sent = False

    def _now_sec(self) -> float:
        """현재 ROS 시각을 초(s) 단위로 반환한다."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        """Odometry 수신 및 센서 헬스 타임스탬프를 갱신한다."""
        self._latest_odom = msg
        self._exception_handler.mark_received('odom', self._now_sec())

    def _on_zone_active(self, msg: Bool) -> None:
        """구역 활성 상태에 따라 기본 속도 상한을 갱신한다."""
        self._zone_active = bool(msg.data)
        if not self._zone_active:
            self._speed_limit_mps = self._normal_speed_mps

    def _on_speed_limit(self, msg: Float32) -> None:
        """구역 브리지에서 전달된 저속/일반 속도 상한을 반영한다."""
        self._speed_limit_mps = max(0.0, float(msg.data))
        if self._use_nav2_action:
            limit_msg = SpeedLimit()
            limit_msg.percentage = False
            limit_msg.speed_limit = float(self._speed_limit_mps)
            self._speed_limit_pub.publish(limit_msg)

    def _realign_waypoint_index(self, x_m: float, y_m: float) -> None:
        """수동 조작 후 현재 위치에서 가장 가까운 경로 Waypoint부터 재개하도록 보정한다."""
        if not self._waypoints:
            return
        nearest_i = min(
            range(len(self._waypoints)),
            key=lambda i: math.hypot(
                x_m - float(self._waypoints[i].pose.position.x),
                y_m - float(self._waypoints[i].pose.position.y),
            ),
        )
        wp = self._waypoints[nearest_i].pose.position
        if (
            math.hypot(x_m - float(wp.x), y_m - float(wp.y)) <= self._wp_pass_radius_m
            and nearest_i < len(self._waypoints) - 1
        ):
            self._next_wp_idx = nearest_i + 1
        else:
            self._next_wp_idx = nearest_i

    def _on_manual_override(self, msg: Bool) -> None:
        """웹 HMI 수동 조작(JOG/E-STOP) 시 Nav2 Goal을 취소하고 수동 모드로 전환한다."""
        if not msg.data:
            return
        if self._state != STATE_MANUAL:
            self._cancel_nav2_goal()
            self._state = STATE_MANUAL
            self.get_logger().info('수동 조작 전환 -> Nav2 자율주행 일시 중지')
        """현재 매니퓰레이터 스캔 방향(left/right/home)을 갱신한다."""
        self._latest_scan_side = str(msg.data).strip().lower()

    def _on_detections(self, msg: Detection2DArray) -> None:
        """1차 탐지 BBox X축 중심 좌표를 갱신한다."""
        if msg.detections:
            self._latest_bbox_x_px = float(msg.detections[0].bbox.center.position.x)
        else:
            self._latest_bbox_x_px = None

    def _on_strawberry_detected(self, msg: Bool) -> None:
        """완숙 딸기 확정 시 감속 정지 상태로 전환한다."""
        if msg.data and self._state == STATE_MOVING:
            self._state = STATE_STOPPING
            self._stopping_start_sec = self._now_sec()
            self._world_pose_sent = False
            self._cancel_nav2_goal()
            self.get_logger().info('완숙 딸기 확정 수신 -> 정지 시퀀스 진입')

    def _on_scan_side(self, msg: String) -> None:
        """현재 매니퓰레이터 스캔 방향(left/right/home)을 갱신한다."""
        self._latest_scan_side = str(msg.data).strip().lower()

    def _on_resume_patrol(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        """6~12단계 수확/적재 완료 또는 수동 조작 후 주행 재개 요청을 처리한다."""
        if self._latest_scan_side == 'right':
            response.success = False
            response.message = '팔이 우측(right) 상태입니다. 좌측/Home 복귀 후 재개하세요'
            self.get_logger().warn('/nav/resume_patrol 보류: 팔이 아직 right 스캔 상태')
            return response
        if self._state in (
            STATE_STOPPED_BY_TARGET,
            STATE_STOPPING,
            STATE_ERROR_STOP,
            STATE_MANUAL,
            STATE_MOVING,
        ):
            was_manual = self._state == STATE_MANUAL
            self._cancel_nav2_goal()
            self._exception_handler.clear_nav_blocked()
            if was_manual and self._use_nav2_action and self._latest_odom is not None:
                pos = self._latest_odom.pose.pose.position
                self._realign_waypoint_index(float(pos.x), float(pos.y))
            self._state = STATE_MOVING
            self._world_pose_sent = False
            self._nav2_goal_sent = False
            self._resume_event_pub.publish(Bool(data=True))
            response.success = True
            response.message = '주행 재개'
            self.get_logger().info(
                f'/nav/resume_patrol 수신 -> 주행 재개 (남은 WP {len(self.remaining_waypoints())}개)'
            )
        else:
            response.success = False
            response.message = f'현재 상태에서 재개 불가: {self._state}'
        return response

    def _publish_zero_vel(self) -> None:
        """정지 명령(/cmd_vel = 0)을 발행한다."""
        self._cmd_vel_pub.publish(Twist())

    def _publish_world_pose(self, odom: Odometry) -> None:
        """정지 완료된 로봇의 map 기준 PoseStamped를 Transient Local로 1회 발행한다."""
        pose_msg = PoseStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = 'map'
        try:
            tf_msg = self._tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            pose_msg.pose.position.x = float(tf_msg.transform.translation.x)
            pose_msg.pose.position.y = float(tf_msg.transform.translation.y)
            pose_msg.pose.position.z = float(tf_msg.transform.translation.z)
            pose_msg.pose.orientation = tf_msg.transform.rotation
        except TransformException:
            pose_msg.pose = odom.pose.pose
        self._world_pose_pub.publish(pose_msg)
        self._world_pose_sent = True
        self.get_logger().info(
            f'/robot/world_pose 발행 완료 '
            f'(x={pose_msg.pose.position.x:.3f}, y={pose_msg.pose.position.y:.3f})'
        )

    def _on_control_loop(self) -> None:
        """주기적으로 예외 감시, 속도 제어, 정지 안정화 및 world_pose 인계를 수행한다."""
        now_sec = self._now_sec()
        health = self._exception_handler.check_health(now_sec)
        if health.error_code != ERR_NONE and health.should_stop:
            if self._state != STATE_ERROR_STOP:
                self._state = STATE_ERROR_STOP
                self.get_logger().error(f'[{health.error_code}] {health.detail} -> 안전 정지')
            self._publish_zero_vel()
            return

        if self._state == STATE_ERROR_STOP and self._auto_recover:
            self._state = STATE_MOVING
            self.get_logger().info('센서(/odom) 수신 재개 -> 주행 상태 복귀')

        if self._latest_odom is None:
            return

        x_m = float(self._latest_odom.pose.pose.position.x)
        y_m = float(self._latest_odom.pose.pose.position.y)
        vx_mps = abs(float(self._latest_odom.twist.twist.linear.x))
        if self._use_nav2_action and self._waypoints:
            self._update_passed_waypoints(x_m, y_m)

        if self._state == STATE_MOVING:
            if self._use_nav2_action:
                if not self._nav2_goal_sent:
                    self._send_nav2_goal()
                return

            if x_m >= self._goal_x_m:
                self._state = STATE_ROW_COMPLETED
                self._publish_zero_vel()
                self.get_logger().info(f'통로 1m 종점 도달(x={x_m:.3f}m) -> NAV_ROW_COMPLETED')
                return

            cmd = Twist()
            target_speed = (
                min(self._speed_limit_mps, self._zone_speed_mps)
                if self._zone_active
                else self._speed_limit_mps
            )
            cmd.linear.x = float(target_speed)
            self._cmd_vel_pub.publish(cmd)
        elif self._state == STATE_STOPPING:
            align_elapsed = (
                (now_sec - self._stopping_start_sec)
                if self._stopping_start_sec is not None
                else 0.0
            )
            if (
                self._align_enabled
                and self._latest_bbox_x_px is not None
                and align_elapsed < self._max_align_sec
            ):
                err_px = self._latest_bbox_x_px - (self._image_width_px * 0.5)
                if abs(err_px) > self._bbox_x_tol_px:
                    cmd = Twist()
                    cmd.linear.x = (
                        DEFAULT_ALIGN_SPEED_MPS if err_px > 0.0 else -DEFAULT_ALIGN_SPEED_MPS
                    )
                    self._cmd_vel_pub.publish(cmd)
                    return

            self._publish_zero_vel()
            if vx_mps < self._stop_vel_mps:
                self._state = STATE_STOPPED_BY_TARGET
                if not self._world_pose_sent:
                    self._publish_world_pose(self._latest_odom)
        elif self._state in (STATE_STOPPED_BY_TARGET, STATE_ROW_COMPLETED, STATE_ERROR_STOP):
            self._publish_zero_vel()


def main(args: Optional[list] = None) -> None:
    """ROS 2 노드를 실행한다."""
    rclpy.init(args=args)
    node = Nav2PatrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
