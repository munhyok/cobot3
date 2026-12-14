"""구역 중앙 정지 순회 노드 (2·5단계 대체: 주행 중 탐지 없이 구역마다 정지).

순서: 다음 구역 정지 위치로 NavigateToPose -> 정지 안정화(|v| < 0.005 m/s) ->
/zone/active_id, /robot/world_pose 발행 -> /nav/resume_patrol 수신 시 다음 구역.
"""

import math
from typing import Optional

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from strawberry_zone_harvest.zone_config import load_zone_plan

LATCHED_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

S_WAIT_NAV2, S_NAVIGATING, S_SETTLING, S_HARVESTING, S_DONE = (
    'WAIT_NAV2', 'NAVIGATING', 'SETTLING', 'HARVESTING', 'DONE',
)


def yaw_to_quat_zw(yaw_rad: float) -> tuple:
    """yaw(rad) -> quaternion (z, w)."""
    return math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0)


class ZonePatrolNode(Node):
    """zones_v2.yaml 구역 정지 위치를 순서대로 방문하고 수확 완료 신호로 다음 구역에 간다."""

    def __init__(self, **kwargs) -> None:
        super().__init__('zone_patrol_node', **kwargs)
        self.declare_parameter('zones_file', '')
        self.declare_parameter('stop_vel_mps', 0.005)
        self.declare_parameter('settle_timeout_s', 5.0)
        self.declare_parameter('nav_retry', 1)
        self.declare_parameter('nav_retry_delay_s', 1.0)  # Goal 거절(Nav2 비활성) 시 재전송 간격
        self.declare_parameter('start_zone_index', 0)

        zones_file = str(self.get_parameter('zones_file').value)
        if not zones_file:
            raise RuntimeError('zones_file 파라미터가 필요합니다')
        self._plan = load_zone_plan(zones_file)
        self._stop_vel = float(self.get_parameter('stop_vel_mps').value)
        self._settle_timeout = float(self.get_parameter('settle_timeout_s').value)
        self._nav_retry = int(self.get_parameter('nav_retry').value)
        self._index = int(self.get_parameter('start_zone_index').value)
        self._retry_delay = float(self.get_parameter('nav_retry_delay_s').value)
        self._next_send = 0.0
        self._reject_logged = False

        self._state = S_WAIT_NAV2
        self._attempt = 0
        self._settle_start: Optional[float] = None
        self._odom: Optional[Odometry] = None

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._pose_pub = self.create_publisher(PoseStamped, 'robot/world_pose', LATCHED_QOS)
        self._zone_pub = self.create_publisher(String, 'zone/active_id', LATCHED_QOS)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_service(Trigger, 'nav/resume_patrol', self._on_resume)
        self.create_timer(0.1, self._on_tick)
        self.get_logger().info(
            f'구역 순회 시작: {len(self._plan.zones)}개 구역, '
            f'순서 {[z.zone_id for z in self._plan.zones]}'
        )

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        self._odom = msg

    def _on_tick(self) -> None:
        if self._state == S_WAIT_NAV2:
            if self._nav.server_is_ready() and self._now() >= self._next_send:
                self._go_current_zone()
        elif self._state == S_SETTLING:
            self._check_settled()

    def _go_current_zone(self) -> None:
        if self._index >= len(self._plan.zones):
            self._state = S_DONE
            self.get_logger().info('모든 구역 순회 완료')
            return
        zone = self._plan.zones[self._index]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self._plan.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = zone.stop_x
        goal.pose.pose.position.y = zone.stop_y
        qz, qw = yaw_to_quat_zw(zone.yaw_rad)
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw
        self._state = S_NAVIGATING
        self.get_logger().info(
            f'[{self._index + 1}/{len(self._plan.zones)}] {zone.zone_id} 정지 위치로 이동 '
            f'(x={zone.stop_x:.2f}, y={zone.stop_y:.2f}, yaw={math.degrees(zone.yaw_rad):.0f}°)'
        )
        self._nav.send_goal_async(goal).add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future) -> None:
        handle = future.result()
        if handle is None or not handle.accepted:
            # Nav2 lifecycle 활성 전에는 Goal을 거절한다: 구역 실패로 세지 않고 잠시 뒤 재전송
            if not self._reject_logged:
                self.get_logger().warn('NavigateToPose Goal 거부됨 (Nav2 비활성?) -> 대기 후 재전송')
                self._reject_logged = True
            self._next_send = self._now() + self._retry_delay
            self._state = S_WAIT_NAV2
            return
        self._reject_logged = False
        handle.get_result_async().add_done_callback(self._on_nav_result)

    def _on_nav_result(self, future) -> None:
        status = future.result().status
        if status == 4:  # GoalStatus.STATUS_SUCCEEDED
            self._state = S_SETTLING
            self._settle_start = self._now()
            return
        self.get_logger().warn(f'NavigateToPose 실패 (status={status})')
        self._on_nav_failed()

    def _on_nav_failed(self) -> None:
        zone = self._plan.zones[self._index]
        if self._attempt < self._nav_retry:
            self._attempt += 1
            self.get_logger().warn(f'{zone.zone_id} 재시도 {self._attempt}/{self._nav_retry}')
            self._go_current_zone()
            return
        self.get_logger().error(f'{zone.zone_id} 도착 실패 -> 건너뜀')
        self._advance()

    def _check_settled(self) -> None:
        speed = None
        if self._odom is not None:
            t = self._odom.twist.twist
            speed = math.hypot(t.linear.x, t.linear.y)
        timed_out = (self._now() - (self._settle_start or self._now())) > self._settle_timeout
        if speed is not None and speed < self._stop_vel:
            self._publish_stop()
        elif timed_out:
            self.get_logger().warn(f'정지 안정화 시간 초과 (|v|={speed}) -> 그대로 진행')
            self._publish_stop()

    def _publish_stop(self) -> None:
        zone = self._plan.zones[self._index]
        self._zone_pub.publish(String(data=zone.zone_id))
        pose = PoseStamped()
        pose.header.frame_id = self._plan.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        try:
            tf = self._tf_buffer.lookup_transform(self._plan.frame_id, 'base_link', rclpy.time.Time())
            pose.pose.position.x = tf.transform.translation.x
            pose.pose.position.y = tf.transform.translation.y
            pose.pose.position.z = tf.transform.translation.z
            pose.pose.orientation = tf.transform.rotation
        except TransformException as exc:
            self.get_logger().warn(f'map->base_link TF 없음, 목표 위치로 대체: {exc}')
            pose.pose.position.x = zone.stop_x
            pose.pose.position.y = zone.stop_y
            qz, qw = yaw_to_quat_zw(zone.yaw_rad)
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
        self._pose_pub.publish(pose)
        self._state = S_HARVESTING
        err = math.hypot(pose.pose.position.x - zone.stop_x, pose.pose.position.y - zone.stop_y)
        self.get_logger().info(
            f'{zone.zone_id} 정지 -> /robot/world_pose 발행 '
            f'(x={pose.pose.position.x:.3f}, y={pose.pose.position.y:.3f}, 중앙 오차 {err * 1000:.0f} mm)'
        )

    def _on_resume(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        if self._state != S_HARVESTING:
            res.success = False
            res.message = f'현재 상태에서 재개 불가: {self._state}'
            return res
        zone = self._plan.zones[self._index]
        self.get_logger().info(f'{zone.zone_id} 수확 완료 -> 다음 구역')
        self._advance()
        res.success = True
        res.message = '다음 구역으로 이동'
        return res

    def _advance(self) -> None:
        self._index += 1
        self._attempt = 0
        self._go_current_zone()


def main(args=None) -> None:
    """구역 순회 노드를 실행한다."""
    rclpy.init(args=args)
    node = ZonePatrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
