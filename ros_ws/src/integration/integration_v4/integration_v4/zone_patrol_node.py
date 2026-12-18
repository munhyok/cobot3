"""구역 중앙 정지 순회 노드 (2·5단계 대체: 주행 중 탐지 없이 구역마다 정지).

순서: (/zone/arm_ready 대기) -> 다음 구역 정지 위치로 NavigateToPose -> 미세 정렬(cmd_vel) ->
정지 안정화(|v| < 0.005 m/s) -> /zone/active_id, /robot/world_pose 발행 ->
/nav/resume_patrol 수신 시 다음 구역.

v2 변경
  - 작동 전 팔 준비: 코디네이터가 팔을 카메라-위 자세로 옮기고 /zone/arm_ready 를 낼 때까지 출발하지 않음
  - 미세 정렬: Nav2 허용오차 안에 멈춘 뒤 map->base_link TF로 위치·방향 오차를 보고 cmd_vel로 직접 맞춤
    (차동 구동: 목표점을 향해 돌고 -> 직진/후진 -> 구역 방향으로 회전)
  - Isaac Play / Pause / Stop 따라가기 (/sim/state, L5 메인 루프 패턴):
    Pause = 주행 Goal 취소 후 그 자리에서 대기, Play 하면 같은 구역으로 다시 출발 (시간 제한도 멈춤)
    Stop = 주행 취소 + 첫 구역으로 되돌림 + arm_ready 해제, 다음 Play 때 처음부터 다시
"""

import math
from typing import Optional

from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from integration_v4.sim_state import (
    EV_NONE,
    EV_PAUSE,
    EV_STOP,
    SIM_PLAYING,
    SimGate,
    node_clock,
)
from integration_v4.zone_config import load_zone_plan

LATCHED_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

S_WAIT_NAV2, S_NAVIGATING, S_ALIGNING, S_SETTLING, S_HARVESTING, S_DONE = (
    'WAIT_NAV2', 'NAVIGATING', 'ALIGNING', 'SETTLING', 'HARVESTING', 'DONE',
)
ALIGN_HEADING_TOL_RAD = math.radians(5.0)   # 이 이상 틀어져 있으면 제자리 회전 후 직진


def yaw_to_quat_zw(yaw_rad: float) -> tuple:
    """yaw(rad) -> quaternion (z, w)."""
    return math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0)


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """quaternion -> yaw(rad)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_pi(a: float) -> float:
    """각도를 (-pi, pi] 로."""
    return math.atan2(math.sin(a), math.cos(a))


def align_command(pose, goal, xy_tol: float, yaw_tol: float, max_lin: float, max_ang: float,
                  kp_lin: float, kp_ang: float, position_done: bool):
    """통로 안전 미세 정렬 한 스텝 (베드 방향 90° 제자리 회전 금지).

    pose, goal = (x, y, yaw). 반환 (v, w, position_done, finished).
    통로 진행축(gyaw)을 유지한 채 종방향 위치 오차(ex_aisle)와 헤딩 오차(gyaw - yaw)만
    부드럽게 보정한다. 횡방향 수 cm 오차는 D455+M0609 IK가 흡수하므로 차체를 90° 꺾지 않는다.
    """
    x, y, yaw = pose
    gx, gy, gyaw = goal
    dx, dy = gx - x, gy - y
    ex_aisle = math.cos(gyaw) * dx + math.sin(gyaw) * dy
    e_yaw = wrap_pi(gyaw - yaw)

    if position_done and abs(ex_aisle) > 2.0 * xy_tol:
        position_done = False
    if not position_done and abs(ex_aisle) <= xy_tol:
        position_done = True

    w = max(-max_ang, min(max_ang, kp_ang * e_yaw))
    if not position_done:
        if abs(e_yaw) > ALIGN_HEADING_TOL_RAD:
            return 0.0, w, False, False
        v = max(-max_lin, min(max_lin, kp_lin * ex_aisle))
        return v, w, False, False

    if abs(e_yaw) <= yaw_tol:
        return 0.0, 0.0, True, True
    return 0.0, w, True, False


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
        self.declare_parameter('wait_arm_ready', True)   # /zone/arm_ready(true) 전에는 출발하지 않음
        self.declare_parameter('align_enabled', True)
        self.declare_parameter('align_xy_tol_m', 0.03)
        self.declare_parameter('align_yaw_tol_deg', 1.5)
        self.declare_parameter('align_max_lin_mps', 0.08)
        self.declare_parameter('align_max_ang_radps', 0.25)
        self.declare_parameter('align_kp_lin', 1.0)
        self.declare_parameter('align_kp_ang', 1.5)
        self.declare_parameter('align_timeout_s', 30.0)
        self.declare_parameter('follow_sim_state', True)    # /sim/state 로 Pause·Stop 따라가기
        self.declare_parameter('sim_state_topic', '/sim/state')

        zones_file = str(self.get_parameter('zones_file').value)
        if not zones_file:
            raise RuntimeError('zones_file 파라미터가 필요합니다')
        self._plan = load_zone_plan(zones_file)
        self._stop_vel = float(self.get_parameter('stop_vel_mps').value)
        self._settle_timeout = float(self.get_parameter('settle_timeout_s').value)
        self._nav_retry = int(self.get_parameter('nav_retry').value)
        self._start_index = int(self.get_parameter('start_zone_index').value)
        self._index = self._start_index
        self._retry_delay = float(self.get_parameter('nav_retry_delay_s').value)
        self._next_send = 0.0
        self._reject_logged = False
        gp = self.get_parameter
        self._wait_arm = bool(gp('wait_arm_ready').value)
        self._arm_ready = not self._wait_arm
        self._arm_wait_logged = False
        self._align_enabled = bool(gp('align_enabled').value)
        self._align_xy_tol = float(gp('align_xy_tol_m').value)
        self._align_yaw_tol = math.radians(float(gp('align_yaw_tol_deg').value))
        self._align_max_lin = float(gp('align_max_lin_mps').value)
        self._align_max_ang = float(gp('align_max_ang_radps').value)
        self._align_kp_lin = float(gp('align_kp_lin').value)
        self._align_kp_ang = float(gp('align_kp_ang').value)
        self._align_timeout = float(gp('align_timeout_s').value)
        self._align_start: Optional[float] = None
        self._align_pos_done = False
        self._gate = SimGate(node_clock(self))  # Play 중에만 흐르는 노드 시계 (Pause 동안 시간 제한 멈춤)
        self._goal_token = 0            # 보낸 Goal 번호: 취소된 Goal 의 늦은 응답은 무시
        self._goal_handle = None

        self._state = S_WAIT_NAV2
        self._attempt = 0
        self._settle_start: Optional[float] = None
        self._odom: Optional[Odometry] = None

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._pose_pub = self.create_publisher(PoseStamped, 'robot/world_pose', LATCHED_QOS)
        self._zone_pub = self.create_publisher(String, 'zone/active_id', LATCHED_QOS)
        self._loader_goal_pub = self.create_publisher(PoseStamped, '/loader/formation_goal', LATCHED_QOS)
        self._front_goal_pub = self.create_publisher(PoseStamped, '/loader/front/formation_goal', LATCHED_QOS)
        loading_cfg = self._plan.raw.get('loading', {}) or {}
        self._loader_center_dist = float(loading_cfg.get('loader_center_dist_m', 0.98))
        self._loader_lead_sec = 2.0
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(Bool, 'zone/arm_ready', self._on_arm_ready, LATCHED_QOS)
        self._cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_service(Trigger, 'nav/resume_patrol', self._on_resume)
        if bool(gp('follow_sim_state').value):
            self.create_subscription(
                String, str(gp('sim_state_topic').value), self._on_sim_state, LATCHED_QOS)
        self.create_timer(0.05, self._on_tick)
        self.get_logger().info(
            f'구역 순회 시작: {len(self._plan.zones)}개 구역, '
            f'순서 {[z.zone_id for z in self._plan.zones]}'
        )

    def _now(self) -> float:
        """Play 중에만 흐르는 시간 (s). 재전송 간격·정렬·안정화 시간 제한에 쓴다."""
        return self._gate.active_time()

    def _on_odom(self, msg: Odometry) -> None:
        self._odom = msg

    def _on_arm_ready(self, msg: Bool) -> None:
        if not self._wait_arm:
            return
        if msg.data and not self._arm_ready:
            self.get_logger().info('팔 준비 완료(/zone/arm_ready) -> 순회 시작')
        self._arm_ready = bool(msg.data)

    # ------------------------------------------------------------------ Play / Pause / Stop
    def _on_sim_state(self, msg: String) -> None:
        ev = self._gate.set_state(msg.data)
        if ev == EV_NONE:
            return
        self.get_logger().info(f'Isaac {msg.data} ({ev}), 순회 상태 {self._state}')
        if ev == EV_PAUSE:
            # 그 자리에서 대기: 주행 중이면 Goal 을 취소해 두고 Play 때 같은 구역으로 다시 보냄
            if self._state == S_NAVIGATING:
                self._cancel_nav()
                self._state = S_WAIT_NAV2
            self._cmd_pub.publish(Twist())
        elif ev == EV_STOP:
            # L5: Stop 을 감지해 둔다 -> 다음 Play 때 처음부터 (첫 구역, 팔 시작 자세부터)
            self._cancel_nav()
            self._cmd_pub.publish(Twist())
            self._index = self._start_index
            self._attempt = 0
            self._next_send = 0.0
            self._state = S_WAIT_NAV2
            if self._wait_arm:
                self._arm_ready = False
                self._arm_wait_logged = False

    def _cancel_nav(self) -> None:
        self._goal_token += 1           # 이전 Goal 의 응답·결과는 이제 무시
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None

    def _publish_loader_goal(self, zone) -> None:
        """적재 로봇이 수확 로봇보다 먼저 다음 구역 정면(+0.98 m)으로 선행 출발하도록 목표 발행."""
        msg = PoseStamped()
        msg.header.frame_id = self._plan.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = zone.stop_x + self._loader_center_dist * math.cos(zone.yaw_rad)
        msg.pose.position.y = zone.stop_y + self._loader_center_dist * math.sin(zone.yaw_rad)
        qz, qw = yaw_to_quat_zw(zone.yaw_rad)
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        self._loader_goal_pub.publish(msg)
        self._front_goal_pub.publish(msg)
        self.get_logger().info(
            f'[선행 출발] 전방(front) 적재 로봇 목표 발행 ({zone.zone_id}): '
            f'x={msg.pose.position.x:.2f}, y={msg.pose.position.y:.2f}, yaw={math.degrees(zone.yaw_rad):.0f}°'
        )

    def _on_tick(self) -> None:
        if self._gate.state != SIM_PLAYING:
            return                      # Pause / Stop 중에는 명령을 보내지 않음
        if self._state == S_WAIT_NAV2:
            if not self._arm_ready:
                if not self._arm_wait_logged:
                    self.get_logger().info('팔 시작 자세(카메라 위) 대기: /zone/arm_ready')
                    if self._index < len(self._plan.zones):
                        self._publish_loader_goal(self._plan.zones[self._index])
                    self._arm_wait_logged = True
                return
            if self._nav.server_is_ready() and self._now() >= self._next_send:
                self._go_current_zone()
        elif self._state == S_ALIGNING:
            self._align_step()
        elif self._state == S_SETTLING:
            self._check_settled()

    # ------------------------------------------------------------------ 미세 정렬
    def _robot_pose(self) -> Optional[tuple]:
        try:
            tf = self._tf_buffer.lookup_transform(
                self._plan.frame_id, 'base_link', rclpy.time.Time())
        except TransformException:
            return None
        t, r = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, quat_to_yaw(r.x, r.y, r.z, r.w)

    def _start_align(self) -> None:
        if not self._align_enabled:
            self._start_settling()
            return
        self._state = S_ALIGNING
        self._align_start = self._now()
        self._align_pos_done = False
        pose = self._robot_pose()
        if pose is not None:
            zone = self._plan.zones[self._index]
            err = math.hypot(zone.stop_x - pose[0], zone.stop_y - pose[1])
            yerr = math.degrees(wrap_pi(zone.yaw_rad - pose[2]))
            self.get_logger().info(
                f'{zone.zone_id} Nav2 도착 -> 미세 정렬 시작 (위치 오차 {err * 1000:.0f} mm, '
                f'방향 오차 {yerr:.1f}°)')

    def _align_step(self) -> None:
        zone = self._plan.zones[self._index]
        pose = self._robot_pose()
        if self._now() - (self._align_start or self._now()) > self._align_timeout:
            self._cmd_pub.publish(Twist())
            self.get_logger().warn('미세 정렬 시간 초과 -> 그대로 진행')
            self._start_settling()
            return
        if pose is None:
            self._cmd_pub.publish(Twist())
            return
        v, w, self._align_pos_done, finished = align_command(
            pose, (zone.stop_x, zone.stop_y, zone.yaw_rad), self._align_xy_tol,
            self._align_yaw_tol, self._align_max_lin, self._align_max_ang,
            self._align_kp_lin, self._align_kp_ang, self._align_pos_done)
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self._cmd_pub.publish(cmd)
        if finished:
            err = math.hypot(zone.stop_x - pose[0], zone.stop_y - pose[1])
            yerr = math.degrees(wrap_pi(zone.yaw_rad - pose[2]))
            self.get_logger().info(
                f'{zone.zone_id} 미세 정렬 완료 (위치 오차 {err * 1000:.0f} mm, 방향 오차 {yerr:.1f}°)')
            self._start_settling()

    def _start_settling(self) -> None:
        self._state = S_SETTLING
        self._settle_start = self._now()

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
        self._goal_token += 1
        token = self._goal_token
        self._nav.send_goal_async(goal).add_done_callback(
            lambda f: self._on_goal_response(f, token))

    def _on_goal_response(self, future, token: int) -> None:
        handle = future.result()
        if token != self._goal_token:   # Pause·Stop 으로 취소된 Goal
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            return
        if handle is None or not handle.accepted:
            # Nav2 lifecycle 활성 전에는 Goal을 거절한다: 구역 실패로 세지 않고 잠시 뒤 재전송
            if not self._reject_logged:
                self.get_logger().warn('NavigateToPose Goal 거부됨 (Nav2 비활성?) -> 대기 후 재전송')
                self._reject_logged = True
            self._next_send = self._now() + self._retry_delay
            self._state = S_WAIT_NAV2
            return
        self._reject_logged = False
        self._goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self._on_nav_result(f, token))

    def _on_nav_result(self, future, token: int) -> None:
        if token != self._goal_token:
            return
        self._goal_handle = None
        status = future.result().status
        if status == 4:  # GoalStatus.STATUS_SUCCEEDED
            self._start_align()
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
        o = pose.pose.orientation
        yerr = math.degrees(wrap_pi(zone.yaw_rad - quat_to_yaw(o.x, o.y, o.z, o.w)))
        self.get_logger().info(
            f'{zone.zone_id} 정지 -> /robot/world_pose 발행 '
            f'(x={pose.pose.position.x:.3f}, y={pose.pose.position.y:.3f}, '
            f'중앙 오차 {err * 1000:.0f} mm, 방향 오차 {yerr:.1f}°)'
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
        if self._index >= len(self._plan.zones):
            self._state = S_DONE
            self.get_logger().info('모든 구역 순회 완료')
            return
        # 적재 로봇이 항상 먼저 출발하도록 목표를 선행 발행하고 2초 뒤 수확 로봇 출발
        self._publish_loader_goal(self._plan.zones[self._index])
        self._next_send = self._now() + self._loader_lead_sec
        self._state = S_WAIT_NAV2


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
