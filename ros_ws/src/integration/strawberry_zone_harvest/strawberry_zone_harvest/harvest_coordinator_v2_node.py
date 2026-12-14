"""구역 정지 수확 코디네이터 v2 (6~10단계, 정지 후 팔만 돌려 양쪽 베드 수확).

/robot/world_pose 수신 -> 구역의 쪽(left/right)마다 관측 자세 순회
  (정면 -> J1 조금 회전) -> 자세마다 GetGraspPoint -> 새 딸기만 HarvestStem
-> Home 자세 복귀 -> /nav/resume_patrol (다음 구역).
"""

import math
import threading
from typing import List, Optional, Sequence, Tuple

from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from strawberry_harvest.m0609_kinematics import ARM_JOINTS, M0609Kinematics
from strawberry_harvest_msgs.action import HarvestStem
from strawberry_msgs.srv import GetGraspPoint

from strawberry_zone_harvest.approach_planner import plan_camera_up_approach
from strawberry_zone_harvest.zone_config import (
    is_duplicate_point,
    load_zone_plan,
    scan_poses_rad,
)
from strawberry_zone_harvest.zone_patrol_node import LATCHED_QOS

DEFAULT_SIDES = ('left', 'right')


class HarvestCoordinatorV2(Node):
    """정지 위치에서 관측 자세를 바꿔 가며 닿는 딸기를 모두 수확한 뒤 다음 구역으로 보낸다."""

    def __init__(self, **kwargs) -> None:
        super().__init__('harvest_coordinator_v2', **kwargs)
        self.declare_parameter('zones_file', '')
        self.declare_parameter('min_ripeness', 0.8)
        self.declare_parameter('base_frame', 'm0609_base')
        self.declare_parameter('service_timeout_s', 5.0)
        self.declare_parameter('action_timeout_s', 60.0)
        self.declare_parameter('capture_retry', 1)
        self.declare_parameter('max_pose_age_s', 2.0)
        self.declare_parameter('duplicate_tol_m', 0.03)
        self.declare_parameter('max_reapproach_retries', 3)
        self.declare_parameter('max_shake_retries', 2)
        self.declare_parameter('settle_s', -1.0)  # 음수면 zones 파일 값
        self.declare_parameter('arm_speed_deg_s', -1.0)  # 음수면 zones 파일 값, 0이면 보간 없음

        zones_file = str(self.get_parameter('zones_file').value)
        if not zones_file:
            raise RuntimeError('zones_file 파라미터가 필요합니다')
        self._plan = load_zone_plan(zones_file)
        self._zones = {z.zone_id: z for z in self._plan.zones}
        arm = self._plan.arm
        settle = float(self.get_parameter('settle_s').value)
        self._settle_s = settle if settle >= 0.0 else arm.settle_s
        self._home_rad = [math.radians(v) for v in arm.home_pose_deg]
        self._joint_tol = math.radians(arm.joint_tolerance_deg)
        self._move_timeout = arm.move_timeout_s
        speed = float(self.get_parameter('arm_speed_deg_s').value)
        self._arm_speed = math.radians(speed if speed >= 0.0 else arm.arm_speed_deg_s)
        self._command_dt = 1.0 / arm.command_hz
        self._kin = M0609Kinematics()

        gp = self.get_parameter
        self._min_ripeness = float(gp('min_ripeness').value)
        self._base_frame = str(gp('base_frame').value)
        self._service_timeout = float(gp('service_timeout_s').value)
        self._action_timeout = float(gp('action_timeout_s').value)
        self._capture_retry = int(gp('capture_retry').value)
        self._max_pose_age = float(gp('max_pose_age_s').value)
        self._dup_tol = float(gp('duplicate_tol_m').value)
        self._max_reapproach = int(gp('max_reapproach_retries').value)
        self._max_shake = int(gp('max_shake_retries').value)

        self._cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._busy = False
        self._last_stamp_ns = -1
        self._zone_id: Optional[str] = None
        self._joints: dict = {}
        self._joint_event = threading.Event()

        self._grasp_client = self.create_client(
            GetGraspPoint, '/vision/get_grasp_point', callback_group=self._cb)
        self._harvest_client = ActionClient(
            self, HarvestStem, '/motion/harvest_stem', callback_group=self._cb)
        self._resume_client = self.create_client(
            Trigger, '/nav/resume_patrol', callback_group=self._cb)
        self._arm_pub = self.create_publisher(JointState, '/adapter/arm_joint_target', 10)
        self.create_subscription(
            JointState, '/joint_states', self._on_joint_states, 10, callback_group=self._cb)
        self.create_subscription(
            String, '/zone/active_id', self._on_zone, LATCHED_QOS, callback_group=self._cb)
        self.create_subscription(
            PoseStamped, '/robot/world_pose', self._on_world_pose, LATCHED_QOS,
            callback_group=self._cb)
        self.get_logger().info('구역 정지 수확 코디네이터 v2 시작 (/robot/world_pose 대기)')

    # ------------------------------------------------------------------ 입력
    def _on_zone(self, msg: String) -> None:
        self._zone_id = msg.data

    def _on_joint_states(self, msg: JointState) -> None:
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = float(pos)
        self._joint_event.set()

    def _on_world_pose(self, msg: PoseStamped) -> None:
        stamp_ns = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        age_s = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        with self._lock:
            if self._busy:
                self.get_logger().debug('수확 진행 중: world_pose 무시')
                return
            if stamp_ns <= self._last_stamp_ns:
                self.get_logger().debug('이미 처리한 world_pose: 무시')
                return
            if age_s > self._max_pose_age:
                self.get_logger().warn(f'오래된 world_pose ({age_s:.1f}s 전): 무시')
                self._last_stamp_ns = stamp_ns
                return
            self._last_stamp_ns = stamp_ns
            self._busy = True
        threading.Thread(target=self._run_zone, args=(msg,), daemon=True).start()

    # ------------------------------------------------------------------ 팔
    def _arm_error(self, target: Sequence[float]) -> Optional[float]:
        with self._lock:
            if not all(j in self._joints for j in ARM_JOINTS):
                return None
            current = [self._joints[j] for j in ARM_JOINTS]
        return max(abs(c - t) for c, t in zip(current, target))

    def _current_arm(self) -> Optional[List[float]]:
        with self._lock:
            if not all(j in self._joints for j in ARM_JOINTS):
                return None
            return [self._joints[j] for j in ARM_JOINTS]

    def _publish_arm(self, q: Sequence[float]) -> None:
        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(ARM_JOINTS)
        cmd.position = [float(v) for v in q]
        self._arm_pub.publish(cmd)

    def _move_arm(self, target: Sequence[float], label: str) -> bool:
        # 관절 직선 보간으로 보냄 (한 번에 던지면 관절마다 도착 시점이 달라 경로가 휘어짐)
        start = self._current_arm()
        if start is not None and self._arm_speed > 0.0:
            span = max(abs(t - c) for t, c in zip(target, start))
            n = max(1, math.ceil(span / (self._arm_speed * self._command_dt)))
            for k in range(1, n):
                f = k / n
                self._publish_arm([c + (t - c) * f for c, t in zip(start, target)])
                threading.Event().wait(self._command_dt)
        self._publish_arm(target)
        deadline = self.get_clock().now().nanoseconds * 1e-9 + self._move_timeout
        while self.get_clock().now().nanoseconds * 1e-9 < deadline:
            err = self._arm_error(target)
            if err is not None and err <= self._joint_tol:
                threading.Event().wait(self._settle_s)
                return True
            self._joint_event.clear()
            self._joint_event.wait(timeout=0.1)
        err = self._arm_error(target)
        self.get_logger().warn(
            f'{label} 도달 실패 (오차 {"없음" if err is None else f"{math.degrees(err):.1f}°"})')
        return False

    # ------------------------------------------------------------------ 서비스·액션
    def _wait(self, future, timeout_s: float):
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout=timeout_s):
            return None
        return future.result()

    def _get_grasp_points(self) -> Optional[GetGraspPoint.Response]:
        for attempt in range(self._capture_retry + 1):
            if not self._grasp_client.wait_for_service(timeout_sec=self._service_timeout):
                res = None
                self.get_logger().error('/vision/get_grasp_point 서비스 없음')
            else:
                req = GetGraspPoint.Request()
                req.scan_trigger = True
                req.min_ripeness = self._min_ripeness
                res = self._wait(self._grasp_client.call_async(req), self._service_timeout)
            if res is not None and res.message != 'CAPTURE_FAILED':
                return res
            reason = 'NO_RESPONSE' if res is None else res.message
            self.get_logger().warn(f'파지점 요청 실패 ({reason}) 시도 {attempt + 1}')
        return None

    def _harvest(self, berry_id: str, xyz: np.ndarray, frame_id: str) -> bool:
        if not self._harvest_client.wait_for_server(timeout_sec=self._service_timeout):
            self.get_logger().error('/motion/harvest_stem 액션 서버 없음')
            return False
        # 기본 접근 자세(툴 +Y 위)를 접근축 기준 roll 회전 -> J6로 카메라를 그리퍼 위에 유지.
        # 모션 노드와 같은 조건으로 먼저 계획해, 모션 노드가 roll 없는 대체 자세로 넘어가지 않게 함
        arm = self._plan.arm
        planned = plan_camera_up_approach(
            self._kin, xyz, arm.harvest_tool_roll_deg, arm.pre_approach_dist_m,
            arm.retreat_dist_m, arm.grasp_z_offset_m, arm.cartesian_steps)
        if planned is None:
            self.get_logger().warn(
                f'수확 건너뜀 [{berry_id}]: 카메라가 위에 있는 접근 자세로 IK 불가 {np.round(xyz, 3)}')
            return False
        q, _yaw = planned
        goal = HarvestStem.Goal()
        goal.berry_id = berry_id
        goal.target_pose_base.header.stamp = self.get_clock().now().to_msg()
        goal.target_pose_base.header.frame_id = frame_id
        p = goal.target_pose_base.pose
        p.position.x, p.position.y, p.position.z = (float(v) for v in xyz)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in q)
        goal.max_reapproach_retries = self._max_reapproach
        goal.max_shake_retries = self._max_shake
        handle = self._wait(self._harvest_client.send_goal_async(goal), self._service_timeout)
        if handle is None or not handle.accepted:
            self.get_logger().error(f'HarvestStem 거절: {berry_id}')
            return False
        wrapped = self._wait(handle.get_result_async(), self._action_timeout)
        if wrapped is None:
            self.get_logger().error(f'HarvestStem 결과 시간 초과: {berry_id}')
            return False
        r = wrapped.result
        self.get_logger().info(
            f'수확 [{berry_id}] success={r.success} reason={r.fail_reason!r} '
            f'{r.elapsed_sec:.1f}s')
        return bool(r.success)

    def _resume(self) -> None:
        if not self._resume_client.wait_for_service(timeout_sec=self._service_timeout):
            self.get_logger().error('/nav/resume_patrol 서비스 없음')
            return
        res = self._wait(self._resume_client.call_async(Trigger.Request()), self._service_timeout)
        msg = '시간 초과' if res is None else f'success={res.success} ({res.message})'
        self.get_logger().info(f'/nav/resume_patrol 응답: {msg}')

    # ------------------------------------------------------------------ 시퀀스
    def _zone_sides(self) -> Tuple[str, ...]:
        zone = self._zones.get(self._zone_id or '')
        if zone is None:
            self.get_logger().warn(f'구역 정보 없음({self._zone_id}) -> 양쪽 모두 관측')
            return DEFAULT_SIDES
        return zone.sides

    def _run_zone(self, pose: PoseStamped) -> None:
        stats = {'ok': 0, 'fail': 0, 'skip_dup': 0}
        try:
            sides = self._zone_sides()
            self.get_logger().info(
                f'[{self._zone_id}] 정지 수신 (x={pose.pose.position.x:.3f}, '
                f'y={pose.pose.position.y:.3f}) -> 관측 쪽 {list(sides)}')
            attempted: List[Tuple[float, float, float]] = []
            for side in sides:
                for idx, q in enumerate(scan_poses_rad(self._plan.arm, side)):
                    label = f'{side} 관측 자세 {idx + 1} (J1 {math.degrees(q[0]):.1f}°)'
                    if not self._move_arm(q, label):
                        continue
                    res = self._get_grasp_points()
                    if res is None or not res.success or not res.grasp_points:
                        why = 'NO_RESPONSE' if res is None else res.message
                        self.get_logger().info(f'{label}: 대상 없음 ({why})')
                        continue
                    self.get_logger().info(f'{label}: 파지점 {len(res.grasp_points)}개')
                    for i, pt in enumerate(res.grasp_points):
                        xyz = (pt.point.x, pt.point.y, pt.point.z)
                        if is_duplicate_point(xyz, attempted, self._dup_tol):
                            stats['skip_dup'] += 1
                            continue
                        attempted.append(xyz)
                        berry_id = res.berry_ids[i] if i < len(res.berry_ids) else f'berry_{i}'
                        ok = self._harvest(berry_id, np.array(xyz, dtype=float),
                                           pt.header.frame_id or self._base_frame)
                        stats['ok' if ok else 'fail'] += 1
            self._move_arm(self._home_rad, 'Home 자세')
            self.get_logger().info(
                f'[{self._zone_id}] 구역 완료: 성공 {stats["ok"]}, 실패 {stats["fail"]}, '
                f'중복 제외 {stats["skip_dup"]}')
            self._resume()
        finally:
            with self._lock:
                self._busy = False


def main(args=None) -> None:
    """코디네이터 v2를 실행한다."""
    rclpy.init(args=args)
    node = HarvestCoordinatorV2()
    executor = MultiThreadedExecutor()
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
