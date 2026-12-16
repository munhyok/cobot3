"""구역 순회 노드 테스트 (목 Nav2 NavigateToPose + 정지 odom)."""

from pathlib import Path
import threading
import time

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from integration_v3.zone_patrol_node import (
    align_command,
    LATCHED_QOS,
    ZonePatrolNode,
)

ZONES_YAML = str(Path(__file__).resolve().parents[1] / 'config' / 'zones_v2.yaml')


class FakeNav2:
    """처음 reject_first개 Goal은 거절(Nav2 비활성 흉내), 이후 즉시 성공."""

    def __init__(self, node: Node, reject_first: int, delay_s: float = 0.0) -> None:
        self.reject_left = reject_first
        self.delay_s = delay_s          # > 0 이면 이만큼 주행하는 척 (취소 가능)
        self.canceled = 0
        self.goals = []
        self.poses = []
        self.zones = []
        ActionServer(node, NavigateToPose, 'navigate_to_pose',
                     execute_callback=self._execute, goal_callback=self._on_goal,
                     cancel_callback=lambda _g: CancelResponse.ACCEPT)
        node.create_subscription(PoseStamped, 'robot/world_pose', self.poses.append, LATCHED_QOS)
        node.create_subscription(String, 'zone/active_id',
                                 lambda m: self.zones.append(m.data), LATCHED_QOS)
        self._odom_pub = node.create_publisher(Odometry, 'odom', 10)
        node.create_timer(0.05, lambda: self._odom_pub.publish(Odometry()))
        self.resume = node.create_client(Trigger, 'nav/resume_patrol')
        self.ready_pub = node.create_publisher(Bool, 'zone/arm_ready', LATCHED_QOS)
        self.sim_pub = node.create_publisher(String, 'sim/state', LATCHED_QOS)

    def _on_goal(self, goal):
        if self.reject_left > 0:
            self.reject_left -= 1
            return GoalResponse.REJECT
        self.goals.append((goal.pose.pose.position.x, goal.pose.pose.position.y))
        return GoalResponse.ACCEPT

    def _execute(self, goal_handle):
        end = time.time() + self.delay_s
        while time.time() < end:
            if goal_handle.is_cancel_requested:
                self.canceled += 1
                goal_handle.canceled()
                return NavigateToPose.Result()
            time.sleep(0.02)
        goal_handle.succeed()
        return NavigateToPose.Result()


@pytest.fixture
def system(request):
    rclpy.init()
    patrol = ZonePatrolNode(parameter_overrides=[
        Parameter('zones_file', value=ZONES_YAML),
        Parameter('nav_retry_delay_s', value=0.2),
        Parameter('wait_arm_ready', value=request.param == 'arm'),
        Parameter('align_enabled', value=False),   # 정렬 제어는 align_command 단위 테스트
    ])
    mock = Node('fake_nav2')
    reject = request.param if isinstance(request.param, int) else 0
    fake = FakeNav2(mock, reject_first=reject, delay_s=1.5 if request.param == 'slow' else 0.0)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(patrol)
    executor.add_node(mock)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    yield fake
    executor.shutdown()
    patrol.destroy_node()
    mock.destroy_node()
    rclpy.shutdown()
    spin.join(timeout=2.0)


def _wait_until(cond, timeout_s: float) -> bool:
    end = time.time() + timeout_s
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


@pytest.mark.parametrize('system', [3], indirect=True)
def test_rejected_goal_is_retried_not_skipped(system) -> None:
    fake = system
    assert _wait_until(lambda: len(fake.poses) == 1, 5.0)
    assert fake.goals[0] == pytest.approx((0.18, -3.06))
    assert fake.zones == ['aisle0_z1']


@pytest.mark.parametrize('system', [0], indirect=True)
def test_resume_moves_to_next_zone(system) -> None:
    fake = system
    assert _wait_until(lambda: len(fake.poses) == 1, 5.0)
    assert fake.resume.wait_for_service(timeout_sec=2.0)
    fake.resume.call_async(Trigger.Request())
    assert _wait_until(lambda: len(fake.poses) == 2, 5.0)
    assert fake.zones == ['aisle0_z1', 'aisle0_z2']
    assert fake.goals[1] == pytest.approx((0.80, -3.06))


@pytest.mark.parametrize('system', ['arm'], indirect=True)
def test_waits_for_arm_ready_before_first_goal(system) -> None:
    fake = system
    assert not _wait_until(lambda: len(fake.goals) > 0, 1.0)
    fake.ready_pub.publish(Bool(data=True))
    assert _wait_until(lambda: len(fake.poses) == 1, 5.0)
    assert fake.goals[0] == pytest.approx((0.18, -3.06))


def _simulate_align(start, goal, steps=4000, dt=0.05):
    """차동 구동 모형으로 align_command를 돌려 최종 자세, 완료 여부, 최대 yaw 이탈각을 낸다."""
    import math
    x, y, yaw = start
    done = False
    max_yaw_dev = abs(math.atan2(math.sin(yaw - goal[2]), math.cos(yaw - goal[2])))
    for _ in range(steps):
        v, w, done, finished = align_command(
            (x, y, yaw), goal, 0.01, math.radians(1.0), 0.05, 0.25, 1.0, 1.5, done)
        if finished:
            return (x, y, yaw), True, max_yaw_dev
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
        max_yaw_dev = max(max_yaw_dev, abs(math.atan2(math.sin(yaw - goal[2]), math.cos(yaw - goal[2]))))
    return (x, y, yaw), False, max_yaw_dev


@pytest.mark.parametrize('start', [
    (0.10, -3.02, 0.20),      # Nav2 허용오차 근처: 앞으로, 옆으로, 방향 틀어짐
    (0.26, -3.10, -0.25),     # 목표를 지나침 -> 후진
    (0.18, -3.04, 0.0),       # 옆으로만 2 cm -> 베드 쪽 90° 회전 없이 즉시 완료
])
def test_align_command_converges(start) -> None:
    import math
    goal = (0.18, -3.06, 0.0)
    (x, y, yaw), finished, max_yaw_dev = _simulate_align(start, goal)
    assert finished
    # 통로 진행축(X)과 방향(yaw)만 정밀 정렬하며, 베드 방향으로 90° 꺾지 않음
    assert abs(x - goal[0]) <= 0.02
    assert abs(math.atan2(math.sin(yaw - goal[2]), math.cos(yaw - goal[2]))) <= math.radians(1.0)
    assert max_yaw_dev <= math.radians(20.0)


@pytest.mark.parametrize('system', ['arm'], indirect=True)
def test_stop_then_play_restarts_from_first_zone_and_waits_arm(system) -> None:
    """L5: Stop 을 감지해 두고, 다음 Play 때 첫 구역부터 다시 (팔 준비도 다시 기다림)."""
    fake = system
    fake.ready_pub.publish(Bool(data=True))
    assert _wait_until(lambda: len(fake.poses) == 1, 5.0)
    assert fake.resume.wait_for_service(timeout_sec=2.0)
    fake.resume.call_async(Trigger.Request())
    assert _wait_until(lambda: len(fake.poses) == 2, 5.0)
    assert fake.zones == ['aisle0_z1', 'aisle0_z2']

    fake.sim_pub.publish(String(data='stopped'))
    time.sleep(0.3)
    stale = fake.resume.call_async(Trigger.Request())          # Stop 뒤 늦은 재개 요청
    assert _wait_until(stale.done, 2.0)
    assert stale.result().success is False
    fake.sim_pub.publish(String(data='playing'))
    assert not _wait_until(lambda: len(fake.goals) > 2, 0.8)   # arm_ready 다시 올 때까지 대기
    fake.ready_pub.publish(Bool(data=False))
    fake.ready_pub.publish(Bool(data=True))
    assert _wait_until(lambda: len(fake.poses) == 3, 5.0)
    assert fake.zones[-1] == 'aisle0_z1'                       # 처음부터 다시
    assert fake.goals[-1] == pytest.approx((0.18, -3.06))


@pytest.mark.parametrize('system', ['slow'], indirect=True)
def test_pause_cancels_drive_and_play_resends_same_zone(system) -> None:
    """Pause: 주행 Goal 취소 후 그 자리 대기. Play: 같은 구역으로 다시 출발."""
    fake = system
    assert _wait_until(lambda: len(fake.goals) == 1, 5.0)
    time.sleep(0.3)
    fake.sim_pub.publish(String(data='paused'))
    assert _wait_until(lambda: fake.canceled == 1, 3.0)
    time.sleep(2.0)                                            # Pause 동안 새 Goal·정지 발행 없음
    assert len(fake.goals) == 1
    assert fake.poses == []
    fake.sim_pub.publish(String(data='playing'))
    assert _wait_until(lambda: len(fake.poses) == 1, 6.0)
    assert len(fake.goals) == 2
    assert fake.goals[1] == fake.goals[0]                      # 같은 구역
    assert fake.zones == ['aisle0_z1']
