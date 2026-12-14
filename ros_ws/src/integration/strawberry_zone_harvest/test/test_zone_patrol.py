"""구역 순회 노드 테스트 (목 Nav2 NavigateToPose + 정지 odom)."""

from pathlib import Path
import threading
import time

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action import ActionServer, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import Trigger

from strawberry_zone_harvest.zone_patrol_node import LATCHED_QOS, ZonePatrolNode

ZONES_YAML = str(Path(__file__).resolve().parents[1] / 'config' / 'zones_v2.yaml')


class FakeNav2:
    """처음 reject_first개 Goal은 거절(Nav2 비활성 흉내), 이후 즉시 성공."""

    def __init__(self, node: Node, reject_first: int) -> None:
        self.reject_left = reject_first
        self.goals = []
        self.poses = []
        self.zones = []
        ActionServer(node, NavigateToPose, 'navigate_to_pose',
                     execute_callback=self._execute, goal_callback=self._on_goal)
        node.create_subscription(PoseStamped, 'robot/world_pose', self.poses.append, LATCHED_QOS)
        node.create_subscription(String, 'zone/active_id',
                                 lambda m: self.zones.append(m.data), LATCHED_QOS)
        self._odom_pub = node.create_publisher(Odometry, 'odom', 10)
        node.create_timer(0.05, lambda: self._odom_pub.publish(Odometry()))
        self.resume = node.create_client(Trigger, 'nav/resume_patrol')

    def _on_goal(self, goal):
        if self.reject_left > 0:
            self.reject_left -= 1
            return GoalResponse.REJECT
        self.goals.append((goal.pose.pose.position.x, goal.pose.pose.position.y))
        return GoalResponse.ACCEPT

    def _execute(self, goal_handle):
        goal_handle.succeed()
        return NavigateToPose.Result()


@pytest.fixture
def system(request):
    rclpy.init()
    patrol = ZonePatrolNode(parameter_overrides=[
        Parameter('zones_file', value=ZONES_YAML),
        Parameter('nav_retry_delay_s', value=0.2),
    ])
    mock = Node('fake_nav2')
    fake = FakeNav2(mock, reject_first=request.param)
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
