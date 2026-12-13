"""구역 정지 수확 코디네이터 v2 테스트 (목 서버: 파지점, 수확, 주행 재개, 관절 상태 에코)."""

import math
from pathlib import Path
import threading
import time

from geometry_msgs.msg import PointStamped, PoseStamped
import pytest
import rclpy
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from strawberry_harvest_msgs.action import HarvestStem
from strawberry_msgs.srv import GetGraspPoint

from strawberry_zone_harvest.harvest_coordinator_v2_node import HarvestCoordinatorV2
from strawberry_zone_harvest.zone_patrol_node import LATCHED_QOS

ZONES_YAML = str(Path(__file__).resolve().parents[1] / 'config' / 'zones_v2.yaml')


class Peers:
    """목 서버 묶음과 호출 기록."""

    def __init__(self, node: Node) -> None:
        self.node = node
        self.grasp_calls = 0
        self.harvested = []
        self.harvest_quats = []
        self.arm_targets = []
        self.resume_calls = 0
        self.resumed = threading.Event()
        self._js_pub = node.create_publisher(JointState, '/joint_states', 10)
        node.create_subscription(JointState, '/adapter/arm_joint_target', self._on_arm, 10)
        node.create_service(GetGraspPoint, '/vision/get_grasp_point', self._on_grasp)
        ActionServer(node, HarvestStem, '/motion/harvest_stem', self._on_harvest)
        node.create_service(Trigger, '/nav/resume_patrol', self._on_resume)
        self.zone_pub = node.create_publisher(String, '/zone/active_id', LATCHED_QOS)
        self.pose_pub = node.create_publisher(PoseStamped, '/robot/world_pose', LATCHED_QOS)

    def _on_arm(self, msg: JointState) -> None:
        self.arm_targets.append(list(msg.position))
        echo = JointState()
        echo.name = list(msg.name)
        echo.position = list(msg.position)
        self._js_pub.publish(echo)

    def _on_grasp(self, req, res):
        self.grasp_calls += 1
        assert req.scan_trigger is True
        # 왼쪽 관측(J1 > 0)이면 왼쪽 딸기, 오른쪽이면 오른쪽 딸기. 같은 쪽 재관측은 같은 딸기.
        j1 = self.arm_targets[-1][0] if self.arm_targets else 0.0
        y = 0.45 if j1 > 0 else -0.45
        p = PointStamped()
        p.header.frame_id = 'm0609_base'
        p.point.x, p.point.y, p.point.z = 0.05, y, 0.25
        res.success = True
        res.message = 'OK'
        res.grasp_points = [p]
        res.berry_ids = [f'berry_{self.grasp_calls}']
        res.ripeness_scores = [0.9]
        res.confidences = [0.9]
        res.sigma_mm = [1.0]
        return res

    def _on_harvest(self, goal_handle):
        pose = goal_handle.request.target_pose_base.pose
        self.harvested.append(pose.position.y)
        o = pose.orientation
        self.harvest_quats.append((o.x, o.y, o.z, o.w))
        goal_handle.succeed()
        result = HarvestStem.Result()
        result.success = True
        return result

    def _on_resume(self, _req, res):
        self.resume_calls += 1
        res.success = True
        self.resumed.set()
        return res

    def stop_pose(self, age_s: float = 0.0) -> PoseStamped:
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        stamp = self.node.get_clock().now() - rclpy.duration.Duration(seconds=age_s)
        msg.header.stamp = stamp.to_msg()
        msg.pose.orientation.w = 1.0
        return msg


@pytest.fixture
def system():
    rclpy.init()
    coordinator = HarvestCoordinatorV2(parameter_overrides=[
        Parameter('zones_file', value=ZONES_YAML),
        Parameter('settle_s', value=0.05),
        Parameter('arm_speed_deg_s', value=0.0),   # 보간 없이 최종 목표만 (보간은 별도 테스트)
    ])
    mock = Node('mock_zone_peers')
    peers = Peers(mock)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(coordinator)
    executor.add_node(mock)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    time.sleep(0.3)
    yield peers
    executor.shutdown()
    coordinator.destroy_node()
    mock.destroy_node()
    rclpy.shutdown()
    spin.join(timeout=2.0)


def test_both_sides_three_poses_dedupe_then_home_and_resume(system) -> None:
    peers = system
    peers.zone_pub.publish(String(data='aisle1_z2'))  # 양쪽 베드 구역
    time.sleep(0.2)
    peers.pose_pub.publish(peers.stop_pose())

    assert peers.resumed.wait(timeout=15.0), '구역 수확이 끝나지 않음'
    assert peers.grasp_calls == 6                       # 2쪽 x 3자세
    assert sorted(peers.harvested) == [-0.45, 0.45]     # 쪽마다 1개, 재관측 중복 제외
    assert len(peers.arm_targets) == 7                  # 관측 6 + 복귀 1
    assert math.degrees(peers.arm_targets[0][0]) == pytest.approx(77.3, abs=0.01)
    assert math.degrees(peers.arm_targets[3][0]) == pytest.approx(77.3 - 180.0, abs=0.01)
    assert [round(math.degrees(v), 1) for v in peers.arm_targets[-1]] == [0, 0, 90, 0, 90, 0]
    assert peers.resume_calls == 1


def test_single_side_zone_scans_only_that_side(system) -> None:
    peers = system
    peers.zone_pub.publish(String(data='aisle0_z1'))  # 왼쪽만
    time.sleep(0.2)
    peers.pose_pub.publish(peers.stop_pose())

    assert peers.resumed.wait(timeout=15.0)
    assert peers.grasp_calls == 3
    assert peers.harvested == [0.45]


def test_stale_world_pose_ignored(system) -> None:
    peers = system
    peers.zone_pub.publish(String(data='aisle0_z1'))
    time.sleep(0.2)
    peers.pose_pub.publish(peers.stop_pose(age_s=10.0))

    assert not peers.resumed.wait(timeout=1.5)
    assert peers.grasp_calls == 0


def _tool_axes(qxyzw):
    """quaternion(x, y, z, w) -> (툴 +Y, 툴 +Z) 축 벡터 (m0609_base 기준)."""
    x, y, z, w = qxyzw
    y_axis = (2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x))
    z_axis = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    return y_axis, z_axis


def test_harvest_orientation_keeps_camera_above_gripper(system) -> None:
    """카메라(툴 -Y 쪽)가 위에 오도록 툴 +Y는 아래, 접근축(+Z)은 수평으로 딸기를 향한다."""
    peers = system
    peers.zone_pub.publish(String(data='aisle1_z2'))
    time.sleep(0.2)
    peers.pose_pub.publish(peers.stop_pose())

    assert peers.resumed.wait(timeout=15.0)
    assert len(peers.harvest_quats) == 2
    for quat, target_y in zip(peers.harvest_quats, peers.harvested):
        y_axis, z_axis = _tool_axes(quat)
        assert y_axis[2] == pytest.approx(-1.0, abs=1e-6)   # 툴 +Y 아래 -> 카메라 위
        assert z_axis[2] == pytest.approx(0.0, abs=1e-6)    # 접근축 수평
        assert z_axis[1] * target_y > 0                     # 딸기 쪽을 향함


@pytest.fixture
def ramp_system():
    rclpy.init()
    coordinator = HarvestCoordinatorV2(parameter_overrides=[
        Parameter('zones_file', value=ZONES_YAML),
        Parameter('settle_s', value=0.0),
        Parameter('arm_speed_deg_s', value=180.0),
    ])
    mock = Node('mock_zone_peers')
    peers = Peers(mock)
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(coordinator)
    executor.add_node(mock)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    time.sleep(0.3)
    # 시작 자세 = Home (현재 관절값이 있어야 보간 가능)
    js = JointState()
    js.name = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
    js.position = [math.radians(v) for v in (0, 0, 90, 0, 90, 0)]
    peers._js_pub.publish(js)
    time.sleep(0.2)
    yield peers
    executor.shutdown()
    coordinator.destroy_node()
    mock.destroy_node()
    rclpy.shutdown()
    spin.join(timeout=2.0)


def test_arm_moves_are_joint_interpolated(ramp_system) -> None:
    """관절 목표를 한 번에 던지지 않고 작은 간격으로 보간해 보낸다 (경로 = 관절 직선)."""
    peers = ramp_system
    peers.zone_pub.publish(String(data='aisle0_z1'))
    time.sleep(0.2)
    peers.pose_pub.publish(peers.stop_pose())

    assert peers.resumed.wait(timeout=30.0)
    steps = [max(abs(a - b) for a, b in zip(p, q))
             for p, q in zip(peers.arm_targets, peers.arm_targets[1:])]
    assert len(peers.arm_targets) > 20
    assert math.degrees(max(steps)) <= 180.0 / 50.0 + 0.01   # 50 Hz x 180°/s
    assert [round(math.degrees(v), 1) for v in peers.arm_targets[-1]] == [0, 0, 90, 0, 90, 0]
