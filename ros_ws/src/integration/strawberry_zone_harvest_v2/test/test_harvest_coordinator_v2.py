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
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from strawberry_harvest_msgs.action import HarvestStem
from strawberry_msgs.srv import GetGraspPoint

from strawberry_zone_harvest_v2.harvest_coordinator_v2_node import HarvestCoordinatorV2
from strawberry_zone_harvest_v2.zone_patrol_node import LATCHED_QOS

ZONES_YAML = str(Path(__file__).resolve().parents[1] / 'config' / 'zones_v2.yaml')


class Peers:
    """목 서버 묶음과 호출 기록."""

    def __init__(self, node: Node) -> None:
        self.node = node
        self.grasp_calls = 0
        self.harvested = []
        self.harvest_quats = []
        self.backup_joints = []
        self.arm_targets = []
        self.resume_calls = 0
        self.resumed = threading.Event()
        self.empty_every = 0          # > 0 이면 이 횟수마다 한 번만 딸기를 돌려줌 (탐지 깜빡임 흉내)
        self._js_pub = node.create_publisher(JointState, '/joint_states', 10)
        node.create_subscription(JointState, '/adapter/arm_joint_target', self._on_arm, 10)
        node.create_service(GetGraspPoint, '/vision/get_grasp_point', self._on_grasp)
        ActionServer(node, HarvestStem, '/motion/harvest_stem', self._on_harvest)
        node.create_service(Trigger, '/nav/resume_patrol', self._on_resume)
        self.zone_pub = node.create_publisher(String, '/zone/active_id', LATCHED_QOS)
        self.pose_pub = node.create_publisher(PoseStamped, '/robot/world_pose', LATCHED_QOS)
        self.sim_pub = node.create_publisher(String, '/sim/state', LATCHED_QOS)
        self.ready = []
        node.create_subscription(Bool, '/zone/arm_ready', lambda m: self.ready.append(m.data),
                                 LATCHED_QOS)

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
        if self.empty_every and self.grasp_calls % self.empty_every != 0:
            res.success = False
            res.message = 'NO_TARGET'
            return res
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
        self.backup_joints.append(list(goal_handle.request.backup_joints))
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
        Parameter('capture_interval_s', value=0.0),
        Parameter('settle_s', value=0.05),
        Parameter('arm_speed_deg_s', value=0.0),   # 보간 없이 최종 목표만 (보간은 별도 테스트)
        Parameter('init_arm_on_start', value=False),   # 시작 자세 맞추기는 별도 테스트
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
    assert peers.grasp_calls == 36                      # 2쪽 x 6자세 x 3회
    assert sorted(peers.harvested) == [-0.45, 0.45]     # 쪽마다 1개, 여러 장·재관측 중복 제외
    # 관측 12 + 자른 뒤 관측 자세 복귀 2 (쪽마다 1개) + Home 1
    assert len(peers.arm_targets) == 15
    assert math.degrees(peers.arm_targets[0][0]) == pytest.approx(72.92, abs=0.01)
    assert peers.arm_targets[1] == peers.arm_targets[0]          # 자른 뒤 같은 관측 자세로 복귀
    assert math.degrees(peers.arm_targets[7][0]) == pytest.approx(72.92 - 180.0, abs=0.01)
    assert peers.arm_targets[8] == peers.arm_targets[7]
    assert [round(math.degrees(v), 1) for v in peers.arm_targets[-1]] == [0, 0, 90, 0, 90, 0]
    assert peers.resume_calls == 1


def test_single_side_zone_scans_only_that_side(system) -> None:
    peers = system
    peers.zone_pub.publish(String(data='aisle0_z1'))  # 왼쪽만
    time.sleep(0.2)
    peers.pose_pub.publish(peers.stop_pose())

    assert peers.resumed.wait(timeout=15.0)
    assert peers.grasp_calls == 18                      # 6자세 x 3회
    assert peers.harvested == [0.45]


def test_merges_captures_when_detection_flickers(system) -> None:
    """한 장만 보면 놓치는 딸기도 같은 자세에서 3번 찍어 합치면 딴다."""
    peers = system
    peers.empty_every = 3          # 3번 중 1번만 탐지됨
    peers.zone_pub.publish(String(data='aisle0_z1'))
    time.sleep(0.2)
    peers.pose_pub.publish(peers.stop_pose())

    assert peers.resumed.wait(timeout=15.0)
    assert peers.harvested == [0.45]
    # 첫 자세의 3번째 탐지에서 찾았으니 첫 자세에서 자르고 그 자세로 복귀
    assert peers.arm_targets[1] == peers.arm_targets[0]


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


def test_backup_joints_is_scan_pose_and_path_keeps_camera_above(system) -> None:
    """모션 노드 IK warm start = 관측 자세, 그 자세에서 접근·후퇴·복귀까지 카메라가 위."""
    import numpy as np
    from strawberry_harvest.m0609_kinematics import M0609Kinematics
    from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat

    from strawberry_zone_harvest_v2.approach_planner import min_camera_height_on_path
    from strawberry_zone_harvest_v2.zone_config import load_zone_plan

    peers = system
    peers.zone_pub.publish(String(data='aisle1_z2'))
    time.sleep(0.2)
    peers.pose_pub.publish(peers.stop_pose())
    assert peers.resumed.wait(timeout=15.0)

    arm = load_zone_plan(ZONES_YAML).arm
    kin = M0609Kinematics()
    assert len(peers.backup_joints) == 2
    for quat, start, y in zip(peers.harvest_quats, peers.backup_joints, peers.harvested):
        assert len(start) == 6
        assert start[0] == pytest.approx(math.radians(72.92 if y > 0 else 72.92 - 180.0))
        adj = np.array([0.05, y, 0.25 + arm.grasp_z_offset_m])
        d = quat_xyzw_to_rotmat(np.array(quat))[:, 2]
        path, ok = kin.plan_cartesian_line(adj - d * arm.pre_approach_dist_m, adj,
                                           np.array(quat), steps=arm.cartesian_steps,
                                           warm_start=np.array(start))
        assert ok
        back, ok = kin.plan_cartesian_line(adj, adj - d * arm.retreat_dist_m, np.array(quat),
                                           steps=arm.cartesian_steps, warm_start=path[-1])
        assert ok
        moves = [np.array(start)] + path + back + [np.array(start)]
        assert min_camera_height_on_path(kin, moves, arm.camera_offset_link6_m) >= \
            arm.min_camera_above_m


@pytest.fixture
def init_system():
    rclpy.init()
    mock = Node('mock_zone_peers')
    peers = Peers(mock)
    ready = []
    mock.create_subscription(Bool, '/zone/arm_ready', lambda m: ready.append(m.data), LATCHED_QOS)
    coordinator = HarvestCoordinatorV2(parameter_overrides=[
        Parameter('zones_file', value=ZONES_YAML),
        Parameter('capture_interval_s', value=0.0),
        Parameter('settle_s', value=0.0),
        Parameter('arm_speed_deg_s', value=0.0),
    ])
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(coordinator)
    executor.add_node(mock)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    yield peers, ready
    executor.shutdown()
    coordinator.destroy_node()
    mock.destroy_node()
    rclpy.shutdown()
    spin.join(timeout=2.0)


def test_start_moves_home_before_arm_ready(init_system) -> None:
    """작동 전: 현재 자세가 무엇이든 Home(카메라 위)으로 옮긴 뒤에만 arm_ready."""
    peers, ready = init_system
    time.sleep(0.5)
    assert ready == []                       # 관절 상태 전에는 준비 안 됨
    js = JointState()
    js.name = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
    js.position = [0.0] * 6                  # 아무 자세
    peers._js_pub.publish(js)
    end = time.time() + 10.0
    while time.time() < end and not ready:
        time.sleep(0.05)
    assert ready == [True]
    assert [round(math.degrees(v), 1) for v in peers.arm_targets[-1]] == [0, 0, 90, 0, 90, 0]


@pytest.fixture
def ramp_system():
    rclpy.init()
    coordinator = HarvestCoordinatorV2(parameter_overrides=[
        Parameter('zones_file', value=ZONES_YAML),
        Parameter('capture_interval_s', value=0.0),
        Parameter('settle_s', value=0.0),
        Parameter('arm_speed_deg_s', value=180.0),
        Parameter('init_arm_on_start', value=False),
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


def _until(cond, timeout_s: float) -> bool:
    end = time.time() + timeout_s
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


def test_pause_holds_zone_until_play(system) -> None:
    """Pause 중 정지 신호가 와도 팔·탐지 명령을 보내지 않고, Play 하면 이어서 한다."""
    peers = system
    peers.zone_pub.publish(String(data='aisle0_z1'))
    peers.sim_pub.publish(String(data='paused'))
    time.sleep(0.3)
    peers.pose_pub.publish(peers.stop_pose())
    time.sleep(1.5)
    assert peers.arm_targets == []
    assert peers.grasp_calls == 0
    peers.sim_pub.publish(String(data='playing'))
    assert peers.resumed.wait(timeout=15.0)
    assert peers.harvested == [0.45]


def test_stop_cancels_zone_and_play_restarts(system) -> None:
    """Stop: 하던 구역 취소(주행 재개 안 함) + arm_ready 해제. 다음 Play: arm_ready 후 새 구역 처리."""
    peers = system
    assert _until(lambda: peers.ready == [True], 2.0)
    peers.zone_pub.publish(String(data='aisle0_z1'))
    peers.sim_pub.publish(String(data='paused'))
    time.sleep(0.3)
    peers.pose_pub.publish(peers.stop_pose())
    time.sleep(0.5)
    peers.sim_pub.publish(String(data='stopped'))
    assert _until(lambda: peers.ready[-1] is False, 2.0)
    time.sleep(0.5)
    assert peers.resume_calls == 0
    assert peers.grasp_calls == 0
    peers.sim_pub.publish(String(data='playing'))
    assert _until(lambda: peers.ready[-1] is True, 3.0)
    assert peers.resume_calls == 0                     # 취소한 구역은 Play 뒤에도 이어서 안 함
    peers.pose_pub.publish(peers.stop_pose())          # 처음부터 다시 온 정지 신호
    assert peers.resumed.wait(timeout=15.0)
    assert peers.resume_calls == 1
