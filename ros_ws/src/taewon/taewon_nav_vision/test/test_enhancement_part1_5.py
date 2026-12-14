"""1~5단계 고도화(남은 WP 재개 · 재정지 방지 쿨다운 · 제자리 양면 스캔) 단위 테스트."""

import math
from pathlib import Path
import time

from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from taewon_nav_vision.nav2_patrol_node import Nav2PatrolNode
from taewon_nav_vision.strawberry_detector_node import StrawberryDetectorNode
from taewon_nav_vision.zone_camera_bridge_node import ZoneCameraBridgeNode

PKG_ROOT = Path(__file__).resolve().parents[1]
ZONES_1M_YAML = PKG_ROOT / 'config' / 'zones_1m_test.yaml'
WORKSPACE_YAML = PKG_ROOT / 'config' / 'robot_workspace.yaml'
WAYPOINTS_YAML = PKG_ROOT / 'config' / 'nav_waypoints.yaml'

SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)


def _make_odom(x_m: float, vx_mps: float = 0.0, y_m: float = -2.60) -> Odometry:
    """테스트용 Odometry 메시지를 생성한다."""
    msg = Odometry()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x = float(x_m)
    msg.pose.pose.position.y = float(y_m)
    msg.pose.pose.orientation.w = 1.0
    msg.twist.twist.linear.x = float(vx_mps)
    return msg


def _make_rgb_with_ripe_berry(width: int = 64, height: int = 64) -> Image:
    """중앙에 완숙 빨간 딸기 패치가 포함된 rgb8 Image를 생성한다."""
    arr = np.zeros((height, width, 3), dtype=np.uint8)
    arr[22:42, 22:42, 0] = 220
    arr[22:42, 22:42, 1] = 20
    arr[22:42, 22:42, 2] = 20
    msg = Image()
    msg.height = height
    msg.width = width
    msg.encoding = 'rgb8'
    msg.step = width * 3
    msg.data = arr.tobytes()
    return msg


def _make_depth(depth_m: float = 0.55, width: int = 64, height: int = 64) -> Image:
    """32FC1(m) 깊이 이미지를 생성한다."""
    arr = np.full((height, width), depth_m, dtype=np.float32)
    msg = Image()
    msg.height = height
    msg.width = width
    msg.encoding = '32FC1'
    msg.step = width * 4
    msg.data = arr.tobytes()
    return msg


def _spin_for(executor: SingleThreadedExecutor, duration_sec: float) -> None:
    """지정 시간 동안 ROS 2 콜백과 타이머를 처리한다."""
    end_t = time.monotonic() + duration_sec
    while time.monotonic() < end_t:
        executor.spin_once(timeout_sec=0.02)


def test_remaining_waypoints_and_resume_cooldown() -> None:
    """남은 Waypoint 인덱싱과 주행 재개 후 0.30 m 쿨다운을 검증한다."""
    rclpy.init(
        args=[
            '--ros-args',
            '-p', f'waypoints_yaml:={WAYPOINTS_YAML}',
            '-p', f'workspace_yaml:={WORKSPACE_YAML}',
            '-p', 'use_nav2_action:=true',
            '-p', 'resume_cooldown_dist_m:=0.30',
        ]
    )
    patrol = Nav2PatrolNode()
    detector = StrawberryDetectorNode()
    harness = Node('test_part1_5_harness')

    detected_flags = []
    resume_events = []
    odom_pub = harness.create_publisher(Odometry, 'odom', 10)
    zone_pub = harness.create_publisher(Bool, 'zone/active', 10)
    scan_side_pub = harness.create_publisher(String, 'arm/scan_side', 10)
    rgb_pub = harness.create_publisher(Image, 'camera/color/image_raw', SENSOR_QOS)
    depth_pub = harness.create_publisher(Image, 'camera/depth/image_raw', SENSOR_QOS)
    harness.create_subscription(
        Bool, 'vision/strawberry_detected', lambda m: detected_flags.append(bool(m.data)), 10
    )
    harness.create_subscription(
        Bool, 'nav/resume_event', lambda m: resume_events.append(bool(m.data)), 10
    )

    executor = SingleThreadedExecutor()
    executor.add_node(patrol)
    executor.add_node(detector)
    executor.add_node(harness)

    try:
        # 1. Waypoint 통과 추적 검증 (-1.50, -0.60 통과 -> 남은 WP는 0.20, 1.00, 1.60)
        assert len(patrol.remaining_waypoints()) == 5
        patrol._update_passed_waypoints(-1.45, -2.60)
        patrol._update_passed_waypoints(-0.55, -2.60)
        rem_xs = [round(w.pose.position.x, 2) for w in patrol.remaining_waypoints()]
        assert rem_xs == [0.20, 1.00, 1.60], f'남은 WP 불일치: {rem_xs}'

        # 2. 구역 진입 + 1차 탐지 정지 트리거
        zone_pub.publish(Bool(data=True))
        depth = _make_depth(0.55)
        rgb = _make_rgb_with_ripe_berry()
        for _ in range(6):
            odom_pub.publish(_make_odom(0.20, 0.25))
            depth_pub.publish(depth)
            rgb_pub.publish(rgb)
            _spin_for(executor, 0.04)
        assert True in detected_flags

        # 3. 정지 안정화 후 right 상태에서는 재개 보류 -> left 복귀 후 /nav/resume_patrol 성공
        scan_side_pub.publish(String(data='right'))
        for _ in range(3):
            odom_pub.publish(_make_odom(0.20, 0.0))
            _spin_for(executor, 0.04)
        resume_cli = harness.create_client(Trigger, 'nav/resume_patrol')
        assert resume_cli.wait_for_service(timeout_sec=2.0)
        fut_blocked = resume_cli.call_async(Trigger.Request())
        for _ in range(4):
            odom_pub.publish(_make_odom(0.20, 0.0))
            _spin_for(executor, 0.04)
        assert fut_blocked.result() is not None and not fut_blocked.result().success

        scan_side_pub.publish(String(data='left'))
        _spin_for(executor, 0.04)
        fut = resume_cli.call_async(Trigger.Request())
        for _ in range(5):
            odom_pub.publish(_make_odom(0.20, 0.0))
            _spin_for(executor, 0.04)
        assert fut.result() is not None and fut.result().success
        assert True in resume_events

        # 4. 0.15 m 이동 중에는 쿨다운으로 재탐지 억제
        detected_flags.clear()
        for _ in range(6):
            odom_pub.publish(_make_odom(0.35, 0.25))
            depth_pub.publish(depth)
            rgb_pub.publish(rgb)
            _spin_for(executor, 0.04)
        assert True not in detected_flags

        # 5. 0.35 m 이상 이동(0.56 m) 후 쿨다운 해제 -> 재탐지 가능
        odom_pub.publish(_make_odom(0.56, 0.25))
        _spin_for(executor, 0.05)
        for _ in range(6):
            odom_pub.publish(_make_odom(0.56, 0.25))
            depth_pub.publish(depth)
            rgb_pub.publish(rgb)
            _spin_for(executor, 0.04)
        assert True in detected_flags
    finally:
        executor.shutdown()
        harness.destroy_node()
        detector.destroy_node()
        patrol.destroy_node()
        rclpy.shutdown()


def test_dual_side_scan_via_home_and_lock() -> None:
    """사전 스캔 마진, 잠금 보호, Home(0도) 경유 좌/우 양면 스캔 전환을 검증한다."""
    rclpy.init(
        args=[
            '--ros-args',
            '-p', f'zones_yaml:={ZONES_1M_YAML}',
            '-p', 'use_arm_scan_pose:=true',
            '-p', 'arm_control_mode:=joint_state',
            '-p', 'arm_pre_scan_margin_m:=0.8',
            '-p', 'arm_switch_settle_sec:=0.10',
            '-p', 'arm_ramp_duration_sec:=0.05',
        ]
    )
    bridge = ZoneCameraBridgeNode()
    harness = Node('test_dual_side_harness')

    joint_cmds = []
    odom_pub = harness.create_publisher(Odometry, 'odom', 10)
    harness.create_subscription(
        JointState,
        'joint_command',
        lambda m: joint_cmds.append([round(math.degrees(v), 1) for v in m.position]),
        10,
    )

    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    executor.add_node(harness)

    try:
        # 1. 구역 진입 전 WP_ALIGN(-0.60 m) -> arm_pre_scan_margin_m(0.8) 내로 좌측(+78) 사전 스캔
        odom_pub.publish(_make_odom(-0.60, 0.50))
        _spin_for(executor, 0.15)
        assert any(abs(cmd[0] - 78.0) < 1.0 for cmd in joint_cmds)

        # 2. 우측 스캔 전환 서비스 -> Home(0) 경유 후 우측(-78) 전환
        joint_cmds.clear()
        right_cli = harness.create_client(Trigger, 'arm/switch_to_right_scan')
        assert right_cli.wait_for_service(timeout_sec=2.0)
        fut = right_cli.call_async(Trigger.Request())
        _spin_for(executor, 0.25)
        assert fut.result() is not None and fut.result().success
        assert any(abs(cmd[0] - 0.0) < 1.0 for cmd in joint_cmds)
        assert any(abs(cmd[0] + 78.0) < 1.0 for cmd in joint_cmds)

        # 3. 잠금 중에는 구역 내 odom 갱신에도 좌측(+78)으로 덮어쓰지 않음
        joint_cmds.clear()
        odom_pub.publish(_make_odom(0.30, 0.0))
        _spin_for(executor, 0.15)
        assert joint_cmds == []

        # 4. 좌측 복귀 서비스 -> Home(0) 경유 후 좌측(+78) 복귀 및 잠금 해제
        left_cli = harness.create_client(Trigger, 'arm/restore_left_scan')
        assert left_cli.wait_for_service(timeout_sec=2.0)
        fut = left_cli.call_async(Trigger.Request())
        _spin_for(executor, 0.25)
        assert fut.result() is not None and fut.result().success
        assert any(abs(cmd[0] - 0.0) < 1.0 for cmd in joint_cmds)
        assert any(abs(cmd[0] - 78.0) < 1.0 for cmd in joint_cmds)
    finally:
        executor.shutdown()
        harness.destroy_node()
        bridge.destroy_node()
        rclpy.shutdown()
