"""1m 구역 주행 -> 저속 전환 -> 1차 탐지 -> 정지 -> /robot/world_pose -> 재개 통합 테스트."""

from pathlib import Path
import time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from taewon_nav_vision.nav2_patrol_node import Nav2PatrolNode
from taewon_nav_vision.strawberry_detector_node import StrawberryDetectorNode
from taewon_nav_vision.zone_camera_bridge_node import ZoneCameraBridgeNode

PKG_ROOT = Path(__file__).resolve().parents[1]
ZONES_1M_YAML = PKG_ROOT / 'config' / 'zones_1m_test.yaml'
WORKSPACE_YAML = PKG_ROOT / 'config' / 'robot_workspace.yaml'

WORLD_POSE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)


def _make_odom(x_m: float, vx_mps: float, y_m: float = -2.60) -> Odometry:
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


def test_one_meter_patrol_detect_stop_and_resume() -> None:
    """3개 노드가 연동되어 구역 저속, 1차 탐지 정지, world_pose 발행, 재개까지 검증한다."""
    rclpy.init(
        args=[
            '--ros-args',
            '-p', f'zones_yaml:={ZONES_1M_YAML}',
            '-p', f'workspace_yaml:={WORKSPACE_YAML}',
            '-p', 'align_enabled:=false',
            '-p', 'use_arm_scan_pose:=true',
            '-p', 'arm_control_mode:=joint_state',
        ]
    )

    bridge = ZoneCameraBridgeNode()
    detector = StrawberryDetectorNode()
    patrol = Nav2PatrolNode()
    harness = Node('test_1m_harness')

    state = {
        'zone_active': None,
        'cmd_vel_x': None,
        'detected': None,
        'world_pose': None,
        'joint_cmd': None,
    }

    odom_pub = harness.create_publisher(Odometry, 'odom', 10)
    rgb_pub = harness.create_publisher(Image, 'camera/color/image_raw', SENSOR_QOS)
    depth_pub = harness.create_publisher(Image, 'camera/depth/image_raw', SENSOR_QOS)
    resume_cli = harness.create_client(Trigger, 'nav/resume_patrol')

    harness.create_subscription(
        Bool, 'zone/active', lambda m: state.__setitem__('zone_active', m.data), 10
    )
    harness.create_subscription(
        Twist, 'cmd_vel', lambda m: state.__setitem__('cmd_vel_x', m.linear.x), 10
    )
    harness.create_subscription(
        Bool, 'vision/strawberry_detected',
        lambda m: state.__setitem__('detected', m.data), 10
    )
    harness.create_subscription(
        PoseStamped, 'robot/world_pose',
        lambda m: state.__setitem__('world_pose', m), WORLD_POSE_QOS
    )
    harness.create_subscription(
        JointState, 'joint_command',
        lambda m: state.__setitem__('joint_cmd', m), 10
    )

    executor = SingleThreadedExecutor()
    for node in (bridge, detector, patrol, harness):
        executor.add_node(node)

    try:
        # 1. 구역 밖(-1.2m): 일반 주행 속도 0.50 m/s
        for _ in range(4):
            odom_pub.publish(_make_odom(-1.20, 0.50))
            _spin_for(executor, 0.06)
        assert state['zone_active'] is False
        assert abs(state['cmd_vel_x'] - 0.50) < 1e-3

        # 2. 1m 구역 진입(0.50m): 저속 0.25 m/s 전환
        for _ in range(4):
            odom_pub.publish(_make_odom(0.50, 0.25))
            _spin_for(executor, 0.06)
        assert state['zone_active'] is True
        assert abs(state['cmd_vel_x'] - 0.25) < 1e-3
        assert state['joint_cmd'] is not None
        assert len(state['joint_cmd'].position) == 6

        # 3. 1차 원거리 탐지 (완숙 빨간 딸기 4프레임 -> K-of-N 3/5 확정)
        depth_msg = _make_depth(0.55)
        rgb_msg = _make_rgb_with_ripe_berry()
        for _ in range(4):
            odom_pub.publish(_make_odom(0.55, 0.25))
            depth_pub.publish(depth_msg)
            rgb_pub.publish(rgb_msg)
            _spin_for(executor, 0.05)
        assert state['detected'] is True

        # 4. 감속 정지 완료(|v| < 0.005 m/s) -> cmd_vel=0 & /robot/world_pose 발행
        for _ in range(4):
            odom_pub.publish(_make_odom(0.58, 0.0))
            _spin_for(executor, 0.06)
        assert abs(state['cmd_vel_x']) < 1e-6
        assert state['world_pose'] is not None
        assert state['world_pose'].header.frame_id == 'map'
        assert abs(state['world_pose'].pose.position.x - 0.58) < 1e-3

        # 5. /nav/resume_patrol 서비스 호출 시 주행 재개
        assert resume_cli.wait_for_service(timeout_sec=1.0)
        future = resume_cli.call_async(Trigger.Request())
        for _ in range(10):
            odom_pub.publish(_make_odom(0.58, 0.0))
            _spin_for(executor, 0.05)
            if future.done():
                break
        assert future.done() and future.result().success is True
        assert state['cmd_vel_x'] > 0.0
    finally:
        for node in (harness, patrol, detector, bridge):
            executor.remove_node(node)
            node.destroy_node()
        rclpy.shutdown()


def test_nav2_waypoints_and_speed_limit_mode() -> None:
    """use_nav2_action=True 시 nav_waypoints.yaml을 로드하고 /speed_limit을 발행한다."""
    from nav2_msgs.msg import SpeedLimit
    from std_msgs.msg import Float32

    wp_yaml = PKG_ROOT / 'config' / 'nav_waypoints.yaml'
    rclpy.init(
        args=[
            '--ros-args',
            '-p', 'use_nav2_action:=true',
            '-p', f'waypoints_yaml:={wp_yaml}',
        ]
    )
    patrol = Nav2PatrolNode()
    harness = Node('test_nav2_harness')
    limits = []
    limit_pub = harness.create_publisher(Float32, 'zone/speed_limit', 10)
    harness.create_subscription(SpeedLimit, 'speed_limit', lambda m: limits.append(m), 10)

    executor = SingleThreadedExecutor()
    executor.add_node(patrol)
    executor.add_node(harness)

    try:
        assert len(patrol._waypoints) == 5
        assert patrol._waypoints[0].header.frame_id == 'map'
        for _ in range(5):
            limit_pub.publish(Float32(data=0.25))
            _spin_for(executor, 0.05)
        assert any(abs(m.speed_limit - 0.25) < 1e-3 and m.percentage is False for m in limits)
    finally:
        for node in (harness, patrol):
            executor.remove_node(node)
            node.destroy_node()
        rclpy.shutdown()
