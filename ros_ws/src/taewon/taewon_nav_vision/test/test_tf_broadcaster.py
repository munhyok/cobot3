"""TfBroadcasterNode 단위 테스트: base_link -> m0609_base Static TF 발행을 검증한다."""

from pathlib import Path
import time

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from taewon_nav_vision.tf_broadcaster_node import TfBroadcasterNode
from taewon_nav_vision.zone_camera_bridge_node import ZoneCameraBridgeNode
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

PKG_ROOT = Path(__file__).resolve().parents[1]
WORKSPACE_YAML = PKG_ROOT / 'config' / 'robot_workspace.yaml'
ZONES_1M_YAML = PKG_ROOT / 'config' / 'zones_1m_test.yaml'


def test_static_tf_base_to_m0609() -> None:
    """robot_workspace.yaml 실측 높이(0.5543m)로 base_link -> m0609_base TF를 발행한다."""
    rclpy.init(
        args=[
            '--ros-args',
            '-p', f'workspace_yaml:={WORKSPACE_YAML}',
            '-p', 'publish_map_to_odom:=true',
        ]
    )
    tf_node = TfBroadcasterNode()
    listener_node = Node('test_tf_listener')
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, listener_node)
    _ = tf_listener

    executor = SingleThreadedExecutor()
    executor.add_node(tf_node)
    executor.add_node(listener_node)

    try:
        found = None
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if tf_buffer.can_transform('base_link', 'm0609_base', rclpy.time.Time()):
                found = tf_buffer.lookup_transform('base_link', 'm0609_base', rclpy.time.Time())
                break

        assert found is not None
        assert abs(found.transform.translation.x - (-0.234)) < 1e-4
        assert abs(found.transform.translation.z - 0.5543) < 1e-4
        assert bool(tf_buffer.can_transform('map', 'odom', rclpy.time.Time())) is True
    finally:
        executor.remove_node(listener_node)
        executor.remove_node(tf_node)
        listener_node.destroy_node()
        tf_node.destroy_node()
        rclpy.shutdown()


def test_zone_bridge_uses_tf_without_odom() -> None:
    """/odom 없이 /tf(map->odom->base_link)만으로 구역 진입(zone/active=True)을 판정한다."""
    rclpy.init(
        args=[
            '--ros-args',
            '-p', f'workspace_yaml:={WORKSPACE_YAML}',
            '-p', f'zones_yaml:={ZONES_1M_YAML}',
            '-p', 'publish_map_to_odom:=true',
            '-p', 'publish_fallback_camera_tf:=true',
        ]
    )
    tf_node = TfBroadcasterNode()
    bridge = ZoneCameraBridgeNode()
    helper = Node('test_tf_odom_pub')
    dyn_tf = TransformBroadcaster(helper)

    zone_active = {'value': None}
    helper.create_subscription(
        Bool, 'zone/active', lambda m: zone_active.__setitem__('value', m.data), 10
    )

    executor = SingleThreadedExecutor()
    for node in (tf_node, bridge, helper):
        executor.add_node(node)

    try:
        tf_msg = TransformStamped()
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = 'base_link'
        tf_msg.transform.translation.x = 0.55  # 0.0 ~ 1.2 m 구역 내부
        tf_msg.transform.translation.y = -2.60
        tf_msg.transform.rotation.w = 1.0

        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline and zone_active['value'] is not True:
            tf_msg.header.stamp = helper.get_clock().now().to_msg()
            dyn_tf.sendTransform(tf_msg)
            executor.spin_once(timeout_sec=0.05)

        assert zone_active['value'] is True
    finally:
        for node in (helper, bridge, tf_node):
            executor.remove_node(node)
            node.destroy_node()
        rclpy.shutdown()
