"""TfBroadcasterNode 단위 테스트: base_link -> m0609_base Static TF 발행을 검증한다."""

from pathlib import Path
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from taewon_nav_vision.tf_broadcaster_node import TfBroadcasterNode
from tf2_ros import Buffer, TransformListener

WORKSPACE_YAML = Path(__file__).resolve().parents[1] / 'config' / 'robot_workspace.yaml'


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
        assert abs(found.transform.translation.z - 0.5543) < 1e-4
        assert bool(tf_buffer.can_transform('map', 'odom', rclpy.time.Time())) is True
    finally:
        executor.remove_node(listener_node)
        executor.remove_node(tf_node)
        listener_node.destroy_node()
        tf_node.destroy_node()
        rclpy.shutdown()
