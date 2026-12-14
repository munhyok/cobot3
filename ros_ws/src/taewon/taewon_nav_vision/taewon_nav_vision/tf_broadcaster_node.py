"""
Nova Carter(base_link)와 Doosan M0609(m0609_base) 간 Static TF(/tf_static) 발행 노드.

실행: ros2 run taewon_nav_vision tf_broadcaster
"""

import math
from pathlib import Path
from typing import List, Optional

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.node import Node
from taewon_nav_vision.workspace_filter import DEFAULT_WORKSPACE_YAML
from tf2_ros import StaticTransformBroadcaster
import yaml

# ============================================================
# 1. 상수
# ============================================================
DEFAULT_PARENT_FRAME = 'base_link'
DEFAULT_CHILD_FRAME = 'm0609_base'
DEFAULT_CHASSIS_TO_M0609_X_M = -0.234  # m (NovaCarter 차체 정중앙 마운트 오프셋)
DEFAULT_CHASSIS_TO_M0609_Z_M = 0.5543  # m (sim_scene_1m.usd 실측)
DEFAULT_CAMERA_FRAME = 'camera_color_optical_frame'


def _make_static_transform(
    stamp: object,
    parent_frame: str,
    child_frame: str,
    x_m: float,
    y_m: float,
    z_m: float,
    roll_rad: float = 0.0,
    pitch_rad: float = 0.0,
    yaw_rad: float = 0.0,
) -> TransformStamped:
    """오일러 각(roll, pitch, yaw)을 쿼터니언으로 변환해 TransformStamped를 생성한다."""
    tf_msg = TransformStamped()
    tf_msg.header.stamp = stamp
    tf_msg.header.frame_id = parent_frame
    tf_msg.child_frame_id = child_frame
    tf_msg.transform.translation.x = float(x_m)
    tf_msg.transform.translation.y = float(y_m)
    tf_msg.transform.translation.z = float(z_m)

    cr = math.cos(roll_rad * 0.5)
    sr = math.sin(roll_rad * 0.5)
    cp = math.cos(pitch_rad * 0.5)
    sp = math.sin(pitch_rad * 0.5)
    cy = math.cos(yaw_rad * 0.5)
    sy = math.sin(yaw_rad * 0.5)

    tf_msg.transform.rotation.x = sr * cp * cy - cr * sp * sy
    tf_msg.transform.rotation.y = cr * sp * cy + sr * cp * sy
    tf_msg.transform.rotation.z = cr * cp * sy - sr * sp * cy
    tf_msg.transform.rotation.w = cr * cp * cy + sr * sp * sy
    return tf_msg


# ============================================================
# 2. TfBroadcasterNode 클래스
# ============================================================
class TfBroadcasterNode(Node):
    """robot_workspace.yaml 실측값을 읽어 /tf_static에 로봇 결합 TF를 발행한다."""

    def __init__(self) -> None:
        super().__init__('tf_broadcaster')

        self.declare_parameter('workspace_yaml', str(DEFAULT_WORKSPACE_YAML))
        self.declare_parameter('parent_frame', DEFAULT_PARENT_FRAME)
        self.declare_parameter('child_frame', DEFAULT_CHILD_FRAME)
        self.declare_parameter('x_m', DEFAULT_CHASSIS_TO_M0609_X_M)
        self.declare_parameter('y_m', 0.0)
        self.declare_parameter('z_m', -1.0)  # 음수면 YAML의 chassis_to_m0609_z_m 사용
        self.declare_parameter('yaw_deg', 0.0)
        self.declare_parameter('publish_map_to_odom', False)
        self.declare_parameter('publish_fallback_camera_tf', False)

        ws_path = Path(self.get_parameter('workspace_yaml').get_parameter_value().string_value)
        parent_frame = self.get_parameter('parent_frame').get_parameter_value().string_value
        child_frame = self.get_parameter('child_frame').get_parameter_value().string_value
        x_m = self.get_parameter('x_m').get_parameter_value().double_value
        y_m = self.get_parameter('y_m').get_parameter_value().double_value
        z_param = self.get_parameter('z_m').get_parameter_value().double_value
        yaw_deg = self.get_parameter('yaw_deg').get_parameter_value().double_value
        pub_map_odom = self.get_parameter('publish_map_to_odom').get_parameter_value().bool_value
        pub_cam = self.get_parameter('publish_fallback_camera_tf').get_parameter_value().bool_value

        z_m = z_param if z_param >= 0.0 else self._load_mount_z_m(ws_path)
        now = self.get_clock().now().to_msg()

        transforms: List[TransformStamped] = [
            _make_static_transform(
                now, parent_frame, child_frame, x_m, y_m, z_m, yaw_rad=math.radians(yaw_deg)
            )
        ]
        if pub_map_odom:
            transforms.append(_make_static_transform(now, 'map', 'odom', 0.0, 0.0, 0.0))
        if pub_cam:
            # 임시 폴백: m0609_base 기준 좌측 베드(+y) 방향 광학 프레임
            transforms.append(
                _make_static_transform(
                    now,
                    child_frame,
                    DEFAULT_CAMERA_FRAME,
                    0.0,
                    0.10,
                    0.35,
                    roll_rad=-math.pi * 0.5,
                    pitch_rad=0.0,
                    yaw_rad=0.0,
                )
            )

        self._broadcaster = StaticTransformBroadcaster(self)
        self._broadcaster.sendTransform(transforms)
        self.get_logger().info(
            f'Static TF 발행: {parent_frame} -> {child_frame} (z={z_m:.4f} m, '
            f'총 {len(transforms)}건)'
        )

    @staticmethod
    def _load_mount_z_m(ws_path: Path) -> float:
        """robot_workspace.yaml에서 chassis_to_m0609_z_m 값을 읽는다."""
        if not ws_path.exists():
            return DEFAULT_CHASSIS_TO_M0609_Z_M
        with ws_path.open('r', encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
        ws = raw.get('m0609_workspace', {})
        return float(ws.get('chassis_to_m0609_z_m', DEFAULT_CHASSIS_TO_M0609_Z_M))


def main(args: Optional[list] = None) -> None:
    """ROS 2 노드를 실행한다."""
    rclpy.init(args=args)
    node = TfBroadcasterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
