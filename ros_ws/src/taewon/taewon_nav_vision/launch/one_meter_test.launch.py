"""
1m 단일 구역 테스트(주행 -> 구역 저속 -> 1차 원거리 탐지 -> 정지 -> /robot/world_pose) 런치 파일.

실행: ros2 launch taewon_nav_vision one_meter_test.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """1m 테스트용 3개 ROS 2 노드를 실행하는 LaunchDescription을 생성한다."""
    pkg_share = get_package_share_directory('taewon_nav_vision')
    default_zones = os.path.join(pkg_share, 'config', 'zones_1m_test.yaml')
    default_workspace = os.path.join(pkg_share, 'config', 'robot_workspace.yaml')

    zones_arg = DeclareLaunchArgument('zones_yaml', default_value=default_zones)
    workspace_arg = DeclareLaunchArgument('workspace_yaml', default_value=default_workspace)
    goal_x_arg = DeclareLaunchArgument('goal_x_m', default_value='1.0')
    color_topic_arg = DeclareLaunchArgument(
        'color_topic', default_value='camera/color/image_raw'
    )
    depth_topic_arg = DeclareLaunchArgument(
        'depth_topic', default_value='camera/depth/image_raw'
    )

    zone_bridge_node = Node(
        package='taewon_nav_vision',
        executable='zone_camera_bridge',
        name='zone_camera_bridge',
        output='screen',
        parameters=[{'zones_yaml': LaunchConfiguration('zones_yaml')}],
        remappings=[
            ('camera/color/image_raw', LaunchConfiguration('color_topic')),
            ('camera/depth/image_raw', LaunchConfiguration('depth_topic')),
        ],
    )

    detector_node = Node(
        package='taewon_nav_vision',
        executable='strawberry_detector_node',
        name='strawberry_detector_node',
        output='screen',
        parameters=[{'workspace_yaml': LaunchConfiguration('workspace_yaml')}],
        remappings=[
            ('camera/color/image_raw', LaunchConfiguration('color_topic')),
            ('camera/depth/image_raw', LaunchConfiguration('depth_topic')),
        ],
    )

    patrol_node = Node(
        package='taewon_nav_vision',
        executable='nav2_patrol_node',
        name='nav2_patrol_node',
        output='screen',
        parameters=[{'goal_x_m': LaunchConfiguration('goal_x_m')}],
    )

    return LaunchDescription([
        zones_arg,
        workspace_arg,
        goal_x_arg,
        color_topic_arg,
        depth_topic_arg,
        zone_bridge_node,
        detector_node,
        patrol_node,
    ])
