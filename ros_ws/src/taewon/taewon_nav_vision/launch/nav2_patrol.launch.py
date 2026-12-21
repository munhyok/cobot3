"""
world1.yaml 맵 + Nav2(map_server, planner, controller, bt_navigator) + taewon_nav_vision 통합 런치.

실행: ros2 launch taewon_nav_vision nav2_patrol.launch.py
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Nav2 서버와 taewon_nav_vision 4개 노드를 함께 실행한다."""
    pkg_share = get_package_share_directory('taewon_nav_vision')
    default_map = os.path.join(pkg_share, 'maps', 'world1.yaml')
    default_nav2_params = os.path.join(pkg_share, 'config', 'nav2_params.yaml')
    default_zones = os.path.join(pkg_share, 'config', 'zones_1m_test.yaml')
    default_workspace = os.path.join(pkg_share, 'config', 'robot_workspace.yaml')
    default_waypoints = os.path.join(pkg_share, 'config', 'nav_waypoints.yaml')
    default_rviz = os.path.join(pkg_share, 'rviz', 'nav2_patrol.rviz')

    map_arg = DeclareLaunchArgument('map', default_value=default_map)
    zones_arg = DeclareLaunchArgument('zones_yaml', default_value=default_zones)
    waypoints_arg = DeclareLaunchArgument('waypoints_yaml', default_value=default_waypoints)
    params_arg = DeclareLaunchArgument('nav2_params_file', default_value=default_nav2_params)
    use_sim_time_arg = DeclareLaunchArgument('use_sim_time', default_value='false')
    use_arm_arg = DeclareLaunchArgument('use_arm_scan_pose', default_value='true')
    use_patrol_arg = DeclareLaunchArgument('use_patrol_node', default_value='true')
    use_rviz_arg = DeclareLaunchArgument('use_rviz', default_value='false')

    lifecycle_nodes = [
        'map_server',
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
    ]

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            LaunchConfiguration('nav2_params_file'),
            {
                'yaml_filename': LaunchConfiguration('map'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            },
        ],
    )

    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        output='screen',
        parameters=[
            LaunchConfiguration('nav2_params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        output='screen',
        parameters=[
            LaunchConfiguration('nav2_params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        output='screen',
        parameters=[
            LaunchConfiguration('nav2_params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        output='screen',
        parameters=[
            LaunchConfiguration('nav2_params_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
            {'autostart': True},
            {'node_names': lifecycle_nodes},
        ],
    )

    tf_broadcaster = Node(
        package='taewon_nav_vision',
        executable='tf_broadcaster',
        name='tf_broadcaster',
        output='screen',
        parameters=[{'workspace_yaml': default_workspace}],
    )

    zone_bridge = Node(
        package='taewon_nav_vision',
        executable='zone_camera_bridge',
        name='zone_camera_bridge',
        output='screen',
        parameters=[{
            'zones_yaml': LaunchConfiguration('zones_yaml'),
            'use_arm_scan_pose': LaunchConfiguration('use_arm_scan_pose'),
        }],
    )

    detector = Node(
        package='taewon_nav_vision',
        executable='strawberry_detector_node',
        name='strawberry_detector_node',
        output='screen',
        parameters=[{'workspace_yaml': default_workspace}],
    )

    patrol = Node(
        package='taewon_nav_vision',
        executable='nav2_patrol_node',
        name='nav2_patrol_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_patrol_node')),
        parameters=[{
            'use_nav2_action': True,
            'waypoints_yaml': LaunchConfiguration('waypoints_yaml'),
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', default_rviz],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription([
        map_arg,
        zones_arg,
        waypoints_arg,
        params_arg,
        use_sim_time_arg,
        use_arm_arg,
        use_patrol_arg,
        use_rviz_arg,
        map_server,
        controller_server,
        planner_server,
        behavior_server,
        bt_navigator,
        lifecycle_manager,
        tf_broadcaster,
        zone_bridge,
        detector,
        patrol,
        rviz,
    ])
