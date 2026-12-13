import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("strawberry_harvest")
    params_file = os.path.join(pkg_share, "config", "harvest_params.yaml")

    return LaunchDescription(
        [
            Node(
                package="strawberry_harvest",
                executable="robot_control_adapter",
                name="robot_control_adapter",
                output="screen",
                parameters=[params_file],
            ),
            Node(
                package="strawberry_harvest",
                executable="gripper_cutter_ctrl",
                name="gripper_cutter_ctrl",
                output="screen",
                parameters=[params_file],
            ),
            Node(
                package="strawberry_harvest",
                executable="strawberry_motion_node",
                name="strawberry_motion_node",
                output="screen",
                parameters=[params_file],
            ),
            Node(
                package="strawberry_harvest",
                executable="mock_grasp_point_server",
                name="mock_grasp_point_server",
                output="screen",
                parameters=[params_file],
            ),
        ]
    )
