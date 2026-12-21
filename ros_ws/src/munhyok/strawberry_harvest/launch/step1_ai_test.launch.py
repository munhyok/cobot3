import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory("strawberry_harvest")
    params_file = os.path.join(pkg_share, "config", "harvest_params.yaml")

    return LaunchDescription(
        [
            # Bridge m0609_base -> base_link (identity) so Isaac Sim's dynamic base_link -> sim_camera
            # TF resolves m0609_base -> sim_camera for Hoteasik's grasp_point_detector.py
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                name="m0609_base_to_base_link_tf",
                arguments=[
                    "--x", "0", "--y", "0", "--z", "0",
                    "--qx", "0", "--qy", "0", "--qz", "0", "--qw", "1",
                    "--frame-id", "m0609_base",
                    "--child-frame-id", "base_link",
                ],
                output="screen",
            ),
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
        ]
    )
