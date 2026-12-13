"""All-in-one ROS 2 launch file for Isaac Sim + Hoteasik YOLO-Pose + munhyok Step 1 harvest test.

Usage:
  ros2 launch strawberry_harvest full_ai_harvest_test.launch.py
  ros2 launch strawberry_harvest full_ai_harvest_test.launch.py cluster:=true
  ros2 launch strawberry_harvest full_ai_harvest_test.launch.py detector_python:=$HOME/strawberry_ml/.venv/bin/python
  ros2 launch strawberry_harvest full_ai_harvest_test.launch.py auto_run:=true auto_run_delay:=25.0
"""

from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _find_repo_root() -> Path:
    # Works both from source tree and colcon install/share/strawberry_harvest/launch
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "ros_ws" / "src" / "munhyok" / "harvest_test").is_dir():
            return parent
    return Path("/home/ubuntu/cobot3")


def _launch_setup(context, *_args, **_kwargs):
    pkg_share = get_package_share_directory("strawberry_harvest")
    params_file = os.path.join(pkg_share, "config", "harvest_params.yaml")
    repo_root = _find_repo_root()

    launch_isaac = LaunchConfiguration("launch_isaac").perform(context).lower() == "true"
    plant_variant = LaunchConfiguration("plant_variant").perform(context)
    use_cluster = LaunchConfiguration("cluster").perform(context).lower() == "true"
    launch_detector = LaunchConfiguration("launch_detector").perform(context).lower() == "true"
    detector_python = LaunchConfiguration("detector_python").perform(context)
    detector_cpu = LaunchConfiguration("detector_cpu").perform(context).lower() == "true"
    auto_run = LaunchConfiguration("auto_run").perform(context).lower() == "true"
    auto_run_delay = float(LaunchConfiguration("auto_run_delay").perform(context))

    actions = [
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp"),
        # 1. Static TF: m0609_base -> base_link (identity, connects to Isaac Sim's dynamic base_link -> sim_camera)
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
        # 2. Step 1 harvest control nodes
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

    # 3. Isaac Sim (prismatic_nipper + dynamic_split + Hoteasik world/variants clustered plant + D455 camera/TF)
    if launch_isaac:
        isaac_script = str(repo_root / "ros_ws" / "src" / "munhyok" / "harvest_test" / "run_ros2_test.sh")
        isaac_cmd = [
            "bash",
            isaac_script,
            "--sponge", "prismatic_nipper",
            "--cut-mode", "dynamic_split",
            "--enable-camera",
            "--ros2-manual",
        ]
        if plant_variant:
            isaac_cmd.extend(["--plant-variant", plant_variant])
        else:
            isaac_cmd.append("--realistic-berry")
            if use_cluster:
                isaac_cmd.append("--cluster")
        actions.append(
            ExecuteProcess(
                cmd=isaac_cmd,
                name="isaac_sim_harvest_test",
                output="screen",
            )
        )

    # 4. Hoteasik YOLO-Pose grasp point detector server (/vision/get_grasp_point)
    if launch_detector:
        detector_script = str(
            repo_root / "ros_ws" / "src" / "Hoteasik" / "perception" / "grasp_point_detector.py"
        )
        detector_env: dict[str, str] = {}
        pip_cudnn = Path.home() / ".local" / "lib" / "python3.12" / "site-packages" / "nvidia" / "cudnn" / "lib"
        if pip_cudnn.is_dir():
            cur_ld = os.environ.get("LD_LIBRARY_PATH", "")
            detector_env["LD_LIBRARY_PATH"] = f"{pip_cudnn}:{cur_ld}" if cur_ld else str(pip_cudnn)
        if detector_cpu:
            detector_env["CUDA_VISIBLE_DEVICES"] = ""
        actions.append(
            ExecuteProcess(
                cmd=[detector_python, detector_script, "--ros-args", "-p", "use_sim_time:=true"],
                name="grasp_point_detector",
                output="screen",
                additional_env=detector_env or None,
            )
        )

    # 5. Optional delayed auto-run of Scan Pose -> GetGraspPoint -> HarvestStem
    if auto_run:
        actions.append(
            TimerAction(
                period=auto_run_delay,
                actions=[
                    Node(
                        package="strawberry_harvest",
                        executable="mock_harvest_runner",
                        name="mock_harvest_runner",
                        output="screen",
                        parameters=[{"use_sim_time": True}],
                    )
                ],
            )
        )

    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("launch_isaac", default_value="true"),
            DeclareLaunchArgument("plant_variant", default_value="v1/strawberry_plant_s11_t2_00.usd"),
            DeclareLaunchArgument("cluster", default_value="false"),
            DeclareLaunchArgument("launch_detector", default_value="true"),
            DeclareLaunchArgument("detector_python", default_value="python3"),
            DeclareLaunchArgument("detector_cpu", default_value="false"),
            DeclareLaunchArgument("auto_run", default_value="false"),
            DeclareLaunchArgument("auto_run_delay", default_value="25.0"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
