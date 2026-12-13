"""1~10단계 통합 런치 (taewon_nav_vision + Hoteasik GetGraspPoint + munhyok HarvestStem)."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _find_repo_root() -> Path:
    """저장소 루트(cobot3) 경로를 찾는다."""
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / 'ros_ws' / 'src' / 'Hoteasik' / 'perception').is_dir():
            return parent
    return Path.home() / 'cobot3'


def _launch_setup(context, *_args, **_kwargs):
    """통합 노드 및 외부 .venv 기반 7단계 파지점 탐지 노드를 구성한다."""
    nav_share = get_package_share_directory('taewon_nav_vision')
    harvest_share = get_package_share_directory('strawberry_harvest')
    harvest_params = os.path.join(harvest_share, 'config', 'harvest_params.yaml')
    repo_root = _find_repo_root()
    detector_script = (
        repo_root / 'ros_ws' / 'src' / 'Hoteasik' / 'perception' / 'grasp_point_detector.py'
    )

    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    use_arm_scan_pose = LaunchConfiguration('use_arm_scan_pose').perform(context)
    use_patrol_node = LaunchConfiguration('use_patrol_node').perform(context)
    launch_detector = LaunchConfiguration('launch_detector').perform(context).lower() == 'true'
    detector_python = LaunchConfiguration('detector_python').perform(context)
    rgb_topic = LaunchConfiguration('rgb_topic').perform(context)
    depth_topic = LaunchConfiguration('depth_topic').perform(context)
    camera_info_topic = LaunchConfiguration('camera_info_topic').perform(context)
    min_ripeness = float(LaunchConfiguration('min_ripeness').perform(context))

    # 1. 2~5단계: Nav2 + taewon_nav_vision (base_link -> m0609_base TF 포함)
    nav_patrol = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav_share, 'launch', 'nav2_patrol.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_arm_scan_pose': use_arm_scan_pose,
            'use_patrol_node': use_patrol_node,
        }.items(),
    )

    use_sim_time_bool = (use_sim_time.lower() == 'true')

    # 2. 8~10단계: munhyok 제어 노드 (충돌 방지를 위해 단독 런치의 m0609_base->base_link TF 제외)
    robot_adapter = Node(
        package='strawberry_harvest',
        executable='robot_control_adapter',
        name='robot_control_adapter',
        output='screen',
        parameters=[harvest_params, {'use_sim_time': use_sim_time_bool}],
    )
    gripper_ctrl = Node(
        package='strawberry_harvest',
        executable='gripper_cutter_ctrl',
        name='gripper_cutter_ctrl',
        output='screen',
        parameters=[harvest_params, {'use_sim_time': use_sim_time_bool}],
    )
    motion_node = Node(
        package='strawberry_harvest',
        executable='strawberry_motion_node',
        name='strawberry_motion_node',
        output='screen',
        parameters=[harvest_params, {'use_sim_time': use_sim_time_bool}],
    )

    # 3. 통합 오케스트레이터 (1-B 다중 순차 수확 + 2-A 절단 후 주행 재개)
    coordinator = Node(
        package='strawberry_integration',
        executable='harvest_coordinator',
        name='harvest_coordinator_node',
        output='screen',
        parameters=[{'min_ripeness': min_ripeness, 'use_sim_time': use_sim_time_bool}],
    )

    actions = [nav_patrol, robot_adapter, gripper_ctrl, motion_node, coordinator]

    # 4. 7단계: Hoteasik grasp_point_detector.py (.venv Python + 토픽 매핑)
    if launch_detector:
        detector_proc = ExecuteProcess(
            cmd=[
                detector_python,
                str(detector_script),
                '--ros-args',
                '-p', f'use_sim_time:={use_sim_time}',
                '-p', f'rgb_topic:={rgb_topic}',
                '-p', f'depth_topic:={depth_topic}',
                '-p', f'camera_info_topic:={camera_info_topic}',
                '-p', 'base_frame:=m0609_base',
            ],
            output='screen',
        )
        actions.append(detector_proc)

    return actions


def generate_launch_description() -> LaunchDescription:
    """1~10단계 통합 런치 디스크립션을 생성한다."""
    default_venv_py = os.path.expanduser('~/strawberry_ml/.venv/bin/python')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_arm_scan_pose', default_value='true'),
        DeclareLaunchArgument('use_patrol_node', default_value='true'),
        DeclareLaunchArgument('launch_detector', default_value='true'),
        DeclareLaunchArgument('detector_python', default_value=default_venv_py),
        DeclareLaunchArgument('rgb_topic', default_value='/camera/color/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/depth/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/color/camera_info'),
        DeclareLaunchArgument('min_ripeness', default_value='0.5'),
        OpaqueFunction(function=_launch_setup),
    ])
