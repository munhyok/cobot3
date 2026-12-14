"""1m_test_v2_ystation.usd (0.88m 좁은 통로 + Y-스테이션 + MiR250 적재 로봇) 풀 사이클 런치 (1~12단계).

Isaac Sim 터미널에서:
    ~/isaacsim/python.sh ros_ws/src/integration/integration_v2/tools/run_full_cycle_sim.py --preset 1m_ystation
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _find_repo_root() -> Path:
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / 'ros_ws' / 'src' / 'Hoteasik' / 'perception').is_dir():
            return parent
    for cand in (Path.home() / 'cobot3', Path.home() / 'Desktop' / 'cobot3'):
        if (cand / 'ros_ws' / 'src' / 'Hoteasik' / 'perception').is_dir():
            return cand
    return Path.home() / 'cobot3'


def _default_detector_python() -> str:
    venv_py = Path.home() / 'strawberry_ml' / '.venv' / 'bin' / 'python'
    return str(venv_py) if venv_py.is_file() else 'python3'


def _setup(context, *_args, **_kwargs):
    share = get_package_share_directory('integration_v2')
    nav_share = get_package_share_directory('taewon_nav_vision')
    harvest_share = get_package_share_directory('strawberry_harvest')

    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    use_sim_time = arg('use_sim_time').lower() == 'true'
    enable_place = arg('enable_place_and_exchange').lower() == 'true'
    nav2_params = arg('nav2_params_file')
    zones_file = arg('zones_file')
    harvest_params = os.path.join(harvest_share, 'config', 'harvest_params.yaml')
    sim = {'use_sim_time': use_sim_time}

    def nav2_node(package: str, executable: str, name: str, extra: dict = None) -> Node:
        params = [nav2_params, sim]
        if extra:
            params.append(extra)
        return Node(package=package, executable=executable, name=name,
                    output='screen', parameters=params)

    actions = [
        nav2_node('nav2_map_server', 'map_server', 'map_server', {'yaml_filename': arg('map')}),
        nav2_node('nav2_controller', 'controller_server', 'controller_server'),
        nav2_node('nav2_planner', 'planner_server', 'planner_server'),
        nav2_node('nav2_behaviors', 'behavior_server', 'behavior_server'),
        nav2_node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_navigation', output='screen',
            parameters=[sim, {'autostart': True, 'node_names': [
                'map_server', 'controller_server', 'planner_server',
                'behavior_server', 'bt_navigator']}],
        ),
        Node(
            package='taewon_nav_vision', executable='tf_broadcaster', name='tf_broadcaster',
            output='screen',
            parameters=[{'workspace_yaml': os.path.join(nav_share, 'config', 'robot_workspace.yaml')}],
        ),
        Node(package='integration_v2', executable='zone_patrol', name='zone_patrol_node',
             output='screen', parameters=[sim, {'zones_file': zones_file}]),
        Node(package='integration_v2', executable='harvest_coordinator_v2',
             name='harvest_coordinator_v2', output='screen',
             parameters=[sim, {
                 'zones_file': zones_file,
                 'min_ripeness': float(arg('min_ripeness')),
                 'enable_place_and_exchange': enable_place,
             }]),
        Node(package='strawberry_harvest', executable='robot_control_adapter',
             name='robot_control_adapter', output='screen', parameters=[harvest_params, sim]),
        Node(package='strawberry_harvest', executable='gripper_cutter_ctrl',
             name='gripper_cutter_ctrl', output='screen', parameters=[harvest_params, sim]),
        Node(package='strawberry_harvest', executable='strawberry_motion_node',
             name='strawberry_motion_node', output='screen', parameters=[harvest_params, sim]),
        Node(package='integration_v2', executable='crate_manager', name='crate_manager_node',
             output='screen', parameters=[sim, {'zones_file': zones_file}]),
        Node(package='integration_v2', executable='place_controller', name='place_controller_node',
             output='screen', parameters=[sim, {'zones_file': zones_file}]),
        Node(package='integration_v2', executable='transport_exchange', name='transport_exchange_node',
             output='screen', parameters=[sim]),
    ]

    if arg('launch_detector').lower() == 'true':
        detector = _find_repo_root() / 'ros_ws' / 'src' / 'Hoteasik' / 'perception' / 'grasp_point_detector.py'
        det_env = None
        pip_cudnn = Path.home() / '.local' / 'lib' / 'python3.12' / 'site-packages' / 'nvidia' / 'cudnn' / 'lib'
        if pip_cudnn.is_dir():
            cur_ld = os.environ.get('LD_LIBRARY_PATH', '')
            det_env = {'LD_LIBRARY_PATH': f'{pip_cudnn}:{cur_ld}' if cur_ld else str(pip_cudnn)}
        actions.append(ExecuteProcess(
            cmd=[
                arg('detector_python'), str(detector), '--ros-args',
                '-p', f'use_sim_time:={str(use_sim_time).lower()}',
                '-p', 'rgb_topic:=/camera/color/image_raw',
                '-p', 'depth_topic:=/camera/depth/image_raw',
                '-p', 'camera_info_topic:=/camera/color/camera_info',
                '-p', 'base_frame:=m0609_base',
            ],
            output='screen',
            additional_env=det_env,
        ))
    return actions


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory('integration_v2')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_place_and_exchange', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'farm_v2.yaml')),
        DeclareLaunchArgument('nav2_params_file',
                              default_value=os.path.join(share, 'config', 'nav2_params_v2.yaml')),
        DeclareLaunchArgument('zones_file',
                              default_value=os.path.join(share, 'config', 'zones_1m_ystation.yaml')),
        DeclareLaunchArgument('min_ripeness', default_value='0.5'),
        DeclareLaunchArgument('launch_detector', default_value='true'),
        DeclareLaunchArgument('detector_python', default_value=_default_detector_python()),
        OpaqueFunction(function=_setup),
    ])

