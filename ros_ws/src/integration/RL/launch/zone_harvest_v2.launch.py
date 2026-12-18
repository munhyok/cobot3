"""1m_test_v2 맵 구역 정지 수확 런치.

Nav2(farm_v2 지도) + 구역 순회(zone_patrol) + 코디네이터 v2 + 문혁 8~10단계 노드
+ 호태식 7단계 파지점 탐지기(.venv). 4단계 원거리 탐지·zone_camera_bridge는 쓰지 않는다.

Isaac Sim에서는 tools/run_cut_sim.py 로 world/1m_test_integration_v2.usda 를 연다.

v2: 시작 시 팔을 카메라-위 Home으로 옮긴 뒤 순회, 정지 후 미세 정렬, Nav2 허용오차 축소
(config/nav2_params_v2.yaml), 자르는 순서 이미지:
    ros2 run rqt_image_view rqt_image_view /zone/harvest_order_image
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def _find_repo_root() -> Path:
    """저장소 루트(cobot3)를 찾는다."""
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / 'ros_ws' / 'src' / 'Hoteasik' / 'perception').is_dir():
            return parent
    for cand in (Path.home() / 'cobot3', Path.home() / 'Desktop' / 'cobot3'):
        if (cand / 'ros_ws' / 'src' / 'Hoteasik' / 'perception').is_dir():
            return cand
    return Path.home() / 'cobot3'


def _default_detector_python() -> str:
    """호태식 .venv가 있으면 우선 사용하고, 없으면 시스템 python3로 자동 폴백한다."""
    venv_py = Path.home() / 'strawberry_ml' / '.venv' / 'bin' / 'python'
    return str(venv_py) if venv_py.is_file() else 'python3'


def _setup(context, *_args, **_kwargs):
    share = get_package_share_directory('integration_rl')
    nav_share = get_package_share_directory('taewon_nav_vision')
    harvest_share = get_package_share_directory('strawberry_harvest')

    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    use_sim_time = arg('use_sim_time').lower() == 'true'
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
        nav2_node('nav2_map_server', 'map_server', 'map_server',
                  {'yaml_filename': arg('map')}),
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
        # base_link -> m0609_base (태원 노드 재사용, 값은 robot_workspace.yaml)
        Node(
            package='taewon_nav_vision', executable='tf_broadcaster', name='tf_broadcaster',
            output='screen',
            parameters=[{'workspace_yaml': os.path.join(nav_share, 'config', 'robot_workspace.yaml')}],
        ),
        Node(package='integration_rl', executable='zone_patrol', name='zone_patrol_node',
             output='screen', parameters=[sim, {'zones_file': zones_file}]),
        Node(package='integration_rl', executable='harvest_coordinator_v2',
             name='harvest_coordinator_v2', output='screen',
             parameters=[sim, {'zones_file': zones_file,
                               'min_ripeness': float(arg('min_ripeness'))}]),
        Node(package='strawberry_harvest', executable='robot_control_adapter',
             name='robot_control_adapter', output='screen', parameters=[harvest_params, sim]),
        Node(package='strawberry_harvest', executable='gripper_cutter_ctrl',
             name='gripper_cutter_ctrl', output='screen', parameters=[harvest_params, sim]),
        # 접근 구간만 RL (integration_rl.rl_motion_node). 노드 이름은 원본과 같게
        Node(package='integration_rl', executable='rl_motion_node',
             name='strawberry_motion_node', output='screen',
             parameters=[harvest_params, sim, {'rl_enabled': arg('rl_enabled').lower() == 'true', 'rl_model_path': arg('rl_model_path'), 'rl_unripe_threshold': float(arg('min_ripeness')), 'rl_final_mode': arg('rl_final_mode'), 'rl_approach_tol_m': float(arg('rl_approach_tol_m'))}]),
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
    """구역 정지 수확 런치 디스크립션."""
    share = get_package_share_directory('integration_rl')
    nav_share = get_package_share_directory('taewon_nav_vision')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'farm_v2.yaml')),
        DeclareLaunchArgument('nav2_params_file',
                              default_value=os.path.join(share, 'config', 'nav2_params_v2.yaml')),
        DeclareLaunchArgument('zones_file',
                              default_value=os.path.join(share, 'config', 'zones_v2.yaml')),
        DeclareLaunchArgument('rl_enabled', default_value='true'),
        DeclareLaunchArgument('rl_model_path', default_value=''),  # 비면 ros_ws/src/RL/RL_integration/ → 없으면 패키지 share/models/
        # 지금 모델(허용치 2.5 cm) = rule_line / 0.025. B 모델(허용치 축소 재학습) = none / 학습 허용치(예 0.012)
        DeclareLaunchArgument('rl_final_mode', default_value='rule_line'),
        DeclareLaunchArgument('rl_approach_tol_m', default_value='0.025'),
        DeclareLaunchArgument('min_ripeness', default_value='0.5'),
        DeclareLaunchArgument('launch_detector', default_value='true'),
        DeclareLaunchArgument('detector_python', default_value=_default_detector_python()),
        OpaqueFunction(function=_setup),
    ])
