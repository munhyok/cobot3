"""MiR250 4베드 1.30m 통로 + 수확 + 상자 적재 + Y-스테이션 상자 교환 풀 사이클 런치 (1~12단계).

Isaac Sim 터미널에서 `tools/run_full_cycle_sim.py`로 `world/longbed_mir250_integration.usda`를 연 뒤 실행합니다.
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


def _default_detector_model() -> str:
    models_dir = _find_repo_root() / 'ros_ws' / 'src' / 'Hoteasik' / 'models'
    return str(models_dir / 'best.pt')


def _setup(context, *_args, **_kwargs):
    share = get_package_share_directory('integration_rl')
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
        # 1~5단계: Nav2 (4베드 1.30m 지도) + 구역 순회 + TF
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
        Node(package='integration_rl', executable='zone_patrol', name='zone_patrol_node',
             output='screen', parameters=[sim, {'zones_file': zones_file}]),
        # 통합 오케스트레이터 (1개씩 수확 -> 적재 -> 교환 -> 재촬영)
        Node(package='integration_rl', executable='harvest_coordinator_v2',
             name='harvest_coordinator_v2', output='screen',
             parameters=[sim, {
                 'zones_file': zones_file,
                 'min_ripeness': float(arg('min_ripeness')),
                 'enable_place_and_exchange': enable_place,
             }]),
        # 8~10단계: 수확·파지·절단 (문혁)
        Node(package='strawberry_harvest', executable='robot_control_adapter',
             name='robot_control_adapter', output='screen', parameters=[harvest_params, sim]),
        Node(package='strawberry_harvest', executable='gripper_cutter_ctrl',
             name='gripper_cutter_ctrl', output='screen', parameters=[harvest_params, sim]),
        # 접근 구간만 RL (integration_rl.rl_motion_node). 노드 이름은 harvest_params.yaml 규칙 설정을 받으려고 원본과 같게
        Node(package='integration_rl', executable='rl_motion_node',
             name='strawberry_motion_node', output='screen', parameters=[harvest_params, sim, {'rl_enabled': arg('rl_enabled').lower() == 'true', 'rl_model_path': arg('rl_model_path'), 'rl_unripe_threshold': float(arg('min_ripeness')), 'rl_final_mode': arg('rl_final_mode'), 'rl_approach_tol_m': float(arg('rl_approach_tol_m'))}]),
        # 11~12단계: 상자 슬롯 관리 + 적재 제어 + Y-스테이션 교환 브리지
        Node(package='integration_rl', executable='crate_manager', name='crate_manager_node',
             output='screen', parameters=[sim, {'zones_file': zones_file}]),
        Node(package='integration_rl', executable='place_controller', name='place_controller_node',
             output='screen', parameters=[sim, {'zones_file': zones_file}]),
        Node(package='integration_rl', executable='transport_exchange', name='transport_exchange_node',
             output='screen', parameters=[sim]),
    ]

    # 중앙 MongoDB(FastAPI DB Gateway) 비동기 연동 로거 (백엔드 미기동 시에도 시뮬 영향 없음)
    if arg('enable_db_logger').lower() == 'true':
        actions.append(Node(
            package='integration_rl', executable='db_logger', name='db_logger_node',
            output='screen',
            parameters=[sim, {
                'backend_url': arg('backend_url'),
                'world_file': 'final_test_v3.usd',
            }],
        ))

    # 7단계: 파지점 탐지 (호태식, PC 독립 자동 환경 설정)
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
                '-p', f'model_path:={arg("detector_model")}',
                '-p', 'rgb_topic:=/camera/color/image_raw',
                '-p', 'depth_topic:=/camera/depth/image_raw',
                '-p', 'camera_info_topic:=/camera/color/camera_info',
                '-p', 'base_frame:=m0609_base',
                '-p', 'period_s:=0.0',
                '-p', 'service_image_file:=/tmp/grasp_service_latest.png',
                '-p', 'roi_enabled:=true',
                '-p', 'roi_x_min_ratio:=0.25',
                '-p', 'roi_x_max_ratio:=0.75',
                '-p', 'roi_y_min_ratio:=0.44',
                '-p', 'roi_y_max_ratio:=0.96',
            ],
            output='screen',
            additional_env=det_env,
        ))
    return actions


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory('integration_rl')
    nav_share = get_package_share_directory('taewon_nav_vision')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_place_and_exchange', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(nav_share, 'maps', 'house_4bed_130cm.yaml')),
        DeclareLaunchArgument('nav2_params_file',
                              default_value=os.path.join(share, 'config', 'nav2_params_v2.yaml')),
        DeclareLaunchArgument('zones_file',
                              default_value=os.path.join(share, 'config', 'zones_mir250_4bed.yaml')),
        DeclareLaunchArgument('rl_enabled', default_value='true'),     # false = 원본 규칙 기반 접근 (비교용)
        DeclareLaunchArgument('rl_model_path', default_value=''),  # 비면 ros_ws/src/RL/RL_integration/ → 없으면 패키지 share/models/
        # 지금 모델(허용치 2.5 cm) = rule_line / 0.025. B 모델(허용치 축소 재학습) = none / 학습 허용치(예 0.012)
        DeclareLaunchArgument('rl_final_mode', default_value='rule_line'),
        DeclareLaunchArgument('rl_approach_tol_m', default_value='0.025'),
        DeclareLaunchArgument('min_ripeness', default_value='0.7'),  # 7단계 모델 기준: 0.8=c80+(내수), 0.7=c70+(수출)
        DeclareLaunchArgument('launch_detector', default_value='true'),
        DeclareLaunchArgument('detector_python', default_value=_default_detector_python()),
        DeclareLaunchArgument('detector_model', default_value=_default_detector_model()),
        DeclareLaunchArgument('enable_db_logger', default_value='true'),
        DeclareLaunchArgument('backend_url', default_value='http://localhost:8000/api/v1'),
        OpaqueFunction(function=_setup),
    ])
