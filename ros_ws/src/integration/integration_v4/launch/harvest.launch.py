"""수확+적재 PC 용 런치: 탐지기를 뺀 ROS 노드 전부 (1~12단계).

Nav2 + 구역 순회 + 수확 코디네이터 + 수확·파지·절단 + 상자 슬롯·적재·교환 + DB 로거.
탐지기는 객체인식 PC 의 perception.launch.py, Isaac Sim 은 tools/run_full_cycle_sim.py, 백엔드는 uvicorn 으로 띄운다.

    ros2 launch integration_v4 harvest.launch.py backend_url:=http://<백엔드 PC IP>:8000/api/v1
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _setup(context, *_args, **_kwargs):
    share = get_package_share_directory('integration_v4')
    nav_share = get_package_share_directory('taewon_nav_vision')
    harvest_share = get_package_share_directory('strawberry_harvest')

    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    use_sim_time = arg('use_sim_time').lower() == 'true'
    enable_place = arg('enable_place_and_exchange').lower() == 'true'
    # nav2 설정 파일 안의 use_sim_time (costmap 포함) 을 런치 인자 값으로 전부 맞춘다.
    nav2_params = RewrittenYaml(
        source_file=arg('nav2_params_file'),
        param_rewrites={'use_sim_time': str(use_sim_time).lower()},
        convert_types=True)
    zones_file = arg('zones_file')
    harvest_params = os.path.join(harvest_share, 'config', 'harvest_params.yaml')
    sim = {'use_sim_time': use_sim_time}
    # 시뮬레이션 시간일 때만 얹는 튜닝값 (속도·동작 시간). 뒤에 온 값이 이기므로 원본 설정은 그대로 둔다.
    tuning = [arg('sim_time_tuning_file')] if use_sim_time else []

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
        Node(package='integration_v4', executable='zone_patrol', name='zone_patrol_node',
             output='screen', parameters=[sim, {'zones_file': zones_file}]),
        # 통합 오케스트레이터 (1개씩 수확 -> 적재 -> 교환 -> 재촬영)
        Node(package='integration_v4', executable='harvest_coordinator_v2',
             name='harvest_coordinator_v2', output='screen',
             parameters=[sim, {
                 'zones_file': zones_file,
                 'min_ripeness': float(arg('min_ripeness')),
                 'min_confidence': float(arg('min_confidence')),
                 'enable_place_and_exchange': enable_place,
             }, *tuning]),
        # 8~10단계: 수확·파지·절단 (문혁)
        Node(package='strawberry_harvest', executable='robot_control_adapter',
             name='robot_control_adapter', output='screen', parameters=[harvest_params, sim]),
        Node(package='strawberry_harvest', executable='gripper_cutter_ctrl',
             name='gripper_cutter_ctrl', output='screen', parameters=[harvest_params, sim, *tuning]),
        Node(package='strawberry_harvest', executable='strawberry_motion_node',
             name='strawberry_motion_node', output='screen', parameters=[harvest_params, sim, *tuning]),
        # 11~12단계: 상자 슬롯 관리 + 적재 제어 + Y-스테이션 교환 브리지
        Node(package='integration_v4', executable='crate_manager', name='crate_manager_node',
             output='screen', parameters=[sim, {'zones_file': zones_file}]),
        # place_method:=3x3 (기본) → place_controller_node, 3x5 → strawberry_crate/strawberry_place 의 3 × 5 높이맵 방식.
        # 노드 이름이 같아서 sim_time_tuning.yaml 의 place_controller_node 값이 두 방식 모두에 적용된다.
        Node(package='integration_v4',
             executable='place_controller_3x5' if arg('place_method') == '3x5' else 'place_controller',
             name='place_controller_node', output='screen',
             parameters=[sim, {'zones_file': zones_file}, *tuning]),
        Node(package='integration_v4', executable='transport_exchange', name='transport_exchange_node',
             output='screen', parameters=[sim]),
    ]

    # 중앙 MongoDB(FastAPI DB Gateway) 비동기 연동 로거 (백엔드 미기동 시에도 시뮬 영향 없음)
    if arg('enable_db_logger').lower() == 'true':
        actions.append(Node(
            package='integration_v4', executable='db_logger', name='db_logger_node',
            output='screen',
            parameters=[sim, {
                'backend_url': arg('backend_url'),
                'world_file': 'final_test_v3.usd',
            }],
        ))

    return actions


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory('integration_v4')
    nav_share = get_package_share_directory('taewon_nav_vision')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('enable_place_and_exchange', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(nav_share, 'maps', 'house_4bed_130cm.yaml')),
        DeclareLaunchArgument('nav2_params_file',
                              default_value=os.path.join(share, 'config', 'nav2_params_v2.yaml')),
        DeclareLaunchArgument('place_method', default_value='3x3'),  # 3x3 = 기존(기본), 3x5 = 높이맵 15구역
        DeclareLaunchArgument('sim_time_tuning_file',
                              default_value=os.path.join(share, 'config', 'sim_time_tuning.yaml')),
        DeclareLaunchArgument('zones_file',
                              default_value=os.path.join(share, 'config', 'zones_mir250_4bed.yaml')),
        DeclareLaunchArgument('min_ripeness', default_value='0.7'),  # 7단계 모델 기준: 0.8=c80+(내수), 0.7=c70+(수출)
        DeclareLaunchArgument('min_confidence', default_value='0.70'),
        DeclareLaunchArgument('enable_db_logger', default_value='true'),
        DeclareLaunchArgument('backend_url', default_value='http://localhost:8000/api/v1'),
        OpaqueFunction(function=_setup),
    ])
