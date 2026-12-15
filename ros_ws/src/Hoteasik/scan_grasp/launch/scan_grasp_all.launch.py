"""scan_grasp v1·v2 통합 launch: version 인자로 파지점 서버를 고르고, rqt 이미지 창도 함께 띄운다.

노드 3개 (촬영·탐지·파지점 서버) 는 scan_grasp/.venv 의 python 으로 띄운다.
version:=v1 → grasp_point_server.py, version:=v2 → grasp_point_server_v2.py (나머지 노드는 같다).
image_saver 가 탐지·파지 이미지를 트리거마다 PNG 로 저장한다 (기본 scan_grasp/images/<시작 시각>/).
rqt:=true 이면 rqt_image_view 창 2개 (/detect_service_image, /grasp_service_image) 도 띄운다 (기본 끔).
*_service_image 는 트리거마다 한 번만 발행되므로 창이 트리거보다 먼저 떠 있어야 보인다.

scan_grasp.launch.py·scan_grasp_v2.launch.py 와 동시에 띄우지 않는다 (노드·서비스 이름이 같다).
Isaac Sim 은 이 launch 에 들어 있지 않다 — 다른 터미널에서 따로 띄운다 (README "실행" 참고).

실행 ("준비" 를 마친 터미널, scan_grasp 폴더에서):
    ros2 launch launch/scan_grasp_all.launch.py                  # v2 + 이미지 저장
    ros2 launch launch/scan_grasp_all.launch.py version:=v1
    ros2 launch launch/scan_grasp_all.launch.py rqt:=true save_dir:=/tmp/sg_images
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration

PKG_DIR = Path(__file__).resolve().parents[1]        # scan_grasp/
PYTHON = str(PKG_DIR / '.venv' / 'bin' / 'python')
DEFAULT_SAVE_DIR = str(PKG_DIR / 'images')

GRASP_SERVERS = {'v1': 'grasp_point_server.py', 'v2': 'grasp_point_server_v2.py'}
RQT_TOPICS = {'rqt_detect': '/detect_service_image', 'rqt_grasp': '/grasp_service_image'}


def node(script, params, condition=None):
    """`.venv/bin/python <script> --ros-args -p k:=v ...` 를 scan_grasp 폴더에서 실행한다."""
    cmd = [PYTHON, script, '--ros-args']
    for key, value in params.items():
        cmd += ['-p', [key, ':=', value]]
    return ExecuteProcess(cmd=cmd, cwd=str(PKG_DIR), name=Path(script).stem, output='screen',
                          condition=condition)


def rqt_window(name, topic, use_sim_time):
    """rqt_image_view 창 하나 (시스템 ROS). 창마다 노드 이름을 달리한다."""
    return ExecuteProcess(
        cmd=['ros2', 'run', 'rqt_image_view', 'rqt_image_view', topic,
             '--ros-args', '-r', f'__node:={name}', '-p', ['use_sim_time:=', use_sim_time]],
        name=name, output='screen', condition=IfCondition(LaunchConfiguration('rqt')))


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    rgb_topic = LaunchConfiguration('rgb_topic')         # 두 노드가 같은 카메라를 보도록 하나로
    grasp_params = {'use_sim_time': use_sim_time,
                    'trigger_topic': LaunchConfiguration('trigger_topic'),
                    'min_ripeness': LaunchConfiguration('min_ripeness'),
                    'push_enabled': LaunchConfiguration('push_enabled')}
    return LaunchDescription([
        DeclareLaunchArgument('version', default_value='v2', choices=list(GRASP_SERVERS),
                              description='파지점 서버: v1 (꼭지·줄기 점 가운데) | v2 (꼭지에서 고정 거리)'),
        DeclareLaunchArgument('save_dir', default_value=DEFAULT_SAVE_DIR,
                              description='image_saver 저장 폴더 (그 아래 실행마다 시작 시각 폴더)'),
        DeclareLaunchArgument('rqt', default_value='false',
                              description='rqt_image_view 창 (탐지·파지점 이미지) 을 같이 띄울지'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Isaac Sim /clock 사용 (실기는 false)'),
        DeclareLaunchArgument('stream_hz', default_value='0.0',
                              description='detect_objects 연속 탐지 주기 (Hz), 0 = 끔'),
        DeclareLaunchArgument('min_ripeness', default_value='0.8',
                              description='grasp_point_server 숙도 기준'),
        DeclareLaunchArgument('push_enabled', default_value='false',
                              description='grasp_point_server 결과를 받는 쪽 서비스로 보낼지'),
        DeclareLaunchArgument('rgb_topic', default_value='rgb',
                              description='capture_synced·detect_objects 가 같이 쓰는 RGB 토픽'),
        DeclareLaunchArgument('depth_topic', default_value='depth',
                              description='capture_synced depth 토픽'),
        DeclareLaunchArgument('camera_info_topic', default_value='camera_info',
                              description='capture_synced camera_info 토픽'),
        DeclareLaunchArgument('trigger_topic', default_value='arm/scan_pose_reached',
                              description='grasp_point_server 이동 완료 토픽 (std_msgs/Bool)'),

        node('capture_synced.py', {'use_sim_time': use_sim_time,
                                   'rgb_topic': rgb_topic,
                                   'depth_topic': LaunchConfiguration('depth_topic'),
                                   'camera_info_topic': LaunchConfiguration('camera_info_topic')}),
        node('detect_objects.py', {'use_sim_time': use_sim_time,
                                   'rgb_topic': rgb_topic,
                                   'stream_hz': LaunchConfiguration('stream_hz')}),
        *[node(script, grasp_params, IfCondition(EqualsSubstitution(LaunchConfiguration('version'), version)))
          for version, script in GRASP_SERVERS.items()],
        node('image_saver.py', {'use_sim_time': use_sim_time,
                                'save_dir': LaunchConfiguration('save_dir')}),
        *[rqt_window(name, topic, use_sim_time) for name, topic in RQT_TOPICS.items()],
    ])
