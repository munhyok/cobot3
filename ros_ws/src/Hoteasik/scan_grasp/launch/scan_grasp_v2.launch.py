"""scan_grasp v2: scan_grasp.launch.py 의 복사본. 파지점 서버만 grasp_point_server_v2.py
(꼭지에서 줄기 점 방향 고정 거리) 로 띄운다. v1 launch 와 동시에 띄우지 않는다 (노드·서비스 이름이 같다).

Isaac Sim 은 이 launch 에 들어 있지 않다 — 다른 터미널에서 따로 띄운다 (README "실행" 참고).

실행 ("준비" 를 마친 터미널, scan_grasp 폴더에서):
    ros2 launch launch/scan_grasp_v2.launch.py
    ros2 launch launch/scan_grasp_v2.launch.py stream_hz:=2.0 min_ripeness:=0.6
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration

PKG_DIR = Path(__file__).resolve().parents[1]        # scan_grasp/
PYTHON = str(PKG_DIR / '.venv' / 'bin' / 'python')


def node(script, params):
    """`.venv/bin/python <script> --ros-args -p k:=v ...` 를 scan_grasp 폴더에서 실행한다."""
    cmd = [PYTHON, script, '--ros-args']
    for key, value in params.items():
        cmd += ['-p', [key, ':=', value]]
    return ExecuteProcess(cmd=cmd, cwd=str(PKG_DIR), name=Path(script).stem, output='screen')


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    rgb_topic = LaunchConfiguration('rgb_topic')         # 두 노드가 같은 카메라를 보도록 하나로
    return LaunchDescription([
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
        node('grasp_point_server_v2.py', {'use_sim_time': use_sim_time,
                                       'trigger_topic': LaunchConfiguration('trigger_topic'),
                                       'min_ripeness': LaunchConfiguration('min_ripeness'),
                                       'push_enabled': LaunchConfiguration('push_enabled')}),
    ])
