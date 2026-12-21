"""객체인식 PC 용 런치: 7단계 파지점 탐지기(호태식)만 띄운다.

카메라 영상(/camera/color, /camera/depth)과 /tf 는 Isaac Sim PC 에서, 서비스 요청(/vision/get_grasp_point)은
수확 PC 의 harvest_coordinator_v2 에서 네트워크로 온다. 결과 사진은 토픽(/grasp_service_image)으로 나간다.

    ros2 launch integration_v4 perception.launch.py
"""

import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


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
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    use_sim_time = arg('use_sim_time').lower() == 'true'
    detector = _find_repo_root() / 'ros_ws' / 'src' / 'Hoteasik' / 'perception' / 'grasp_point_detector.py'
    det_env = None
    pip_cudnn = Path.home() / '.local' / 'lib' / 'python3.12' / 'site-packages' / 'nvidia' / 'cudnn' / 'lib'
    if pip_cudnn.is_dir():
        cur_ld = os.environ.get('LD_LIBRARY_PATH', '')
        det_env = {'LD_LIBRARY_PATH': f'{pip_cudnn}:{cur_ld}' if cur_ld else str(pip_cudnn)}
    return [ExecuteProcess(
        cmd=[
            arg('detector_python'), str(detector), '--ros-args',
            '-p', f'use_sim_time:={str(use_sim_time).lower()}',
            '-p', f'model_path:={arg("detector_model")}',
            '-p', 'rgb_topic:=/camera/color/image_raw',
            '-p', 'depth_topic:=/camera/depth/image_raw',
            '-p', 'camera_info_topic:=/camera/color/camera_info',
            '-p', 'base_frame:=m0609_base',
            '-p', 'period_s:=0.0',
            '-p', "service_image_file:=''",  # v4: 결과 사진은 토픽(/grasp_service_image)으로만 쓴다
            '-p', 'roi_enabled:=true',
            '-p', 'roi_x_min_ratio:=0.25',
            '-p', 'roi_x_max_ratio:=0.75',
            '-p', 'roi_y_min_ratio:=0.44',
            '-p', 'roi_y_max_ratio:=0.96',
        ],
        output='screen',
        additional_env=det_env,
    )]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('detector_python', default_value=_default_detector_python()),
        DeclareLaunchArgument('detector_model', default_value=_default_detector_model()),
        OpaqueFunction(function=_setup),
    ])
