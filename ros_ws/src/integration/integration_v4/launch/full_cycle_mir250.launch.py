"""한 대의 PC 에서 ROS 쪽을 모두 띄우는 런치: harvest.launch.py + perception.launch.py.

PC 를 나눠 띄울 때는 이 파일 대신 수확 PC 에서 harvest.launch.py, 객체인식 PC 에서 perception.launch.py 를 쓴다.
Isaac Sim 터미널에서 `tools/run_full_cycle_sim.py` 를 먼저 실행한다. 런치 인자는 두 파일의 것을 그대로 받는다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    launch_dir = os.path.join(get_package_share_directory('integration_v4'), 'launch')

    def include(name: str, **kwargs) -> IncludeLaunchDescription:
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)), **kwargs)

    return LaunchDescription([
        DeclareLaunchArgument('launch_detector', default_value='true'),
        include('harvest.launch.py'),
        include('perception.launch.py', condition=IfCondition(LaunchConfiguration('launch_detector'))),
    ])
