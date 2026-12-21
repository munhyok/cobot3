"""상자 카메라 전체: MiR A·B 각각 crate_robot.launch.py + 수확 로봇 쪽 crate_pose_provider 하나
+ 구역 예약 장부 zone_manager 하나 (/farm/reserve_slot, v3 slot_manager 대신 임시) (설계 4.2).

    ros2 launch strawberry_crate crate_system.launch.py                          # Isaac
    ros2 launch strawberry_crate crate_system.launch.py fake_camera:=true        # Isaac 없이 (정답 위치가 없어 상자 위치는 TF_INVALID)
    ros2 launch strawberry_crate crate_system.launch.py pose_source:=ground_truth_noisy noise_k:=5.0
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

PACKAGE = "strawberry_crate"
ARGS = {
    "sim": ("true", "Isaac이면 true"),
    "fake_camera": ("false", "true면 Isaac 대신 가짜 카메라"),
    "noise_k": ("3.0", "깊이 노이즈 배수 k"),
    "require_status": ("true", "mir_stopped·crate_locked 토픽을 기다릴지"),
    "camera_ns": ("/camera", "손목 카메라 토픽 앞부분 (fake_camera:=true면 로봇마다 crate_cam)"),
    "camera_pose_source": ("tf", "카메라 자세: tf / nominal (crate_robot.launch.py 참고)"),
    "config_dir": ("", "설정 폴더 (비우면 설치된 config)"),
    "fastdds_profile": ("auto", "큰 영상용 Fast DDS 프로필: auto / none / 파일 경로 (crate_robot.launch.py 참고)"),
    "pose_source": ("ground_truth", "crate_pose_provider source: ground_truth / ground_truth_noisy"),
    "pose_provider": ("true", "false면 crate_pose_provider를 띄우지 않음"),
    "zone_manager": ("true", "false면 zone_manager를 띄우지 않음 (v3 slot_manager를 쓸 때)"),
}


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory(PACKAGE)
    robot_launch = os.path.join(share, "launch", "crate_robot.launch.py")
    cfg = {k: LaunchConfiguration(k) for k in ARGS}
    use_sim_time = PythonExpression(["'", cfg["sim"], "' == 'true' and '", cfg["fake_camera"], "' != 'true'"])
    # 손목 카메라는 한 대 → 노이즈 주입 노드도 하나(robot_a 쪽). 가짜 카메라는 로봇마다 따로라 둘 다 띄운다
    inject_b = PythonExpression(["'auto' if '", cfg["fake_camera"], "' == 'true' else 'false'"])
    robots = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(robot_launch), launch_arguments={
            "robot": r, "sim": cfg["sim"], "fake_camera": cfg["fake_camera"], "noise_k": cfg["noise_k"],
            "require_status": cfg["require_status"], "config_dir": cfg["config_dir"],
            "fastdds_profile": cfg["fastdds_profile"], "camera_ns": cfg["camera_ns"],
            "camera_pose_source": cfg["camera_pose_source"], "inject_noise": inject}.items())
        for r, inject in (("robot_a", "auto"), ("robot_b", inject_b))
    ]
    pose = Node(package=PACKAGE, executable="crate_pose_provider", name="crate_pose_provider", output="screen",
                parameters=[{"source": cfg["pose_source"], "use_sim_time": use_sim_time}],
                condition=UnlessCondition(PythonExpression(["'", LaunchConfiguration("pose_provider"), "' != 'true'"])))
    zones = Node(package=PACKAGE, executable="zone_manager", name="zone_manager", output="screen",
                 parameters=[{"use_sim_time": use_sim_time}],
                 condition=UnlessCondition(PythonExpression(["'", LaunchConfiguration("zone_manager"), "' != 'true'"])))
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()] + robots + [pose, zones])
