"""로봇 하나(MiR A 또는 B)의 상자 카메라 노드들 (설계 문서 4.2).

    ros2 launch strawberry_crate crate_robot.launch.py robot:=robot_a            # Isaac (sim:=true 기본)
    ros2 launch strawberry_crate crate_robot.launch.py robot:=robot_a sim:=false # 실기 RealSense
    ros2 launch strawberry_crate crate_robot.launch.py fake_camera:=true         # Isaac 없이 이 PC에서

네임스페이스 /<robot> 안에 띄우는 것
    crate_height_mapper                         항상
    depth_noise_injector                        sim:=true (Isaac 깊이 …/image_raw_clean → …/image_raw)
    fake_crate_camera (python3 스크립트)        fake_camera:=true. sim이면 노이즈 없는 깊이를 _clean으로 낸다

카메라 (2026-12-14): 수확 로봇 손목 D455 한 대를 A·B 측정 노드가 같이 본다 (camera_ns, 기본 /camera).
    카메라 자세는 TF <robot>/crate_seat ← camera_color_optical_frame 에서 읽는다 (camera_pose_source:=tf).
    카메라가 한 대이므로 노이즈 주입 노드도 하나만 있어야 한다 → 두 로봇을 같이 띄울 때는 한쪽만 inject_noise:=true
    (crate_system.launch.py가 그렇게 한다).
    fake_camera:=true면 로봇마다 가짜 카메라가 따로 있다: camera_ns = crate_cam (상대 이름),
    카메라 자세는 가짜 카메라가 내는 TF <robot>/crate_seat → <robot>/fake_camera_optical_frame.

use_sim_time은 sim:=true이고 fake_camera:=false일 때만 켠다 (가짜 카메라는 /clock을 내지 않으므로).

큰 영상: Fast DDS 기본 공유 메모리 구획(512 KB)에는 영상 한 장이 들어가지 않아 프로세스 사이로 영상이 오지 않는다.
FASTRTPS_DEFAULT_PROFILES_FILE이 비어 있으면 config/fastdds_large_images.xml을 지정한다 (fastdds_profile 인자).
"""

from __future__ import annotations

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = "strawberry_crate"
ARGS = {
    "robot": ("robot_a", "robot_a 또는 robot_b (네임스페이스, 카메라 장착 자세)"),
    "sim": ("true", "Isaac이면 true: 노이즈 주입 노드 + use_sim_time"),
    "fake_camera": ("false", "true면 Isaac 대신 가짜 카메라(합성 장면)를 띄움"),
    "noise_k": ("3.0", "깊이 노이즈 배수 k (sim일 때)"),
    "require_status": ("true", "mir_stopped·crate_locked 토픽을 기다릴지 (false = 항상 정지·잠금으로 봄)"),
    "camera_ns": ("/camera", "카메라 토픽 앞부분 (fake_camera:=true면 무시하고 crate_cam)"),
    "camera_pose_source": ("tf", "tf = 프레임마다 TF에서 카메라 자세를 읽음, nominal = 설정 파일의 공칭 촬영 자세"),
    "inject_noise": ("auto", "노이즈 주입 노드: auto = sim일 때 띄움, true / false"),
    "config_dir": ("", "설정 폴더 (비우면 설치된 share/strawberry_crate/config)"),
    "fastdds_profile": ("auto", "auto = 환경 변수가 비어 있으면 config/fastdds_large_images.xml, none = 지정 안 함, 또는 파일 경로"),
}
FASTDDS_ENV = "FASTRTPS_DEFAULT_PROFILES_FILE"


def _bool(text: str) -> bool:
    v = text.strip().lower()
    if v not in ("true", "false", "1", "0"):
        raise ValueError(f"true/false가 아님: {text}")
    return v in ("true", "1")


def robot_plan(robot: str, sim: bool, fake_camera: bool, noise_k: float, require_status: bool,
               config_dir: str, share_dir: str, fastdds_profile: str = "auto",
               current_env: str = "", camera_ns: str = "/camera", camera_pose_source: str = "tf",
               inject_noise: bool | None = None) -> list[dict]:
    """띄울 것 목록 (launch 없이 검사할 수 있는 순수 데이터). current_env = 지금의 FASTRTPS_DEFAULT_PROFILES_FILE."""
    if robot not in ("robot_a", "robot_b"):
        raise ValueError(f"robot은 robot_a 또는 robot_b: {robot}")
    if camera_pose_source not in ("tf", "nominal"):
        raise ValueError(f"camera_pose_source는 tf 또는 nominal: {camera_pose_source}")
    use_sim_time = sim and not fake_camera
    inject = sim if inject_noise is None else bool(inject_noise)
    mapper = {"camera_ns": camera_ns, "camera_pose_source": camera_pose_source}
    if fake_camera:  # 로봇마다 가짜 카메라가 따로 있고, 카메라 자세 TF도 가짜 카메라가 낸다
        camera_ns = "crate_cam"
        mapper = {"camera_ns": camera_ns, "camera_pose_source": camera_pose_source,
                  "camera_frame": f"{robot}/fake_camera_optical_frame"}
    config_dir = config_dir or os.path.join(share_dir, "config")
    plan = []
    if fastdds_profile == "auto":
        if not current_env:  # 사용자가 지정한 프로필은 건드리지 않는다
            plan.append(dict(kind="env", name=FASTDDS_ENV,
                             value=os.path.join(share_dir, "config", "fastdds_large_images.xml")))
    elif fastdds_profile != "none":
        plan.append(dict(kind="env", name=FASTDDS_ENV, value=fastdds_profile))
    plan += [dict(kind="node", executable="crate_height_mapper", namespace=robot, parameters={
        "robot": robot, "config_dir": config_dir, "require_status": require_status, "use_sim_time": use_sim_time,
        **mapper})]
    if inject:
        plan.append(dict(kind="node", executable="depth_noise_injector", namespace=robot, parameters={
            "k": float(noise_k), "use_sim_time": use_sim_time, "camera_ns": camera_ns}))
    if fake_camera:
        depth_topic = "crate_cam/aligned_depth_to_color/image_raw" + ("_clean" if inject else "")
        plan.append(dict(kind="process", namespace=robot, cmd=[
            "python3", os.path.join(share_dir, "scripts", "fake_crate_camera.py"), "--ros-args",
            "-r", f"__ns:=/{robot}", "-p", f"add_noise:={'false' if inject else 'true'}",
            "-p", f"depth_topic:={depth_topic}"]))
    return plan


def to_actions(plan: list[dict]) -> list:
    out = []
    for p in plan:
        if p["kind"] == "env":
            out.append(SetEnvironmentVariable(p["name"], p["value"]))
        elif p["kind"] == "node":
            out.append(Node(package=PACKAGE, executable=p["executable"], name=p["executable"],
                            namespace=p["namespace"], parameters=[p["parameters"]], output="screen"))
        else:
            out.append(ExecuteProcess(cmd=p["cmd"], output="screen", name=f"fake_crate_camera_{p['namespace']}"))
    return out


def _setup(context, *args, **kwargs):
    from ament_index_python.packages import get_package_share_directory
    get = lambda k: LaunchConfiguration(k).perform(context)  # noqa: E731
    plan = robot_plan(get("robot"), _bool(get("sim")), _bool(get("fake_camera")), float(get("noise_k")),
                      _bool(get("require_status")), get("config_dir"), get_package_share_directory(PACKAGE),
                      get("fastdds_profile"), os.environ.get(FASTDDS_ENV, ""), get("camera_ns"),
                      get("camera_pose_source"), None if get("inject_noise") == "auto" else _bool(get("inject_noise")))
    return to_actions(plan)


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGS.items()]
        + [OpaqueFunction(function=_setup)])
