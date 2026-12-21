"""딸기 모종 3개 순회 월드: world/variants/v2 에서 모종 3개를 무작위로 골라 옆으로 세우고, M0609 를 한 모종 앞으로
순간이동시킨 뒤 arm/scan_pose_reached (std_msgs/Bool true) 를 발행한다. Enter 를 누르면 다음 모종 앞으로 간다.

- 월드: isaac/world/strawberry_view_world.usd. 원래 모종(/World/Strawberry)은 끄고, /World/Plants/Plant_{i} 에 변형을 참조한다.
- 배치: 모종 i 는 (PLANT_X, i * PLANT_SPACING_M, PLANT_Z). 로봇 베이스는 (0, i * PLANT_SPACING_M, 0) 으로 순간이동한다
  (원래 월드보다 모종이 0.05 m 더 높다). 팔 자세는 VIEW_DEG 그대로.
- 베이스 -> 카메라 관계가 바뀌지 않으므로 시작할 때 출력하는 static TF 명령 하나로 모든 모종에 맞다.
- 순간이동 후 SETTLE_FRAMES 프레임 뒤에 트리거를 한 번 발행한다 (새 시점이 렌더된 다음 촬영되게).
- 3번째 모종 다음은 1번째로 돌아간다.
- 카메라 발행(씬 그래프): rgb, depth, camera_info, frame_id = sim_camera

실행: ./run_plants_world.sh [--seed N]   (seed 를 안 주면 시각으로 정하고 출력한다)
"""

from pathlib import Path
import argparse
import random
import select
import sys
import time

# ============================================================
# 1. 인자 (SimulationApp 이 argv 를 보기 전에 우리 인자만 읽는다)
# ============================================================
_parser = argparse.ArgumentParser()
_parser.add_argument("--seed", type=int, default=None, help="모종 고르기 seed (기본: 시각)")
ARGS, _ = _parser.parse_known_args()

# ============================================================
# 2. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 3. Isaac 모듈 import (앱을 켠 뒤에)
# ============================================================
import numpy as np  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.rotations import rot_matrix_to_quat  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage, open_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver  # noqa: E402
from pxr import Gf, Usd, UsdGeom  # noqa: E402

# ============================================================
# 4. ROS 2 브리지 켜기 (씬의 카메라 그래프와 rclpy 가 쓴다. 씬을 열기 전에 켠다)
# ============================================================
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import rclpy  # noqa: E402  (브리지가 Isaac 용 jazzy rclpy 를 경로에 넣은 뒤에)
from std_msgs.msg import Bool  # noqa: E402

# ============================================================
# 5. 상수
# ============================================================
HOTEASIK_DIR = Path(__file__).resolve().parents[1]                     # ros_ws/src/Hoteasik
COBOT3_DIR = HOTEASIK_DIR.parents[2]                                   # cobot3
M0609_DIR = COBOT3_DIR / "isaac_ws" / "isaacpjt" / "M0609"
WORLD_USD = HOTEASIK_DIR / "isaac" / "world" / "strawberry_view_world.usd"
VARIANTS_DIR = COBOT3_DIR / "world" / "variants" / "v2"
URDF_PATH = M0609_DIR / "robot" / "m0609_rg2.urdf"                     # FK 용
DESCRIPTION_PATH = M0609_DIR / "descriptor" / "m0609_robot_description.yaml"

# prim 경로 (카메라 그래프가 로봇 경로를 가리키므로 바꾸지 않는다)
ROBOT_PRIM_PATH = "/World/m0609_rg2_d455"
LINK6_PRIM_PATH = f"{ROBOT_PRIM_PATH}/link_6"
CAMERA_PRIM_PATH = f"{ROBOT_PRIM_PATH}/angle_bracket/realsence_d455/RSD455/Camera_OmniVision_OV9782_Color"
ORIGINAL_PLANT_PRIM_PATH = "/World/Strawberry"  # 원래 모종: 끈다
PLANTS_PRIM_PATH = "/World/Plants"

# 모종 배치 (원래 월드: 로봇 (0, 0, 0), 모종 (0.85, 0, 0.55). 딸기는 모종의 -x 쪽, 로봇을 향해 달린다)
PLANT_COUNT = 3
PLANT_X = 0.85                  # m, 로봇 베이스에서 모종까지 앞쪽 거리 (1.0·1.15 는 딸기가 작아 신뢰도가 낮다)
PLANT_Z = 0.6                   # m, 모종 높이 (원래 0.55. 딸기가 카메라보다 낮아 그리퍼에 가려져 0.05 m 올림)
PLANT_SPACING_M = 0.5           # m, 모종 사이 간격 (y 방향). 모종 폭은 약 0.41 m

# 로봇 자세: 순간이동할 때마다 이 관절값으로 맞춘다
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
VIEW_DEG = [0, 0, 90, 0, 0, 90]  # 그리퍼가 +x(앞) 수평, 카메라 영상이 바로 선다
LINK6_FRAME = "link_6"

# 트리거
TRIGGER_TOPIC = "arm/scan_pose_reached"
SETTLE_FRAMES = 30              # 순간이동 후 트리거까지 기다리는 프레임 수 (새 시점이 렌더되도록)

# TF 프레임 이름
BASE_FRAME = "m0609_base"
CAMERA_FRAME = "sim_camera"

# USD 카메라 축(x 오른쪽, y 위, -z 앞) -> ROS 광학 프레임 축(x 오른쪽, y 아래, z 앞)
USD_TO_OPTICAL = np.diag([1.0, -1.0, -1.0, 1.0])


# ============================================================
# 6. 함수
# ============================================================
def usd_world_matrix(prim: Usd.Prim) -> np.ndarray:
    """prim 의 월드 변환 4x4 (열벡터 규칙). Gf 는 행벡터 규칙이라 전치한다."""
    return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T


def link6_to_camera(stage: Usd.Stage) -> np.ndarray:
    """link_6 -> 카메라(USD 축) 고정 변환. USD 에 적힌 자세(관절 0)에서 한 번 읽는다."""
    t_world_link6 = usd_world_matrix(stage.GetPrimAtPath(LINK6_PRIM_PATH))
    t_world_cam = usd_world_matrix(stage.GetPrimAtPath(CAMERA_PRIM_PATH))
    return np.linalg.inv(t_world_link6) @ t_world_cam


def base_to_optical(ik_solver: LulaKinematicsSolver, joints_rad: np.ndarray, t_link6_cam: np.ndarray) -> np.ndarray:
    """m0609_base -> 카메라 광학 프레임 = FK(link_6) . 장착 변환 . 축 변환."""
    pos, rot = ik_solver.compute_forward_kinematics(LINK6_FRAME, joints_rad)
    t_base_link6 = np.eye(4)
    t_base_link6[:3, :3] = rot
    t_base_link6[:3, 3] = pos
    return t_base_link6 @ t_link6_cam @ USD_TO_OPTICAL


def print_static_tf_command(t_base_opt: np.ndarray) -> None:
    """가짜 TF 를 발행할 static_transform_publisher 명령을 출력한다 (모든 모종에서 같다)."""
    x, y, z = t_base_opt[:3, 3]
    qw, qx, qy, qz = rot_matrix_to_quat(t_base_opt[:3, :3])  # [w, x, y, z]
    print(f"TF | {BASE_FRAME} -> {CAMERA_FRAME} (광학 프레임) 위치 x {x:.4f} y {y:.4f} z {z:.4f} m")
    print("TF | 다른 터미널에서 실행:")
    print(f"  ros2 run tf2_ros static_transform_publisher --x {x:.4f} --y {y:.4f} --z {z:.4f}"
          f" --qx {qx:.6f} --qy {qy:.6f} --qz {qz:.6f} --qw {qw:.6f}"
          f" --frame-id {BASE_FRAME} --child-frame-id {CAMERA_FRAME}")


def pick_variants(seed: int) -> list:
    """variants 폴더의 모종 USD 중 PLANT_COUNT 개를 겹치지 않게 무작위로 고른다."""
    files = sorted(VARIANTS_DIR.glob("strawberry_plant_*.usd"))
    return random.Random(seed).sample(files, PLANT_COUNT)


def place_plants(stage: Usd.Stage, files: list) -> None:
    """원래 모종을 끄고, 고른 변형을 y 방향으로 PLANT_SPACING_M 간격으로 세운다."""
    stage.GetPrimAtPath(ORIGINAL_PLANT_PRIM_PATH).SetActive(False)
    UsdGeom.Xform.Define(stage, PLANTS_PRIM_PATH)
    for i, path in enumerate(files):
        plant = UsdGeom.Xform.Define(stage, f"{PLANTS_PRIM_PATH}/Plant_{i}")
        plant.GetPrim().GetReferences().AddReference(str(path))
        # 변형 USD 의 /Strawberry 에 translate 가 (값 없이) 선언돼 있어 참조하면 이미 있다: 있으면 그 값을 쓴다
        ops = [op for op in plant.GetOrderedXformOps() if op.GetOpType() == UsdGeom.XformOp.TypeTranslate]
        translate = ops[0] if ops else plant.AddTranslateOp()
        translate.Set(Gf.Vec3d(PLANT_X, i * PLANT_SPACING_M, PLANT_Z))


def go_to_plant(robot: SingleArticulation, arm: list, view_rad: np.ndarray, index: int) -> None:
    """로봇 베이스를 모종 index 앞으로 순간이동하고 보는 자세로 맞춘다 (경로 이동 없음).
    기본 상태도 바꿔서 Stop 뒤 Play(reset) 해도 같은 모종 앞에 있게 한다."""
    position = np.array([0.0, index * PLANT_SPACING_M, 0.0])
    orientation = np.array([1.0, 0.0, 0.0, 0.0])
    robot.set_default_state(position=position, orientation=orientation)
    robot.set_world_pose(position=position, orientation=orientation)
    robot.set_joint_positions(view_rad, joint_indices=arm)
    robot.apply_action(ArticulationAction(joint_positions=view_rad, joint_indices=arm))


def enter_pressed() -> bool:
    """이 터미널에서 Enter 를 눌렀는지 (기다리지 않고 바로 확인)."""
    if not sys.stdin.isatty():
        return False
    ready, _, _ = select.select([sys.stdin], [], [], 0.0)
    if ready:
        sys.stdin.readline()
        return True
    return False


# ============================================================
# 7. main
# ============================================================
def main() -> None:
    seed = ARGS.seed if ARGS.seed is not None else int(time.time()) % 100000

    # (가) 월드 열기, 모종 3개 세우기
    open_stage(str(WORLD_USD))
    stage = get_current_stage()
    files = pick_variants(seed)
    place_plants(stage, files)
    print(f"모종 | seed {seed} (같은 배치: ./run_plants_world.sh --seed {seed})")
    for i, path in enumerate(files):
        print(f"모종 | {i + 1}: {path.name}  (y {i * PLANT_SPACING_M:.2f} m)")

    world = World(stage_units_in_meters=1.0)
    robot = world.scene.add(SingleArticulation(prim_path=ROBOT_PRIM_PATH, name="m0609"))

    # (나) 장착 변환은 물리가 돌기 전, USD 에 적힌 값(관절 0)으로 읽는다
    t_link6_cam = link6_to_camera(stage)
    world.reset()

    # (다) ROS 2: 트리거 발행자
    rclpy.init()
    node = rclpy.create_node("strawberry_plants_world")
    trigger_pub = node.create_publisher(Bool, TRIGGER_TOPIC, 10)

    # (라) 첫 모종 앞으로, TF 명령 출력
    arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
    view_rad = np.radians(VIEW_DEG)
    index = 0
    go_to_plant(robot, arm, view_rad, index)
    world.play()
    ik_solver = LulaKinematicsSolver(robot_description_path=str(DESCRIPTION_PATH), urdf_path=str(URDF_PATH))
    print_static_tf_command(base_to_optical(ik_solver, view_rad, t_link6_cam))
    print(f"이동 | 모종 1/{PLANT_COUNT} 앞. {SETTLE_FRAMES} 프레임 뒤 {TRIGGER_TOPIC} 발행. Enter: 다음 모종")
    frames_left = SETTLE_FRAMES

    # (마) 메인 루프
    was_playing = True
    try:
        while simulation_app.is_running():
            world.step(render=True)
            playing = world.is_playing()
            if playing and not was_playing:  # Stop 뒤 Play: 관절이 돌아가므로 다시 맞추고 다시 트리거
                world.reset()
                go_to_plant(robot, arm, view_rad, index)
                frames_left = SETTLE_FRAMES
            was_playing = playing

            if enter_pressed():
                index = (index + 1) % PLANT_COUNT
                go_to_plant(robot, arm, view_rad, index)
                frames_left = SETTLE_FRAMES
                print(f"이동 | 모종 {index + 1}/{PLANT_COUNT} 앞 ({files[index].name})")

            if playing and frames_left > 0:
                frames_left -= 1
                if frames_left == 0:
                    trigger_pub.publish(Bool(data=True))
                    print(f"트리거 | {TRIGGER_TOPIC} 발행 (모종 {index + 1}/{PLANT_COUNT})")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        simulation_app.close()


if __name__ == "__main__":
    main()
