"""딸기 test 이미지 보기 월드: M0609 가 [0, 0, 90, 0, 0, 90] 자세로 카메라 앞 판(test 이미지 텍스처)을 보고,
손목 D455 가 rgb·depth·camera_info 를 발행한다.

- 월드: isaac/world/strawberry_view_world.usd. 딸기 모종은 끄고, 카메라 정면 IMAGE_DISTANCE_M 에 판을 세운다.
- 판 이미지: strawberry_ml datasets s1·s2 의 test 이미지 (파일 이름 중복 제거). 일정 시간마다 바뀌고 (순서: 랜덤 또는 차례),
  이 터미널에서 Enter 를 누르면 바로 다음 이미지로 바뀐다.
- 깊이: 판까지 거리라 모든 파지점이 같은 평면 위에 놓인다 (실사 크기와는 다르다).
- 카메라 발행(씬 그래프): rgb (rgb8 640x640), depth (32FC1, m), camera_info, frame_id = sim_camera
- TF 는 발행하지 않는다 (팀원 제작 중). 시작할 때 가짜 TF 의 static_transform_publisher 명령을 출력한다.

실행: ./run_view_world.sh   (ROS 2 브리지 라이브러리 경로를 이 프로세스에만 설정하고 이 파일을 실행한다)
"""

from pathlib import Path
import os
import random
import select
import sys
import time

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

# ============================================================
# 2. Isaac 모듈 import (앱을 켠 뒤에)
# ============================================================
import numpy as np  # noqa: E402
import omni.kit.commands  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.rotations import rot_matrix_to_quat  # noqa: E402
from isaacsim.core.utils.stage import get_current_stage, open_stage  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade  # noqa: E402

# ============================================================
# 3. ROS 2 브리지 켜기 (씬의 카메라 그래프가 ROS 2 노드를 쓴다. 씬을 열기 전에 켠다)
# ============================================================
enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

# ============================================================
# 4. 상수
# ============================================================
# 파일 경로 (월드·로봇은 cobot3 저장소 안. test 이미지만 strawberry_ml 에서 읽는다)
HOTEASIK_DIR = Path(__file__).resolve().parents[1]                     # ros_ws/src/Hoteasik
COBOT3_DIR = HOTEASIK_DIR.parents[2]                                   # cobot3
M0609_DIR = COBOT3_DIR / "isaac_ws" / "isaacpjt" / "M0609"
WORLD_USD = HOTEASIK_DIR / "isaac" / "world" / "strawberry_view_world.usd"
URDF_PATH = M0609_DIR / "robot" / "m0609_rg2.urdf"                     # FK 용
DESCRIPTION_PATH = M0609_DIR / "descriptor" / "m0609_robot_description.yaml"
DATASETS_DIR = Path(os.environ.get("STRAWBERRY_ML_DATA", Path.home() / "strawberry_ml")).expanduser() / "datasets"  # ml/env.sh 와 같음
TEST_IMAGE_DIRS = [DATASETS_DIR / "s1" / "images" / "test", DATASETS_DIR / "s2" / "images" / "test"]
IMAGE_EXTS = {".jpg", ".jpeg", ".png", ".bmp"}

# prim 경로 (월드 USD 안의 이름. 카메라 그래프가 이 경로를 가리키므로 바꾸지 않는다)
ROBOT_PRIM_PATH = "/World/m0609_rg2_d455"
BASE_PRIM_PATH = f"{ROBOT_PRIM_PATH}/base_link"
LINK6_PRIM_PATH = f"{ROBOT_PRIM_PATH}/link_6"
CAMERA_PRIM_PATH = f"{ROBOT_PRIM_PATH}/angle_bracket/realsence_d455/RSD455/Camera_OmniVision_OV9782_Color"
STRAWBERRY_PRIM_PATH = "/World/Strawberry"     # 딸기 모종: test 이미지를 쓰므로 끈다
IMAGE_PLANE_PRIM_PATH = "/World/TestImagePlane"
IMAGE_MATERIAL_PRIM_PATH = "/World/Looks/TestImage"

# 로봇 자세: 경로 이동 없이 시작할 때 이 관절값으로 순간이동해서 그대로 둔다
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
# 그리퍼가 +x(앞) 수평을 향한다. gripper_center 약 (0.67, 0.01, 0.55) m
# joint_6 = 90: 카메라 영상이 바로 선다 (이미지 위 = 하늘). 0 이면 90 도 누운 영상, -90 이면 거꾸로
VIEW_DEG = [0, 0, 90, 0, 0, 90]
LINK6_FRAME = "link_6"          # FK 를 구할 URDF 프레임 (카메라는 link_6 에 고정돼 있다)

# 이미지 판
IMAGE_DISTANCE_M = 0.35         # m, 카메라 광학 중심에서 판까지 (흐름도 스캔 거리 30 ~ 50 cm)
IMAGE_FILL = 1.0                # 카메라 시야 대비 판 크기 (1.0 = 이미지 긴 변이 시야에 꽉 참)
IMAGE_ORDER = "random"          # "random" 또는 "sequential"
SWITCH_PERIOD_S = 5.0           # s, 자동으로 다음 이미지로 바꾸는 간격 (0 이하면 Enter 로만 바꾼다)
RANDOM_SEED = 0
EMISSIVE_INTENSITY = 1000.0     # 판 자체 발광 세기: 조명과 상관없이 이미지가 보이게. 어둡거나 하얗게 날아가면 조절

# TF 프레임 이름 (흐름도 1장: m0609_base, 씬 그래프 frame_id: sim_camera)
BASE_FRAME = "m0609_base"
CAMERA_FRAME = "sim_camera"

# USD 카메라 축(x 오른쪽, y 위, -z 앞) -> ROS 광학 프레임 축(x 오른쪽, y 아래, z 앞): x 축으로 180 도
USD_TO_OPTICAL = np.diag([1.0, -1.0, -1.0, 1.0])


# ============================================================
# 5. 함수
# ============================================================
def usd_world_matrix(prim: Usd.Prim) -> np.ndarray:
    """prim 의 월드 변환 4x4 (열벡터 규칙: p_world = T @ p). Gf 는 행벡터 규칙이라 전치한다."""
    return np.array(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())).T


def link6_to_camera(stage: Usd.Stage) -> np.ndarray:
    """link_6 -> 카메라(USD 축) 고정 변환. 장착 값이라 USD 에 적힌 자세(관절 0)에서 한 번 읽는다."""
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


def go_to_view(robot: SingleArticulation, arm: list, view_rad: np.ndarray) -> None:
    """보는 자세로 순간이동하고, 같은 값을 목표로 줘서 그 자리에 머물게 한다 (경로 이동 없음)."""
    robot.set_joint_positions(view_rad, joint_indices=arm)
    robot.apply_action(ArticulationAction(joint_positions=view_rad, joint_indices=arm))


def print_static_tf_command(t_base_opt: np.ndarray) -> None:
    """가짜 TF 를 발행할 static_transform_publisher 명령을 출력한다."""
    x, y, z = t_base_opt[:3, 3]
    qw, qx, qy, qz = rot_matrix_to_quat(t_base_opt[:3, :3])  # [w, x, y, z]
    print(f"TF | {BASE_FRAME} -> {CAMERA_FRAME} (광학 프레임) 위치 x {x:.4f} y {y:.4f} z {z:.4f} m")
    print("TF | 다른 터미널에서 실행:")
    print(f"  ros2 run tf2_ros static_transform_publisher --x {x:.4f} --y {y:.4f} --z {z:.4f}"
          f" --qx {qx:.6f} --qy {qy:.6f} --qz {qz:.6f} --qw {qw:.6f}"
          f" --frame-id {BASE_FRAME} --child-frame-id {CAMERA_FRAME}")


def list_test_images() -> list:
    """s1·s2 test 이미지 목록. s2 test 는 s1 test 와 같은 파일이 많아 파일 이름으로 중복을 뺀다."""
    images = {}
    for folder in TEST_IMAGE_DIRS:
        for path in sorted(folder.iterdir()):
            if path.suffix.lower() in IMAGE_EXTS and path.name not in images:
                images[path.name] = path
    return list(images.values())


def camera_view_size(stage: Usd.Stage) -> float:
    """판 거리에서 카메라가 보는 한 변 길이 (m). 렌더가 640x640 정사각이라 가로 화각으로 정한다."""
    camera = UsdGeom.Camera(stage.GetPrimAtPath(CAMERA_PRIM_PATH))
    return IMAGE_DISTANCE_M * camera.GetHorizontalApertureAttr().Get() / camera.GetFocalLengthAttr().Get()


def create_image_plane(stage: Usd.Stage, t_world_opt: np.ndarray) -> UsdShade.Shader:
    """카메라 광학 프레임 기준 z = IMAGE_DISTANCE_M 에 카메라를 마주 보는 판을 만들고, 재질 셰이더를 돌려준다.
    판 크기는 show_image 에서 이미지 비율에 맞춰 scale 로 정한다."""
    half, d = 0.5, IMAGE_DISTANCE_M
    mesh = UsdGeom.Mesh.Define(stage, IMAGE_PLANE_PRIM_PATH)
    # 광학 프레임: x 오른쪽, y 아래. 점 0 = 이미지 왼쪽 위
    mesh.CreatePointsAttr([(-half, -half, d), (half, -half, d), (half, half, d), (-half, half, d)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateExtentAttr([(-half, -half, d), (half, half, d)])
    mesh.CreateDoubleSidedAttr(True)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
    st.Set([(0, 1), (1, 1), (1, 0), (0, 0)])  # 텍스처 좌표는 아래가 0
    xform = UsdGeom.Xformable(mesh)
    xform.AddTransformOp().Set(Gf.Matrix4d(t_world_opt.T.tolist()))  # Gf 는 행벡터 규칙
    xform.AddScaleOp().Set(Gf.Vec3f(1.0, 1.0, 1.0))

    omni.kit.commands.execute(
        "CreateMdlMaterialPrimCommand", mtl_url="OmniPBR.mdl", mtl_name="OmniPBR", mtl_path=IMAGE_MATERIAL_PRIM_PATH
    )
    shader = UsdShade.Shader(stage.GetPrimAtPath(f"{IMAGE_MATERIAL_PRIM_PATH}/Shader"))
    shader.CreateInput("enable_emission", Sdf.ValueTypeNames.Bool).Set(True)
    shader.CreateInput("emissive_intensity", Sdf.ValueTypeNames.Float).Set(EMISSIVE_INTENSITY)
    UsdShade.MaterialBindingAPI(mesh.GetPrim()).Bind(UsdShade.Material(stage.GetPrimAtPath(IMAGE_MATERIAL_PRIM_PATH)))
    return shader


def show_image(stage: Usd.Stage, shader: UsdShade.Shader, path: Path, view_size: float) -> None:
    """판 텍스처를 바꾸고, 이미지 비율을 지키며 긴 변이 시야(view_size x IMAGE_FILL)에 맞게 판 크기를 정한다."""
    with Image.open(path) as image:
        width_px, height_px = image.size
    long_side = view_size * IMAGE_FILL
    scale = (long_side, long_side * height_px / width_px) if width_px >= height_px else \
        (long_side * width_px / height_px, long_side)
    UsdGeom.Xformable(stage.GetPrimAtPath(IMAGE_PLANE_PRIM_PATH)).GetOrderedXformOps()[1].Set(Gf.Vec3f(*scale, 1.0))
    for name in ("diffuse_texture", "emissive_color_texture"):
        shader.CreateInput(name, Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(str(path)))
    print(f"이미지 | {path.parent.parent.parent.name}/{path.name} ({width_px}x{height_px} px)"
          f" | 판 {scale[0]:.3f} x {scale[1]:.3f} m, 카메라에서 {IMAGE_DISTANCE_M:.2f} m")


def enter_pressed() -> bool:
    """이 터미널에서 Enter 를 눌렀는지 (기다리지 않고 바로 확인)."""
    if not sys.stdin.isatty():
        return False
    ready, _, _ = select.select([sys.stdin], [], [], 0.0)
    if ready:
        sys.stdin.readline()
        return True
    return False


class ImageCycler:
    """test 이미지 순서: 랜덤이면 섞어서 한 바퀴씩, 차례면 이름 순."""

    def __init__(self, images: list):
        self._images = list(images)
        self._rng = random.Random(RANDOM_SEED)
        self._order = []

    def next(self) -> Path:
        if not self._order:
            self._order = list(self._images)
            if IMAGE_ORDER == "random":
                self._rng.shuffle(self._order)
        return self._order.pop(0)


# ============================================================
# 6. main
# ============================================================
def main() -> None:
    # (가) 월드 열기 (카메라 그래프 포함), 딸기 모종 끄기
    open_stage(str(WORLD_USD))
    stage = get_current_stage()
    stage.GetPrimAtPath(STRAWBERRY_PRIM_PATH).SetActive(False)

    world = World(stage_units_in_meters=1.0)
    robot = world.scene.add(SingleArticulation(prim_path=ROBOT_PRIM_PATH, name="m0609"))

    # (나) 장착 변환은 물리가 돌기 전, USD 에 적힌 값(관절 0)으로 읽는다
    t_link6_cam = link6_to_camera(stage)
    t_world_base = usd_world_matrix(stage.GetPrimAtPath(BASE_PRIM_PATH))
    world.reset()

    # (다) 보는 자세로 순간이동
    arm = [robot.get_dof_index(name) for name in ARM_JOINTS]
    view_rad = np.radians(VIEW_DEG)
    go_to_view(robot, arm, view_rad)
    world.play()

    # (라) 가짜 TF 명령 출력, 카메라 정면에 이미지 판
    ik_solver = LulaKinematicsSolver(robot_description_path=str(DESCRIPTION_PATH), urdf_path=str(URDF_PATH))
    t_base_opt = base_to_optical(ik_solver, view_rad, t_link6_cam)
    print_static_tf_command(t_base_opt)
    shader = create_image_plane(stage, t_world_base @ t_base_opt)
    view_size = camera_view_size(stage)
    images = list_test_images()
    cycler = ImageCycler(images)
    print(f"이미지 | test {len(images)} 장, 순서 {IMAGE_ORDER}, {SWITCH_PERIOD_S:.0f} s 마다 변경. Enter: 다음 이미지")
    show_image(stage, shader, cycler.next(), view_size)
    last_switch = time.monotonic()

    # (마) 메인 루프: 재생 중이면 씬 그래프가 rgb·depth·camera_info 를 매 프레임 발행한다
    was_playing = True
    try:
        while simulation_app.is_running():
            world.step(render=True)
            if world.is_playing() and not was_playing:  # Stop 뒤 Play: 관절이 0 으로 돌아가므로 다시 보는 자세로
                world.reset()
                go_to_view(robot, arm, view_rad)
            was_playing = world.is_playing()

            timed_out = 0 < SWITCH_PERIOD_S <= time.monotonic() - last_switch
            if enter_pressed() or timed_out:
                show_image(stage, shader, cycler.next(), view_size)
                last_switch = time.monotonic()
    finally:
        simulation_app.close()


if __name__ == "__main__":
    main()
