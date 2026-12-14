"""Isaac Sim standalone: 딸기를 자른 자세에서 이어서 상자 구역에 내려놓는다 (ROS 없음).

    $ISAAC_SIM_DIR/python.sh place_demo.py                     # 딸기 1개, 화면 있음
    $ISAAC_SIM_DIR/python.sh place_demo.py --berries 3         # 3개를 차례로 (구역이 차는 순서 확인)
    $ISAAC_SIM_DIR/python.sh place_demo.py --headless          # 화면 없이, 결과는 터미널과 out/place_demo_result.json
    ISAAC_SIM_DIR 기본값은 ~/isaacsim (이 컴퓨터: /media/djshs2017/isaacsim/isaac-sim-5.1.0). run_place_demo.sh가 대신 불러 준다.

순서 (딸기 하나마다)
    1. 수확: 접근 → 선파지(1.06 rad) → 절단(1.165 rad). 문혁 수확 시험(run_harvest_unit_test.py)과 같은 순서·같은 관절 목표 방식.
       로봇 USD, 딸기 지그(strawberry_rig.py)는 문혁 파일을 그대로 불러 쓴다 (수정하지 않음).
       다른 점: 절단은 손가락이 멈춘 뒤에 낸다 (SettledCutter 설명 참고).
       파지점은 닫힌 패드의 중심 (link_6 + 0.244, 문혁 m0609_kinematics.py와 같은 기준)이라 패드가 줄기를 바로 문다.
    2. 놓기: 자른 직후의 관절각을 그대로 strawberry_place.core.PlaceSequence에 넘긴다.
       12 cm 후퇴 → 촬영 자세 → 측정 → 구역 예약 → 이송 → 수직 하강 → 약 10° 벌려 놓기 → 상승 → 완전 개방.
       구역 선택은 strawberry_crate의 ZoneSelector · ZoneBook 그대로다.

1차에서 실제와 다른 것
    - 측정: 손목 D455 영상이 아니라 상자 안 딸기의 실제 자세·모양(캡슐 + 줄기, 정답값)으로 구역 높이를 만든다
      (place_demo_logic.berry_spheres → zone_heights). 가득 참 판정은 이 높이로 한다.
    - 상자: 호태식 상자 USD + crate_asset 충돌체. 덱에 잠긴 상태로 보고 키네마틱으로 고정한다 (MiR·컨베이어 없음).
    - 관절각: 명령한 값을 현재 값으로 쓴다. 따라갔는지는 USD의 link_6 위치와 FK를 비교해 확인한다 (track_tol).
    - 팔 ↔ 상자 배치는 가정값 (place_demo_logic.DemoLayout). --gap, --crate-drop 으로 바꾼다.

재는 것
    - 손끝을 돌린 뒤 딸기가 파지 좌표에서 어디에 매달려 있는가 (놓기 로직의 가정: 손끝 방향으로 15 ~ 65 mm)
    - 10° 벌렸을 때 줄기가 빠졌는가, 놓인 위치와 예약한 구역 중심의 차이
    - 로봇이 상자에 닿았는가 (PhysX 접촉 보고)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.stdout.reconfigure(line_buffering=True)  # app.close()가 프로세스를 바로 끝내도 출력이 남게

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--berries", type=int, default=1, help="차례로 수확해 놓을 딸기 수 (1 ~ 5)")
ap.add_argument("--hold", type=int, default=0, metavar="N",
                help="수확을 건너뛰고 딸기를 손에 쥔 상태에서 시작해 내려놓기만 최대 N번 반복 (상자가 가득 차면 멈춤)")
ap.add_argument("--speed", type=float, default=1.5,
                help="팔 속도 배율 (1.0 = strawberry_place 기본값: 관절 최대 속도의 30 %%, 후퇴 0.10 · 하강·상승 0.15 m/s). "
                     "딸기가 닿는 구간의 느린 하강(0.03 m/s)과 대기 시간은 바꾸지 않는다")
ap.add_argument("--robots", action="store_true",
                help="팔만 띄우지 않고 수확 로봇(Nova Carter + M0609)과 적재 로봇(MiR250 + 덱 컨베이어)을 마주 세워 놓고 한다. "
                     "두 차체는 세워 둔 상태(고정)이고 상자는 덱 위에 잠긴 것으로 본다. Nova Carter는 인터넷에서 받아 온다")
ap.add_argument("--gap", type=float, default=0.05,
                help="수확 로봇 앞 끝 ~ 상자 바깥 끝 간격 [m]. --robots 에서는 수확 로봇 앞 끝 ~ 적재 로봇 차체 앞 끝 간격")
ap.add_argument("--crate-rest", type=float, default=0.40,
                help="(--robots) 적재 로봇 차체 앞 끝 → 상자 중심 [m]. 0.40 = 덱 가운데, 0.2725 = 상자를 앞 끝까지 당김 (허용 0.2725 ~ 0.5295)")
ap.add_argument("--crate-drop", type=float, default=0.0513, help="상자 안쪽 바닥이 팔 베이스보다 낮은 정도 [m]")
ap.add_argument("--stem-flexibility", choices=["rigid", "medium", "soft"], default="medium")
ap.add_argument("--fruit-mass", type=float, default=0.030)
ap.add_argument("--cut-angle", type=float, default=1.130, help="절단 판정 finger_joint 각도 [rad] (문혁 시험 기본값)")
ap.add_argument("--grasp-finger", type=float, default=1.165,
                help="절단·파지할 때 finger_joint 목표 [rad]. 문혁 시험은 1.165. 크게 주면 패드가 줄기를 더 세게 문다")
ap.add_argument("--plain-berry", action="store_true", help="호태식 딸기 모양을 쓰지 않고 캡슐로만 표시")
ap.add_argument("--track-tol", type=float, default=0.015, help="구간 끝에서 허용하는 손목 위치 오차 [m]")
ap.add_argument("--trace", action="store_true", help="놓기 시작 후 2초 동안 딸기·집게 상태를 0.05초마다 출력 (진단용)")
ap.add_argument("--out", default=str(HERE / "out" / "place_demo_result.json"))
ap.add_argument("--headless", action="store_true")
ap.add_argument("--keep-open", action="store_true", help="끝난 뒤 창을 닫지 않는다")
ARGS = ap.parse_args()
if not 1 <= ARGS.berries <= 5:
    ap.error("--berries 는 1 ~ 5")
if not 0.2 <= ARGS.speed <= 3.0:
    ap.error("--speed 는 0.2 ~ 3.0")
if not 0 <= ARGS.hold <= 300:
    ap.error("--hold 는 0 ~ 300")

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": ARGS.headless})

import numpy as np  # noqa: E402
import omni.kit.commands  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
import yaml  # noqa: E402
from omni.physx import get_physx_interface  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402

REPO = next(p for p in HERE.parents if (p / "isaac_ws").is_dir() and (p / "world").is_dir())
PLACE_PKG = HERE.parent
CRATE_PKG = PLACE_PKG.parent / "strawberry_crate"
HARVEST_TEST = REPO / "ros_ws" / "src" / "munhyok" / "harvest_test"
MOUNTED_USD = REPO / "world" / "robot" / "novacarter_m0609_mounted.usd"  # Nova Carter + M0609 (받침대 위 장착)
ROBOT_USD = REPO / "isaac_ws" / "isaacpjt" / "M0609" / "robot" / "m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd"
Y_STATION = REPO / "world" / "y_station"
BOX_DIR = REPO / "world" / "box"
BERRY_USD = REPO / "world" / "strawberries" / "berry_000.usd"
for p in (HERE, PLACE_PKG, CRATE_PKG, HARVEST_TEST, Y_STATION):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import crate_asset  # noqa: E402  (world/y_station: 호태식 상자 + 충돌 조각)
import place_demo_logic as L  # noqa: E402
from cutting_modes import create_cutter  # noqa: E402  (문혁)
import strawberry_rig as rigmod  # noqa: E402  (문혁)
from strawberry_rig import StrawberryRig  # noqa: E402  (문혁)

from strawberry_crate.core.zone_book import CRATE_FULL, OCCUPIED, QUARANTINED, ZoneBook, map_view  # noqa: E402
from strawberry_crate.core.zone_selector import ZoneSelector, params_from_config  # noqa: E402
from strawberry_crate.crate_setup import load_crate_setup  # noqa: E402
from strawberry_place.core.arm_kinematics import ArmModel, ik_path, solve_ik  # noqa: E402
from strawberry_place.core.collision_world import CollisionWorld, crate_boxes  # noqa: E402
from strawberry_place.core.place_path import GRIP_RELEASE, PlaceParams  # noqa: E402
from strawberry_place.core.place_sequence import PLACED, Measurement, PlaceSequence, Reservation  # noqa: E402
from strawberry_place.core.reachability import ShootParams, build_reach_table  # noqa: E402

ARM = ArmModel.load(PLACE_PKG / "config" / "arm_m0609_rg2_cutter.yaml")  # TCP = 파지 위치(패드 중심)
ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HARVESTER, LOADER = "/World/Harvester", "/World/Loader"
CARTER = f"{HARVESTER}/NovaCarter"
ROBOT = f"{HARVESTER}/M0609" if ARGS.robots else "/World/m0609_rg2_cutter"
CRATE = "/World/Crate"
CRATE_ID = "crate-demo-001"
DT = 1.0 / 120.0
GRASP_FINGER, PREGRASP_FINGER, APPROACH_FINGER = ARGS.grasp_finger, 1.06, 0.90  # 절단 / 선파지 / 접근할 때 벌린 각 (17 mm 통로)
FRUIT_RADIUS = 0.015  # 문혁 지그의 딸기 캡슐 반지름

if ARGS.robots:  # 팔 베이스 = 월드 원점은 그대로 두고, 차체·바닥·적재 로봇을 그에 맞춰 놓는다
    try:
        ROBOTS = L.RobotsLayout(robot_gap=ARGS.gap, crate_rest=ARGS.crate_rest)
    except ValueError as e:
        ap.error(str(e))
    LAYOUT = ROBOTS.demo_layout()
else:
    ROBOTS = None
    LAYOUT = L.DemoLayout(gap=ARGS.gap, crate_drop=ARGS.crate_drop)
# --hold: 자르는 자세와 같은 손 자세(수평, 칼날이 위)로 상자 쪽(+X)을 보고 딸기를 쥔다 → 큰 회전 없이 놓기로 넘어간다
HOLD_LAYOUT = (ROBOTS.demo_layout(approach_yaw=0.0) if ROBOTS else
               L.DemoLayout(gap=ARGS.gap, crate_drop=ARGS.crate_drop, approach_yaw=0.0))
HELD_ROOT = "/World/HeldBerries"


# ---------------------------------------------------------------------------
# 장면
# ---------------------------------------------------------------------------
def build_stage():
    ctx = omni.usd.get_context()
    ctx.new_stage()
    simulation_app.update()
    if ROBOTS:  # world/y_station은 MiR250을 상대경로로 참조한다 → 장면을 파일로 두어야 그 참조가 풀린다
        (HERE / "out").mkdir(parents=True, exist_ok=True)
        ctx.save_as_stage(str(HERE / "out" / "robots_stage.usd"))
        simulation_app.update()
    stage = ctx.get_stage()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    # 물리 설정은 문혁 수확 시험과 같다 (GPU, 120 Hz, TGS, CCD)
    scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
    scene.CreateGravityDirectionAttr().Set(Gf.Vec3f(0.0, 0.0, -1.0))
    scene.CreateGravityMagnitudeAttr().Set(9.81)
    ps = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    ps.CreateEnableGPUDynamicsAttr().Set(True)
    ps.CreateBroadphaseTypeAttr().Set("GPU")
    ps.CreateSolverTypeAttr().Set("TGS")
    ps.CreateEnableCCDAttr().Set(True)
    ps.CreateEnableStabilizationAttr().Set(True)
    ps.CreateTimeStepsPerSecondAttr().Set(120)
    ps.CreateGpuMaxRigidContactCountAttr().Set(524288)
    ps.CreateGpuMaxRigidPatchCountAttr().Set(163840)
    ps.CreateGpuFoundLostPairsCapacityAttr().Set(262144)
    ps.CreateGpuTempBufferCapacityAttr().Set(16777216)
    ps.CreateGpuHeapCapacityAttr().Set(67108864)

    # 바닥은 팔 베이스보다 0.55 m 아래 (상자 바닥이 팔 베이스보다 낮으므로). 떨어진 딸기를 받는 용도.
    ground = UsdGeom.Cube.Define(stage, "/World/GroundPlane")
    ground.CreateSizeAttr().Set(1.0)
    gxf = UsdGeom.Xformable(ground.GetPrim())
    gxf.ClearXformOpOrder()
    gxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, (ROBOTS.ground_z if ROBOTS else -0.55) - 0.025))
    gxf.AddScaleOp().Set(Gf.Vec3f(6.0, 6.0, 0.05))
    ground.CreateDisplayColorAttr([Gf.Vec3f(0.35, 0.35, 0.35)])
    UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
    try:
        omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")
    except Exception:  # noqa: BLE001
        pass

    if ROBOTS:
        build_robots(stage)
    else:
        # 로봇 받침 (모양만): 팔 베이스(z = 0) 아래
        stand = UsdGeom.Cube.Define(stage, "/World/ArmStand")
        stand.CreateSizeAttr().Set(1.0)
        sxf = UsdGeom.Xformable(stand.GetPrim())
        sxf.ClearXformOpOrder()
        sxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, -0.275))
        sxf.AddScaleOp().Set(Gf.Vec3f(0.30, 0.30, 0.55))
        stand.CreateDisplayColorAttr([Gf.Vec3f(0.55, 0.55, 0.58)])
        robot = stage.DefinePrim(ROBOT, "Xform")
        robot.GetReferences().AddReference(str(ROBOT_USD))
        simulation_app.update()
    stiffness = {"joint_1": 1e5, "joint_2": 1e5, "joint_3": 8e4, "joint_4": 4e4, "joint_5": 2e4, "joint_6": 1e4}
    damping = {"joint_1": 3e3, "joint_2": 3e3, "joint_3": 2.5e3, "joint_4": 1.2e3, "joint_5": 6e2, "joint_6": 3e2}
    for name in ARM_JOINTS:  # 문혁 시험과 같은 구동 강성
        jp = stage.GetPrimAtPath(f"{ROBOT}/joints/{name}")
        jp.GetAttribute("drive:angular:physics:stiffness").Set(stiffness[name])
        jp.GetAttribute("drive:angular:physics:damping").Set(damping[name])

    build_crate(stage)

    berry_usd = None if ARGS.plain_berry or not BERRY_USD.is_file() else str(BERRY_USD)
    rigs = []
    for i, stem in enumerate([] if ARGS.hold else L.stem_positions(LAYOUT, ARGS.berries)):
        rig = StrawberryRig(stage=stage, cut_mode="dynamic_split", stem_center_world=stem, fruit_mass=ARGS.fruit_mass,
                            stem_flexibility=ARGS.stem_flexibility, spawn_basket=False, berry_usd_path=berry_usd,
                            root_path=f"/World/StrawberryRig_{i}")
        rig.build()
        rigs.append(rig)
    # 칼날 ↔ 줄기 충돌은 끈다 (dynamic_split은 소프트웨어로 자른다 — 문혁 시험과 같다). 패드는 실제로 줄기를 쥔다.
    blades = UsdPhysics.CollisionGroup.Define(stage, "/World/CollisionGroups/Blades")
    blades.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets(
        [Sdf.Path(f"{ROBOT}/left_triangle_blade"), Sdf.Path(f"{ROBOT}/right_triangle_blade")])
    stems = UsdPhysics.CollisionGroup.Define(stage, "/World/CollisionGroups/StrawberryRigs")
    held = [HeldBerry(stage, i, berry_usd) for i in range(ARGS.hold)]
    stems.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets(
        [Sdf.Path(r.root_path) for r in rigs] + ([Sdf.Path(HELD_ROOT)] if held else []))
    blades.CreateFilteredGroupsRel().SetTargets([Sdf.Path("/World/CollisionGroups/StrawberryRigs")])
    simulation_app.update()
    return stage, rigs, held


class HeldBerry:
    """--hold 용 딸기: 자른 뒤의 딸기(문혁 지그의 lower_harvested)와 같은 모양·질량·재질의 강체.

    줄기 조각(반지름 1.6 mm, 길이 21 mm) + 딸기 캡슐(반지름 15 mm). 원점 = 딸기 중심, 줄기는 +z.
    미리 만들어 꺼 두었다가(지그가 쓰는 방식 그대로) 쥘 때 키네마틱으로 켜고, 패드가 문 뒤에 동역학으로 바꾼다.
    """

    STEM_LEN = 0.021  # 자른 뒤 딸기에 남는 줄기 (Isaac 수확 실행에서 21 mm)
    FRUIT_HALF = FRUIT_RADIUS + 0.005  # 캡슐의 반 높이
    PAD_BELOW_STEM_TOP = 0.0056  # 자를 때 패드 중심은 줄기 조각 윗면(자른 면)보다 5.6 mm 아래 (실측)

    def __init__(self, stage, index: int, berry_usd) -> None:
        self.stage, self.index = stage, index
        self.path = f"{HELD_ROOT}/berry_{index:03d}"
        if not stage.GetPrimAtPath(HELD_ROOT).IsValid():
            UsdGeom.Xform.Define(stage, HELD_ROOT)
            HeldBerry.mat_stem = rigmod._create_simple_material(stage, f"{HELD_ROOT}/MatStem", (0.18, 0.55, 0.18), 0.75)
            HeldBerry.mat_fruit = rigmod._create_simple_material(stage, f"{HELD_ROOT}/MatFruit", (0.85, 0.10, 0.12), 0.45)
            HeldBerry.phys = rigmod._create_plant_physics_material(stage, f"{HELD_ROOT}/PhysMatPlant")
        xf = UsdGeom.Xform.Define(stage, self.path)
        x = UsdGeom.Xformable(xf.GetPrim())
        x.ClearXformOpOrder()
        x.AddTranslateOp().Set(Gf.Vec3d(-1.0 - 0.05 * (index % 20), 1.0 + 0.05 * (index // 20), -0.3))  # 치워 둔 자리
        x.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Quatf(1, 0, 0, 0))
        rb = UsdPhysics.RigidBodyAPI.Apply(xf.GetPrim())
        rb.CreateKinematicEnabledAttr().Set(True)
        rb.CreateRigidBodyEnabledAttr().Set(False)
        prb = PhysxSchema.PhysxRigidBodyAPI.Apply(xf.GetPrim())  # 감쇠·반복 횟수는 지그의 lower_harvested와 같은 값
        prb.CreateLinearDampingAttr().Set(1.0)
        prb.CreateAngularDampingAttr().Set(1.5)
        prb.CreateSolverPositionIterationCountAttr().Set(32)
        prb.CreateSolverVelocityIterationCountAttr().Set(4)
        UsdPhysics.MassAPI.Apply(xf.GetPrim()).CreateMassAttr().Set(ARGS.fruit_mass + 0.004)
        UsdGeom.Imageable(xf.GetPrim()).MakeInvisible()

        stem = UsdGeom.Cylinder.Define(stage, f"{self.path}/stem_geom")
        stem.CreateRadiusAttr().Set(0.0016)
        stem.CreateHeightAttr().Set(self.STEM_LEN)
        stem.CreateAxisAttr().Set("Z")
        sx = UsdGeom.Xformable(stem.GetPrim())
        sx.ClearXformOpOrder()
        sx.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, self.FRUIT_HALF + self.STEM_LEN / 2))
        rigmod._bind_visual(stem.GetPrim(), self.mat_stem)
        rigmod._apply_tight_collision(stem.GetPrim(), self.phys)
        fruit = UsdGeom.Capsule.Define(stage, f"{self.path}/fruit_geom")
        fruit.CreateRadiusAttr().Set(FRUIT_RADIUS)
        fruit.CreateHeightAttr().Set(0.010)
        fruit.CreateAxisAttr().Set("Z")
        rigmod._bind_visual(fruit.GetPrim(), self.mat_fruit)
        rigmod._apply_tight_collision(fruit.GetPrim(), self.phys, contact_offset=0.002)
        self._geoms = (stem.GetPrim(), fruit.GetPrim())
        for g in self._geoms:
            g.GetAttribute("physics:collisionEnabled").Set(False)
        if berry_usd:  # 호태식 딸기 모양 (지그와 같은 방식으로 붙인다)
            from types import SimpleNamespace
            StrawberryRig._attach_realistic_berry_visual(
                SimpleNamespace(stage=stage), parent_path=self.path, collider_prim=fruit.GetPrim(),
                calyx_local_z=float(self.FRUIT_HALF), berry_usd_path=berry_usd, mat_calyx=self.mat_stem)

    def put_between_pads(self, t_world_grasp: np.ndarray) -> None:
        """자른 직후와 같은 위치에 세로로 놓고 키네마틱으로 켠다 (줄기 조각 윗면이 패드 중심보다 5.6 mm 위)."""
        top = t_world_grasp[:3, 3] + np.array([0.0, 0.0, self.PAD_BELOW_STEM_TOP])
        center = top - np.array([0.0, 0.0, self.STEM_LEN + self.FRUIT_HALF])
        prim = self.stage.GetPrimAtPath(self.path)
        prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*[float(v) for v in center]))
        prim.GetAttribute("xformOp:orient").Set(Gf.Quatf(1, 0, 0, 0))
        for g in self._geoms:
            g.GetAttribute("physics:collisionEnabled").Set(True)
        prim.GetAttribute("physics:kinematicEnabled").Set(True)
        prim.GetAttribute("physics:rigidBodyEnabled").Set(True)
        UsdGeom.Imageable(prim).MakeVisible()

    def let_go(self) -> None:
        """패드가 문 뒤: 동역학 강체로 바꾼다."""
        prim = self.stage.GetPrimAtPath(self.path)
        prim.GetAttribute("physics:velocity").Set(Gf.Vec3f(0, 0, 0))
        prim.GetAttribute("physics:angularVelocity").Set(Gf.Vec3f(0, 0, 0))
        prim.GetAttribute("physics:kinematicEnabled").Set(False)

    def get_active_fruit_world_pos(self) -> np.ndarray:
        return world_matrix(self.stage, self.path)[:3, 3]


def freeze(stage, root: str) -> int:
    """root 아래의 차체를 세워 둔 상태로 만든다: 관절 묶음(articulation) 루트를 떼고, 관절을 끄고, 강체를 키네마틱으로.
    충돌체는 그대로 남는다 → 팔이 닿으면 접촉으로 잡힌다. 반환: 키네마틱으로 바꾼 강체 수."""
    n = 0
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            prim.RemoveAPI(UsdPhysics.ArticulationRootAPI)
            prim.RemoveAPI(PhysxSchema.PhysxArticulationAPI)
        if prim.IsA(UsdPhysics.Joint):
            UsdPhysics.Joint(prim).CreateJointEnabledAttr().Set(False)
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr().Set(True)
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
            n += 1
    return n


def build_robots(stage) -> None:
    """수확 로봇(장착 모델 그대로) + 적재 로봇(world/y_station의 MiR250 + 덱 컨베이어). 두 차체는 세워 둔다."""
    import mir_deck_conveyor  # noqa: PLC0415  (world/y_station)
    import y_station_usd as yu  # noqa: PLC0415
    from y_station_layout import YStationConfig, YStationLayout  # noqa: PLC0415

    if not MOUNTED_USD.is_file():
        raise SystemExit(f"장착 모델이 없다: {MOUNTED_USD}")
    h = UsdGeom.Xform.Define(stage, HARVESTER)
    h.GetPrim().GetReferences().AddReference(str(MOUNTED_USD), "/World")
    h.AddTranslateOp().Set(Gf.Vec3d(*ROBOTS.harvester_xyz))
    for _ in range(30):
        simulation_app.update()
    if not stage.GetPrimAtPath(f"{CARTER}/chassis_link").IsValid():
        raise SystemExit("Nova Carter를 불러오지 못했다 (인터넷 연결 확인: 장착 모델이 NVIDIA 서버의 nova_carter.usd를 참조한다)")
    if not stage.GetPrimAtPath(f"{ROBOT}/link_6").IsValid():
        raise SystemExit(f"M0609를 불러오지 못했다: {MOUNTED_USD}의 참조 경로 확인")
    n_carter = freeze(stage, CARTER)
    # 팔: 차체에 묶인 고정 관절을 월드에 묶는다 (팔 베이스 = 원점) → 지금까지 시험한 고정 베이스 팔과 같은 물리.
    # 차체가 서 있는 1차 범위에서는 같은 것이다. 주행을 붙일 때는 이 부분을 되돌려야 한다.
    root_joint = UsdPhysics.Joint(stage.GetPrimAtPath(f"{ROBOT}/root_joint"))
    root_joint.GetBody0Rel().SetTargets([])
    root_joint.GetLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    root_joint.GetLocalRot0Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    # ⚠ 팔 링크에는 PhysxContactReportAPI를 붙이지 않는다: 붙이면 link_2의 모양이 화면에서 갱신되지 않는다
    #   (Isaac 5.1, 12-14 실측. 물리는 정상인데 위팔이 한 자세로 굳어 팔이 떠 보인다). 접촉은 차체·덱 강체 쪽에서 보고받는다.
    base = world_matrix(stage, f"{ROBOT}/base_link")[:3, 3]
    assert np.allclose(base, 0.0, atol=1e-4), f"팔 베이스가 원점이 아니다: {base}"

    cfg = YStationConfig(crate_rest_x=-ROBOTS.crate_rest)
    assert abs(cfg.lane_z - ROBOTS.lane_z) < 1e-9 and abs(cfg.robot_len - ROBOTS.loader_len) < 1e-9, "world/y_station 치수가 바뀜"
    layout = YStationLayout(cfg)
    mats = {"belt": yu._physics_material(stage, "/World/PhysMat/Belt", 1.0, 0.9),
            "wall": yu._physics_material(stage, "/World/PhysMat/Wall", 0.1, 0.05)}
    out_dir = HERE / "out"
    out_dir.mkdir(parents=True, exist_ok=True)
    info = mir_deck_conveyor.build_robot(stage, LOADER, layout, ROBOTS.loader_dock_xyz, ROBOTS.loader_yaw_deg, mats,
                                         mir="auto", layer_dir=str(out_dir), asset_dir=str(out_dir))
    for _ in range(10):
        simulation_app.update()
    n_loader = freeze(stage, LOADER)
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    cx = bc.ComputeWorldBound(stage.GetPrimAtPath(f"{CARTER}/chassis_link")).ComputeAlignedRange()
    wx = max(bc.ComputeWorldBound(stage.GetPrimAtPath(f"{CARTER}/{w}")).ComputeAlignedRange().GetMax()[0] for w in ("wheel_left", "wheel_right"))
    lx = bc.ComputeWorldBound(stage.GetPrimAtPath(info["mir_prim"])).ComputeAlignedRange()
    mx = bc.ComputeWorldBound(stage.GetPrimAtPath(f"{LOADER}/Module")).ComputeAlignedRange()
    print(f"장면 확인 (팔 기준 x, m): 수확 로봇 차체 {cx.GetMin()[0]:.3f} ~ {cx.GetMax()[0]:.3f}, 바퀴 앞 끝 {wx:.3f} | "
          f"적재 로봇 차체 {lx.GetMin()[0]:.3f} ~ {lx.GetMax()[0]:.3f}, 덱 모듈 {mx.GetMin()[0]:.3f} ~ {mx.GetMax()[0]:.3f} "
          f"(높이 {mx.GetMin()[2] - ROBOTS.ground_z:.3f} ~ {mx.GetMax()[2] - ROBOTS.ground_z:.3f})")
    print(f"두 로봇: 수확 로봇 차체 강체 {n_carter}개, 적재 로봇({info['mir']}) 강체 {n_loader}개를 세워 둠. "
          f"로봇 간격 {ROBOTS.robot_gap * 100:.1f} cm + 상자가 덱 안쪽으로 {ROBOTS.crate_inset * 100:.1f} cm "
          f"= 상자까지 간격 {ROBOTS.crate_gap * 100:.1f} cm")


def build_crate(stage) -> None:
    """호태식 빈 상자 + crate_asset 충돌 조각. 덱에 잠긴 상태로 보고 키네마틱으로 둔다."""
    crate_asset.add_crate(stage, CRATE, L.crate_bottom_xyz(LAYOUT), 0.0, mass=0.6, full=False,
                          layer_dir=str(HERE / "out") if ROBOTS else str(BOX_DIR), box_dir=BOX_DIR)
    root = stage.GetPrimAtPath(CRATE)
    UsdPhysics.RigidBodyAPI(root).GetKinematicEnabledAttr().Set(True)
    usd = crate_asset.find_box_usd(False, BOX_DIR)
    model = stage.GetPrimAtPath(f"{CRATE}/Model")
    if usd is not None and model.IsValid():
        # 메모리 stage에서는 상대경로 참조가 풀리지 않으므로 절대경로로 다시 건다. 원본의 정적 충돌체는 끈다.
        model.GetReferences().SetReferences([Sdf.Reference(str(usd))])
        simulation_app.update()
        for prim in Usd.PrimRange(model):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
                if prim.IsA(UsdGeom.Mesh):
                    UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    PhysxSchema.PhysxContactReportAPI.Apply(root).CreateThresholdAttr().Set(0.0)
    if ROBOTS:  # 상자는 적재 로봇 덱 벨트 위에 있다
        return
    # 상자 받침 (모양만)
    x, y, z = L.crate_bottom_xyz(LAYOUT)
    deck = UsdGeom.Cube.Define(stage, "/World/CrateDeck")
    deck.CreateSizeAttr().Set(1.0)
    dxf = UsdGeom.Xformable(deck.GetPrim())
    dxf.ClearXformOpOrder()
    dxf.AddTranslateOp().Set(Gf.Vec3d(x, y, z - 0.01 - 0.001))
    dxf.AddScaleOp().Set(Gf.Vec3f(0.80, 0.58, 0.02))
    deck.CreateDisplayColorAttr([Gf.Vec3f(0.85, 0.78, 0.25)])


def world_matrix(stage, path: str) -> np.ndarray:
    """prim의 월드 변환 (열 벡터 규약 4×4)."""
    m = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(stage.GetPrimAtPath(path))
    out = np.array(m, dtype=float).T
    for k in range(3):  # 스케일이 섞여 있어도 회전만 남긴다
        out[:3, k] /= max(np.linalg.norm(out[:3, k]), 1e-12)
    return out


# ---------------------------------------------------------------------------
# 시뮬레이션 진행
# ---------------------------------------------------------------------------
class Sim:
    def __init__(self, stage) -> None:
        self.stage = stage
        self.timeline = omni.timeline.get_timeline_interface()
        self.physx = get_physx_interface()
        self.time = 0.0
        self.steps = 0
        self.cutter = None  # 지금 자르는 딸기의 절단기 (수확 중에만)
        self.cut_event = None
        self.probe = None  # 진단용: 6스텝마다 부르는 함수
        self.q = np.zeros(6)
        self.finger = 0.0
        self.crate_contacts: dict[str, dict] = {}
        self.body_contacts: dict[str, int] = {}  # (--robots) "loader:<팔 부품>" / "carter:<팔 부품>" → 실제로 닿은 횟수
        self._contact_sub = None
        self.contact_ok = False

    def start(self) -> None:
        self.set_targets(self.q, self.finger)
        self.timeline.play()
        try:
            from omni.physx import get_physx_simulation_interface
            self._contact_sub = get_physx_simulation_interface().subscribe_contact_report_events(self._on_contact)
            self.contact_ok = True
        except Exception as e:  # noqa: BLE001
            print(f"[접촉 보고] 쓸 수 없음 ({e!r}) → 로봇 ↔ 상자 접촉은 재지 않는다")
        for _ in range(10):
            self.step()

    def _on_contact(self, headers, data) -> None:
        """로봇 ↔ 상자 접촉. PhysX는 접촉 여유(contactOffset) 안에 들어오기만 해도 보고하므로,
        실제로 닿았는지는 간격(separation ≤ 0)과 충격량으로 본다."""
        from pxr import PhysicsSchemaTools
        for h in headers:
            a, b = str(PhysicsSchemaTools.intToSdfPath(h.actor0)), str(PhysicsSchemaTools.intToSdfPath(h.actor1))
            if ROBOTS and (a.startswith(ROBOT) != b.startswith(ROBOT)):
                arm, env = (a, b) if a.startswith(ROBOT) else (b, a)
                kind = "loader" if env.startswith(LOADER) else "carter" if env.startswith(CARTER) else None
                part = arm[len(ROBOT) + 1:].split("/")[0]
                if kind and not (kind == "carter" and part == "base_link"):  # 팔 베이스는 받침대 위에 놓여 있다
                    if any(float(data[k].separation) <= 0.0 or np.linalg.norm(list(data[k].impulse)) > 0.0
                           for k in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data)):
                        self.body_contacts[f"{kind}:{part}"] = self.body_contacts.get(f"{kind}:{part}", 0) + 1
            other = b if a.startswith(CRATE) else a if b.startswith(CRATE) else None
            if not other or not other.startswith(ROBOT):
                continue
            name = other[len(ROBOT) + 1:].split("/")[0]
            rec = self.crate_contacts.setdefault(name, {"near": 0, "touch": 0, "min_gap_mm": None, "max_impulse": 0.0})
            rec["near"] += 1
            touched = False
            for k in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                c = data[k]
                gap = float(c.separation) * 1000
                rec["min_gap_mm"] = round(gap if rec["min_gap_mm"] is None else min(rec["min_gap_mm"], gap), 2)
                imp = float(np.linalg.norm([c.impulse[0], c.impulse[1], c.impulse[2]]))
                if imp > rec["max_impulse"]:
                    rec["max_impulse"] = round(imp, 5)
                    rec["at_world"] = [round(float(v), 4) for v in c.position]
                    rec["t"] = round(self.time, 3)
                touched = touched or gap <= 0.0 or imp > 0.0
            rec["touch"] += int(touched)

    def set_targets(self, q, finger: float) -> None:
        for name, v in zip(ARM_JOINTS, q):
            jp = self.stage.GetPrimAtPath(f"{ROBOT}/joints/{name}")
            jp.GetAttribute("drive:angular:physics:targetPosition").Set(math.degrees(float(v)))
        fj = self.stage.GetPrimAtPath(f"{ROBOT}/joints/finger_joint")
        fj.GetAttribute("drive:angular:physics:targetPosition").Set(math.degrees(float(finger)))
        self.q, self.finger = np.asarray(q, dtype=float).copy(), float(finger)

    def step(self) -> None:
        if not simulation_app.is_running():
            raise SystemExit("창이 닫힘")
        self.physx.update_simulation(DT, 0.0)
        self.physx.update_transformations(True, True, True, False)
        self.time += DT
        self.steps += 1
        if self.cutter is not None and self.cut_event is None:
            self.cut_event = self.cutter.step(self.time)
        if self.probe is not None and self.steps % 6 == 0:
            self.probe()
        if self.steps % (20 if ARGS.headless else 2) == 0:
            simulation_app.update()

    def run(self, seconds: float) -> None:
        for _ in range(max(1, int(round(seconds / DT)))):
            self.step()

    def ramp(self, q_to, finger_to: float, seconds: float) -> None:
        q0, f0 = self.q.copy(), self.finger
        n = max(1, int(round(seconds / DT)))
        for k in range(1, n + 1):
            a = k / n
            self.set_targets(q0 + (np.asarray(q_to) - q0) * a, f0 + (finger_to - f0) * a)
            self.step()

    # 실제 자세 (USD에서 읽는다)
    def link6(self) -> np.ndarray:
        return world_matrix(self.stage, f"{ROBOT}/link_6")

    def grasp_frame(self) -> np.ndarray:
        return self.link6() @ ARM.tcp

    def tool_lowest(self, t_world_seat: np.ndarray) -> dict:
        """집게 부품의 가장 낮은 점 (상자 바닥 기준 높이 [mm], 월드 축 경계 상자) 과 파지점 높이. 놓는 자세에서 부른다."""
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide, UsdGeom.Tokens.proxy])
        seat_z = float(t_world_seat[2, 3])  # 상자는 수평으로 놓여 있다
        low = {}
        for prim in self.stage.GetPrimAtPath(ROBOT).GetChildren():
            name = prim.GetName()
            if not any(k in name for k in ("finger", "knuckle", "pad", "blade", "nipper", "tip")):
                continue
            rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
            if not rng.IsEmpty():
                low[name] = round((float(rng.GetMin()[2]) - seat_z) * 1000, 1)
        g = self.grasp_frame()
        return {"grasp_point_mm": round((float(g[2, 3]) - seat_z) * 1000, 1),
                "tilt_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, -float(g[2, 2]))))), 1),
                "lowest_parts_mm": dict(sorted(low.items(), key=lambda kv: kv[1])[:4])}

    def grasp_error(self) -> dict:
        """명령한 파지 자세(FK)와 실제 파지 자세의 차이: 위치 [mm], 회전 [°]."""
        want, got = ARM.fk(self.q), self.grasp_frame()
        cos = (np.trace(want[:3, :3].T @ got[:3, :3]) - 1.0) / 2.0
        return {"grasp_pos_err_mm": [round(float(v) * 1000, 1) for v in want[:3, :3].T @ (got[:3, 3] - want[:3, 3])],
                "grasp_rot_err_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, float(cos))))), 2)}

    def track_error(self) -> float:
        """명령한 관절각의 FK와 실제 손목(link_6) 위치의 차이."""
        want = ARM.fk(self.q) @ np.linalg.inv(ARM.tcp)
        return float(np.linalg.norm(want[:3, 3] - self.link6()[:3, 3]))


class IsaacExecutor:
    """PlaceSequence의 ArmExecutor: 계획된 관절 경유점을 스텝마다 나눠 구동 목표로 넣는다."""

    def __init__(self, sim: Sim, berry_pos, tol: float, seat) -> None:
        self.sim, self.berry_pos, self.tol, self.seat = sim, berry_pos, tol, seat
        self.tool_low: dict = {}
        self.log: list[dict] = []
        self.max_track = 0.0
        self.waits = 0
        self.moves = 0

    def _note(self, event: str) -> None:
        hang = L.hang_report(L.to_frame(self.sim.grasp_frame(), self.berry_pos()))
        self.log.append({"event": event, "t": round(self.sim.time, 3), **{k: round(v, 4) for k, v in hang.items()}})
        if event == "느린 하강 끝":
            self.tool_low = self.sim.tool_lowest(self.seat())

    def current_joints(self):
        return self.sim.q.copy()

    def _follow(self, q_path, duration: float) -> bool:
        for q in L.sample_joint_path(self.sim.q, q_path, duration, DT):
            self.sim.set_targets(q, self.sim.finger)
            self.sim.step()
        err = self.sim.track_error()
        for _ in range(60):  # 따라붙을 시간 0.5 s
            if err <= 0.003:
                break
            self.sim.step()
            err = self.sim.track_error()
        self.max_track = max(self.max_track, err)
        if err > self.tol:
            print(f"    [실행기] 손목 위치 오차 {err * 1000:.1f} mm > {self.tol * 1000:.0f} mm")
            return False
        return True

    def _move(self, q_path, duration: float) -> bool:
        ok = self._follow(q_path, duration)
        self.moves += 1
        # PlaceSequence가 부르는 순서: 후퇴, 촬영 자세로, 이송, 빠른 하강, 느린 하강, 상승
        names = ("후퇴 끝", "촬영 자세 도착", "이송 끝", "빠른 하강 끝", "느린 하강 끝", "상승 끝")
        self._note(names[self.moves - 1] if self.moves <= len(names) else f"이동 {self.moves}")
        return ok

    def move_joints(self, q_path, duration: float) -> bool:
        return self._move(q_path, duration)

    def move_linear(self, q_path, duration: float, tcp_speed: float) -> bool:
        return self._move(q_path, duration)

    def gripper(self, mode: str, finger_joint) -> bool:
        if mode == GRIP_RELEASE:
            self._note("놓기 직전")
            self.sim.ramp(self.sim.q, float(finger_joint), 0.3)
        else:
            self._note("완전 개방 직전")
            self.sim.ramp(self.sim.q, 0.0, 0.4)
        return True

    def wait(self, seconds: float) -> None:
        self.sim.run(seconds)
        self.waits += 1
        self._note({1: "촬영 자세", 2: "구역 위 대기", 3: "놓은 뒤", 4: "완전 개방 뒤"}.get(self.waits, f"대기 {self.waits}"))

    def stop(self) -> None:
        self.sim.set_targets(self.sim.q, self.sim.finger)


class DemoServices:
    """PlaceSequence의 PlaceServices: 상자 자세·측정은 Isaac 정답값, 구역 선택은 strawberry_crate의 장부 그대로."""

    def __init__(self, sim: Sim, placed_centers) -> None:
        self.sim, self.placed_centers = sim, placed_centers
        setup = load_crate_setup(CRATE_PKG / "config", "robot_a")
        sel = setup.selector_cfg
        side = sel["robots"]["robot_a"]  # 팔이 상자 −X 끝 쪽 (세로 배치)
        selector = ZoneSelector.for_robot(setup.grid, int(side["camera_side"]), int(side["arm_side"]),
                                          params_from_config(sel), bool(sel.get("far_column_first", False)))
        self.grid = setup.grid
        self.crate = setup.crate
        self.cells = [(z.cell.xmin, z.cell.xmax, z.cell.ymin, z.cell.ymax) for z in self.grid.zones]
        self.book = ZoneBook("robot_a", selector, lambda: self.sim.time)
        self.dims = crate_asset.load_dims(BOX_DIR)
        self.last_heights: tuple[list[float], list[float]] = ([], [])
        self._publish("BASELINE")  # 빈 상자 점검 (T0)

    def crate_pose(self):
        return L.seat_from_bottom(world_matrix(self.sim.stage, CRATE), self.dims.floor_t)

    def _publish(self, reason: str) -> None:
        # 높이맵(HeightMapper)과 같은 5 mm 격자, 같은 min_fill_height. 딸기는 실제 모양(캡슐 + 줄기)·실제 자세로 본다
        peak, mean = L.zone_heights(self.placed_centers(self.crate_pose()), FRUIT_RADIUS, self.cells,
                                    min_fill_height=0.008)
        self.last_heights = (peak, mean)
        self.book.update_map(map_view(self.sim.time, CRATE_ID, reason, True, False, peak, mean,
                                      grid_hash=self.grid.grid_hash))
        for w in self.book.warnings:
            print(f"    [장부] {w}")
        self.book.warnings.clear()

    def measure(self, task_id: str) -> Measurement:
        self._publish("PRE_SELECT")
        return Measurement(True)

    def reserve(self, task_id: str, allow_blind: bool) -> Reservation:
        r = self.book.reserve(CRATE_ID, task_id, allow_blind=allow_blind)
        if not r.success:
            return Reservation(False, error_code=r.error_code, message=r.message)
        return Reservation(True, r.token, r.zone_id, tuple(r.place_point), float(r.grasp_height), float(r.yaw),
                           bool(r.blind), message=r.message)

    def release(self, token: str, unreachable: bool) -> None:
        self.book.release(token, unreachable)

    def commit(self, token: str, result: str) -> None:
        self.book.commit(token, OCCUPIED if result == PLACED else QUARANTINED)


# ---------------------------------------------------------------------------
# 수확 (문혁 시험과 같은 순서)
# ---------------------------------------------------------------------------
class SettledCutter:
    """소프트웨어 절단 (문혁 dynamic_split과 같은 방식: 조건이 맞으면 StrawberryRig.split_at_world_z로 줄기를 둘로 나눈다).

    문혁 DynamicSplitCutter의 조건(손가락이 절단 각도 이상, 칼날 중점이 줄기에서 18 mm 안, 자르는 높이 = 칼날 중점)에
    "손가락이 멈췄다"를 하나 더한다. 패드는 약 1.13 rad에서 줄기에 막 닿기 시작하므로, 절단 각도(1.13)를 넘자마자 자르면
    스펀지 패드가 눌리기 전이라 딸기가 그대로 떨어진다. 패드가 다 문 뒤(손가락 정지)에 자른다.
    """

    RADIAL_MAX = 0.018  # 문혁 것과 같은 값
    SETTLE_STEPS = 18  # 손가락 각도가 이 스텝 수(0.15 s) 동안 0.002 rad 안에서 머물면 멈춘 것으로 본다

    def __init__(self, sim: "Sim", rig, cut_angle: float) -> None:
        self.sim, self.rig, self.cut_angle = sim, rig, cut_angle
        self._blade = create_cutter(sim.stage, ROBOT, rig, "dynamic_split", cut_angle_rad=cut_angle)  # 손가락 각도·칼날 위치
        self.event = None
        self._recent: list[float] = []

    def finger_rad(self) -> float:
        return float(self._blade.get_finger_rad())

    def stem_in_grasp(self) -> np.ndarray:
        return L.to_frame(self.sim.grasp_frame(), world_matrix(self.sim.stage, self.rig.whole_prim_path)[:3, 3])

    def blade_to_stem(self) -> tuple[float, float, float]:
        """칼날 중점을 줄기 좌표로: (줄기 축에서 떨어진 거리, 줄기 축 방향 위치, 월드 높이)."""
        blade = self._blade.get_blade_midpoint_world()
        local = L.to_frame(world_matrix(self.sim.stage, self.rig.whole_prim_path), blade)
        return float(math.hypot(local[0], local[1])), float(local[2]), float(blade[2])

    def step(self, sim_time: float):
        if self.event is not None:
            return None
        q = self.finger_rad()
        self._recent.append(q)
        del self._recent[:-self.SETTLE_STEPS]
        if q < self.cut_angle or len(self._recent) < self.SETTLE_STEPS or max(self._recent) - min(self._recent) > 0.002:
            return None
        radial, along, cut_z = self.blade_to_stem()
        if radial > self.RADIAL_MAX or abs(along) > self.rig.stem_length * 0.5 + 0.004:
            return None
        upper, lower = self.rig.split_at_world_z(cut_z)
        self.event = {"t": round(sim_time, 3), "finger_rad": round(q, 3), "blade_to_stem_mm": round(radial * 1000, 1),
                      "upper_mm": round(upper * 1000, 1), "lower_mm": round(lower * 1000, 1)}
        return self.event


def harvest(sim: Sim, rig, stem) -> dict:
    poses = L.harvest_poses(stem, LAYOUT)
    found = [r.q for r in (solve_ik(ARM, poses[0], [seed]) for seed in L.harvest_seeds(stem, LAYOUT.approach_yaw)) if r.success]
    q_first = L.least_wrist_twist(found) if found else None
    path = ik_path(ARM, poses[1:], q_first) if q_first is not None else None
    if path is None:
        return {"ok": False, "why": "수확 자세 IK 실패"}
    sim.cutter, sim.cut_event = SettledCutter(sim, rig, ARGS.cut_angle), None
    # 접근 시작점으로: 팔을 접은 뒤 1번 관절만 돌린다 (남은 줄기를 쓸지 않게). 속도는 관절 속도 제한의 절반.
    q_prev = sim.q.copy()
    for q in L.swing_waypoints(q_prev, q_first):
        seconds = max(0.6 / ARGS.speed, float(np.max(np.abs(q - sim.q) / (min(0.5 * ARGS.speed, 1.0) * ARM.velocity))))
        sim.ramp(q, APPROACH_FINGER, seconds)
    sim.run(0.25)
    if sim.track_error() > ARGS.track_tol:
        return {"ok": False, "why": f"접근 시작점에 가지 못함 (손목 위치 오차 {sim.track_error() * 1000:.0f} mm)"}
    for q in path:  # 1 cm씩 직선 접근
        sim.ramp(q, APPROACH_FINGER, 0.125)
    sim.run(0.17)
    q_cut = path[-1]
    if ARGS.trace:
        def probe(rig=rig):
            g = sim.grasp_frame()
            pads = []
            for side in ("left", "right"):
                m = world_matrix(sim.stage, f"{ROBOT}/{side}_grip_pad")
                pads.append(np.round(L.to_frame(g, m[:3, 3]) * 1000, 1))
            b = L.to_frame(g, rig.get_active_fruit_world_pos())
            st = L.to_frame(g, world_matrix(sim.stage, rig.whole_prim_path)[:3, 3])
            print(f"      t={sim.time:6.3f} cut={sim.cut_event is not None} finger={sim.cutter.finger_rad() if sim.cutter else -1:.3f} "
                  f"padL={pads[0]} padR={pads[1]} stem={np.round(st * 1000, 1)} berry={np.round(b * 1000, 1)}")
        sim.probe = probe
    sim.ramp(q_cut, PREGRASP_FINGER, 0.75)  # 선파지
    sim.run(0.2)
    sim.ramp(q_cut, GRASP_FINGER, 0.75)  # 절단
    sim.run(0.3)
    for _ in range(60):  # 손가락이 다 닫힐 때까지 (최대 0.5 s)
        if sim.cut_event is not None:
            break
        sim.step()
    if ARGS.trace:
        sim.run(0.15)
    cutter, sim.cutter, sim.probe = sim.cutter, None, None
    info = {"finger_rad": round(cutter.finger_rad(), 3), "track_error_mm": round(sim.track_error() * 1000, 1),
            **sim.grasp_error(), "stem_in_grasp_mm": [round(float(v) * 1000, 1) for v in cutter.stem_in_grasp()],
            "blade_to_stem_mm": round(cutter.blade_to_stem()[0] * 1000, 1)}
    if sim.cut_event is None:
        return {"ok": False, "why": "절단되지 않음", **info}
    sim.run(0.25)  # 잘린 줄기가 패드에 자리 잡을 시간
    hang = L.hang_report(L.to_frame(sim.grasp_frame(), rig.get_active_fruit_world_pos()))
    return {"ok": True, "cut": sim.cut_event, **info, "hang_after_cut": {k: round(v, 4) for k, v in hang.items()}}


def hold(sim: Sim, berry: HeldBerry) -> dict:
    """수확 대신: 자르는 자세와 같은 손 자세에서 딸기를 패드 사이에 두고 닫는다."""
    stem = L.stem_positions(HOLD_LAYOUT, 1)[0]
    pose = L.cut_grasp_pose(stem, HOLD_LAYOUT.approach_dir)
    found = [r.q for r in (solve_ik(ARM, pose, [seed]) for seed in L.harvest_seeds(stem, HOLD_LAYOUT.approach_yaw)) if r.success]
    if not found:
        return {"ok": False, "why": "쥐는 자세 IK 실패"}
    q_hold = L.least_wrist_twist(found)
    for q in L.swing_waypoints(sim.q, q_hold):
        seconds = max(0.6 / ARGS.speed, float(np.max(np.abs(q - sim.q) / (min(0.5 * ARGS.speed, 1.0) * ARM.velocity))))
        sim.ramp(q, APPROACH_FINGER, seconds)
    sim.run(0.25)
    if sim.track_error() > ARGS.track_tol:
        return {"ok": False, "why": f"쥐는 자세에 가지 못함 (손목 위치 오차 {sim.track_error() * 1000:.0f} mm)"}
    berry.put_between_pads(sim.grasp_frame())
    sim.ramp(q_hold, PREGRASP_FINGER, 0.4)
    sim.ramp(q_hold, GRASP_FINGER, 0.5)
    sim.run(0.3)
    berry.let_go()
    sim.run(0.3)
    hang = L.hang_report(L.to_frame(sim.grasp_frame(), berry.get_active_fruit_world_pos()))
    held = hang["side"] < 0.06 and abs(hang["along_tool"]) < 0.06
    return {"ok": held, **({} if held else {"why": "닫았는데 딸기가 손에 없음"}),
            "hang_after_grasp": {k: round(v, 4) for k, v in hang.items()}}


def main() -> int:
    stage, rigs, held = build_stage()
    sim = Sim(stage)
    sim.start()
    stems = [None] * len(held) if held else L.stem_positions(LAYOUT, ARGS.berries)
    items = held if held else rigs
    quiet = len(items) > 5  # 많이 놓을 때는 딸기마다 한 줄만
    done: list = []  # 놓기를 끝낸 딸기 지그

    def placed_centers(t_world_seat):
        """상자 안에 있는 딸기의 모양 (상자 좌표의 구들: 캡슐 + 줄기, 실제 자세)."""
        out = []
        inv = np.linalg.inv(t_world_seat)
        for r in done:
            body = world_matrix(stage, r.path if isinstance(r, HeldBerry) else r.active_fruit_prim_path)
            p = L.to_frame(t_world_seat, body[:3, 3])
            if L.inside_crate(p, services.crate.inner_x, services.crate.inner_y, services.crate.depth):
                out.extend(L.berry_spheres(inv @ body, FRUIT_RADIUS, 0.010, HeldBerry.STEM_LEN, 0.0016))
        return out

    services = DemoServices(sim, placed_centers)
    crate = services.crate
    world_factory = lambda pose: CollisionWorld(ARM, crate_boxes(pose, crate.inner_x, crate.inner_y, crate.depth))  # noqa: E731
    # 이 정차 위치에서 닿지 않는 구역은 처음부터 후보에서 뺀다 (도달 표). 빼지 않으면 먼 열부터 채우는 순서 때문에
    # 첫 딸기가 닿지 않는 구역만 세 번 예약하다가 ARM_IK_FAILED로 끝난다.
    pose0 = services.crate_pose()
    world0 = world_factory(pose0)
    table = build_reach_table(ARM, pose0, [z.center for z in services.grid.zones], services.grid.open_axis,
                              is_free=lambda q: not world0.check(q, with_berry=False, tool_margin=0.003, released=True))
    unreachable = sorted(set(range(len(services.grid.zones))) - set(table.reachable_ids))
    services.book.unreachable.update(unreachable)
    base = PlaceParams()
    k = ARGS.speed
    # 속도 배율은 이 시험에서만 건다 (코어 기본값은 그대로). 가속은 k² (같은 경로를 1/k 시간에 가도록).
    params = PlaceParams(crate_depth=crate.depth, joint_speed_scale=min(base.joint_speed_scale * k, 1.0),
                         retreat_speed=base.retreat_speed * k, descend_speed=base.descend_speed * k,
                         ascend_speed=base.ascend_speed * k, tcp_accel=base.tcp_accel * k * k)
    print(f"\n배치: 상자 자리(팔 기준) {np.round(services.crate_pose()[:3, 3], 3)}, 딸기 {len(items)}개, "
          f"구역 {len(services.cells)}개, 채우는 순서 {list(services.book.selector.order)}")
    tilt = {z.zone_id: round(math.degrees(z.tilt)) for z in table.zones if z.reachable}
    print(f"도달 표: 닿는 구역 {len(table.reachable_ids)}/{len(services.grid.zones)}, 기울기(°) {tilt}"
          + (f" | 닿지 않아 뺀 구역 {unreachable}" if unreachable else ""))
    sp = services.book.selector.params
    print(f"속도 배율 {k:g}: 관절 {params.joint_speed_scale * 100:.0f} %, 후퇴 {params.retreat_speed:.2f} · 하강 {params.descend_speed:.2f} · "
          f"느린 하강 {params.slow_speed:.2f} · 상승 {params.ascend_speed:.2f} m/s")
    print(f"가득 참 기준: 구역 최고 높이 ≥ {sp.zone_full_height * 1000:.0f} mm, 채움 기준 높이 {sp.fill_ref_height * 1000:.0f} mm"
          + (f" | --hold: 딸기를 쥐고 시작, 최대 {len(held)}개" if held else ""))

    results = []
    stopped = ""
    for i, (rig, stem) in enumerate(zip(items, stems)):
        if held:
            h = hold(sim, rig)
        else:
            print(f"\n===== 딸기 {i + 1}/{len(items)} (줄기 {np.round(stem, 3)}) =====")
            h = harvest(sim, rig, stem)
        if not quiet or not h["ok"]:
            print(f"  {'쥐기' if held else '수확'}: {h}")
        entry = {"berry": i, "hold" if held else "harvest": h}
        results.append(entry)
        if not h["ok"]:
            sim.ramp(sim.q, 0.0, 0.3)
            sim.run(0.5)
            continue
        berry_pos = rig.get_active_fruit_world_pos
        executor = IsaacExecutor(sim, berry_pos, ARGS.track_tol, services.crate_pose)
        seq = PlaceSequence(ARM, services, executor, params, world_factory, shoot=ShootParams(eyes=L.LONG_SHOOT_EYES))
        sim.crate_contacts.clear()
        sim.body_contacts.clear()
        if ARGS.trace:
            t0 = sim.time

            def probe(rig=rig, t0=t0):
                if sim.time - t0 > 2.0:
                    return
                g = sim.grasp_frame()
                b = L.to_frame(g, rig.get_active_fruit_world_pos())
                e = sim.grasp_error()
                fj = sim.stage.GetPrimAtPath(f"{ROBOT}/joints/finger_joint").GetAttribute("state:angular:physics:position").Get()
                print(f"      t+{sim.time - t0:4.2f} berry(grasp)={np.round(b * 1000, 1)} "
                      f"err={e['grasp_pos_err_mm']} rot={e['grasp_rot_err_deg']}° finger={math.radians(fj or 0.0):.3f}")
            sim.probe = probe
        out = seq.run(f"task-{i:03d}")
        sim.probe = None
        sim.run(1.0)  # 놓인 딸기가 가라앉을 시간
        done.append(rig)

        seat = services.crate_pose()
        p = L.to_frame(seat, berry_pos())
        inside = L.inside_crate(p, crate.inner_x, crate.inner_y, crate.depth)
        landed = L.zone_of(services.cells, float(p[0]), float(p[1])) if inside else -1
        target = services.grid.zones[out.zone_id].center if out.zone_id >= 0 else None
        contacts = None
        if sim.contact_ok:
            contacts = {k: dict(v) for k, v in sim.crate_contacts.items()}
            for v in contacts.values():  # 가장 세게 닿은 점을 상자 좌표로
                if "at_world" in v:
                    v["at_crate_mm"] = [round(float(x) * 1000, 1) for x in L.to_frame(seat, v.pop("at_world"))]
        entry.update({
            "place": {"success": out.success, "error_code": out.error_code, "message": out.message,
                      "zone_id": out.zone_id, "opened": out.opened, "blind": out.blind, "replans": out.replans,
                      "steps": list(out.steps)},
            "hang": executor.log,
            "max_track_error_mm": round(executor.max_track * 1000, 1),
            "tool_at_lowest": executor.tool_low,
            "berry_in_crate_frame_mm": [round(float(v) * 1000, 1) for v in p],
            "berry_inside_crate": bool(inside),
            "landed_zone": landed,
            "offset_from_zone_center_mm": (None if target is None else
                                           [round((float(p[0]) - target[0]) * 1000, 1),
                                            round((float(p[1]) - target[1]) * 1000, 1)]),
            "robot_crate_contacts": contacts,
            "robot_body_contacts": dict(sim.body_contacts) if ROBOTS else None,
        })
        entry["zone_peak_before_mm"] = (None if out.zone_id < 0 or not services.last_heights[0] else
                                        round(services.last_heights[0][out.zone_id] * 1000, 1))
        touch = sum(v["touch"] for v in (contacts or {}).values())
        if quiet:
            off = entry["offset_from_zone_center_mm"]
            print(f"[{i + 1:3d}] t={sim.time:6.1f}s {'OK ' if out.success and inside else 'NG '} 구역 {out.zone_id:2d} → 놓인 곳 {landed:2d} "
                  f"(구역 높이 {entry['zone_peak_before_mm']} mm, 기울기 {executor.tool_low.get('tilt_deg')}°, 손끝 최저 "
                  f"{min(executor.tool_low.get('lowest_parts_mm', {'-': None}).values())} mm) 중심 차 {off} mm, "
                  f"상자 접촉 {touch}건, 다시 계획 {out.replans}" + (f", 차체 접촉 {dict(sim.body_contacts)}" if sim.body_contacts else "") + (f" | {out.error_code} {out.message}" if not out.success else ""))
            if not out.success:
                print(f"        단계: {' → '.join(out.steps)}")
        if not out.success and out.error_code == CRATE_FULL:
            stopped = CRATE_FULL
            sim.ramp(sim.q, 0.0, 0.4)  # 손에 든 딸기는 그 자리에서 놓는다 (상자 교환 요청 상황)
            sim.run(0.5)
            results.pop()
            break
        if quiet:
            continue
        print(f"  놓기: success={out.success} code={out.error_code!r} 구역={out.zone_id} 벌림={out.opened} "
              f"다시 계획={out.replans} {out.message}")
        print(f"        단계: {' → '.join(out.steps)}")
        for row in executor.log:
            print(f"        [{row['event']}] 손끝 방향 {row['along_tool'] * 1000:6.1f} mm, 옆으로 {row['side'] * 1000:5.1f} mm "
                  f"(x {row['side_x'] * 1000:6.1f}, y {row['side_y'] * 1000:6.1f}), 손끝 축과 {row['angle_deg']:5.1f}°")
        print(f"        딸기 위치(상자 좌표) {entry['berry_in_crate_frame_mm']} mm, 상자 안={inside}, 놓인 구역={landed}, "
              f"구역 중심과 차이={entry['offset_from_zone_center_mm']} mm")
        print(f"        가장 낮은 자세: {executor.tool_low}")
        print(f"        손목 위치 오차 최대 {entry['max_track_error_mm']} mm, 로봇 ↔ 상자 접촉={entry['robot_crate_contacts']}")

    services._publish("PRE_SELECT")
    st = services.book.status()
    summary = {
        "unreachable_zones": unreachable,
        "robots": None if not ROBOTS else {"robot_gap": ROBOTS.robot_gap, "crate_rest": ROBOTS.crate_rest,
                                           "crate_inset": ROBOTS.crate_inset, "crate_gap": ROBOTS.crate_gap},
        "layout": {"gap": LAYOUT.gap, "crate_drop": LAYOUT.crate_drop, "crate_seat_in_arm": [round(float(v), 4) for v in services.crate_pose()[:3, 3]]},
        "berries": results,
        "crate": {"loaded_count": st.loaded_count, "fill_ratio": None if math.isnan(st.fill_ratio) else round(st.fill_ratio, 3),
                  "zone_peak_mm": [round(v * 1000, 1) for v in services.last_heights[0]],
                  "zone_mean_mm": [round(v * 1000, 1) for v in services.last_heights[1]]},
        "sim_time_s": round(sim.time, 2),
        "stopped": stopped,
    }
    ok = sum(1 for r in results if r.get("place", {}).get("success") and r.get("berry_inside_crate"))
    print(f"\n===== 결과: {ok}/{len(results)}개가 상자 안에 놓임 | 멈춘 이유: {stopped or '딸기를 다 씀'} | 장부 loaded={st.loaded_count}, "
          f"상태 {st.status}, 채움 비율 {summary['crate']['fill_ratio']}")
    print(f"      구역 최고 높이(mm) {summary['crate']['zone_peak_mm']}")
    print(f"      구역 평균 높이(mm) {summary['crate']['zone_mean_mm']}")
    if held:
        by_zone: dict[int, list[int]] = {}
        for r in results:
            if "place" in r:
                rec = by_zone.setdefault(r["place"]["zone_id"], [0, 0])
                rec[0] += 1
                rec[1] += int(r["landed_zone"] == r["place"]["zone_id"])
        print("      구역별 (놓은 수 / 그 구역에 놓인 수): " + ", ".join(f"{z}: {a}/{b}" for z, (a, b) in sorted(by_zone.items())))
        hits = sum(1 for r in results if any(v["touch"] for v in (r.get("robot_crate_contacts") or {}).values()))
        print(f"      로봇 ↔ 상자 접촉이 있었던 놓기: {hits}건")
    if ROBOTS:
        body: dict[str, int] = {}
        for r in results:
            for k, v in (r.get("robot_body_contacts") or {}).items():
                body[k] = body.get(k, 0) + v
        print(f"      팔 ↔ 적재 로봇·자기 차체 접촉 (부품: 횟수): {body or '없음'}")
    out_path = Path(ARGS.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"저장: {out_path}")

    if ARGS.keep_open and not ARGS.headless:
        print("창을 닫으면 끝난다.")
        while simulation_app.is_running():
            sim.step()
    return 0 if ok == len(results) else 1


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    except Exception:  # noqa: BLE001  (close()가 프로세스를 바로 끝내므로 먼저 찍는다)
        import traceback
        traceback.print_exc(file=sys.stdout)
    finally:
        simulation_app.close()
    sys.exit(code)
