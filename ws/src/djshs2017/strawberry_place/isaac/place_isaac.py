"""place_demo.py 의 Isaac 쪽 부품 (장면 만들기, 물리 진행, 팔 실행기, 수확). 다른 스크립트에서도 불러 쓴다.

쓰는 법: SimulationApp 을 띄운 뒤에 import 하고, configure(...) 로 실행 설정을 넣은 다음 쓴다.
    place_demo.py                          : 팔 베이스 = 월드 원점인 단독 장면 (build_stage)
    world/y_station/isaac_y_station_demo.py: 팀 월드 안의 수확 로봇 (팔 베이스가 원점이 아니다 → t_base)

좌표: 이 모듈의 계산은 전부 "팔 베이스 좌표" 로 한다. world_matrix() 는 팔 베이스 좌표로 바꿔서 돌려주고,
USD 에 쓸 때는 to_world() 로 되돌린다. T_BASE (월드 ← 팔 베이스) 가 단위행렬이면 예전과 완전히 같다.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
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
CRATE = "/World/Crate"
CRATE_ID = "crate-demo-001"
DT = 1.0 / 120.0
PREGRASP_FINGER, APPROACH_FINGER = 1.06, 0.90  # 선파지 / 접근할 때 벌린 각 (17 mm 통로)
FRUIT_RADIUS = 0.015  # 문혁 지그의 딸기 캡슐 반지름
HELD_ROOT = "/World/HeldBerries"

# ----- configure() 가 채우는 것 -----
ARGS = None  # 실행 설정: headless, hold, berries, plain_berry, fruit_mass, stem_flexibility, cut_angle, grasp_finger, speed, track_tol, trace
simulation_app = None
ROBOT = "/World/m0609_rg2_cutter"  # 팔 prim
ROBOTS = None  # L.RobotsLayout (두 로봇 배치) 또는 None
LAYOUT = None  # L.DemoLayout
HOLD_LAYOUT = None
GRASP_FINGER = 1.165  # 절단·파지할 때 finger_joint 목표
T_BASE = np.eye(4)  # 월드 ← 팔 베이스
T_BASE_INV = np.eye(4)
MORE: list = []  # 적재 로봇이 더 있을 때: [(L.RobotsLayout, 적재 로봇 prim, 상자 prim), ...]. 접촉 집계는 이름 앞부분으로 하므로
#                    prim 이름은 LOADER · CRATE 로 시작하게 짓는다 (예: /World/LoaderB, /World/CrateB)
STEP_HOOK = None  # 물리 한 칸을 대신 진행하는 함수 (다른 스크립트의 진행 방식에 맞출 때). None = 직접 진행


def configure(args, app, layout, hold_layout=None, robots=None, robot_path: str | None = None, crate_path: str | None = None,
              loader_path: str | None = None, carter_path: str | None = None, t_base=None, step_hook=None, dt: float | None = None,
              more=None) -> None:
    """실행 설정을 넣는다. 장면을 만들거나 Sim 을 쓰기 전에 한 번 부른다."""
    global ARGS, simulation_app, ROBOT, ROBOTS, LAYOUT, HOLD_LAYOUT, GRASP_FINGER, CRATE, LOADER, CARTER, STEP_HOOK, DT, MORE
    MORE = list(more or [])
    ARGS, simulation_app, LAYOUT, ROBOTS = args, app, layout, robots
    HOLD_LAYOUT = hold_layout if hold_layout is not None else layout
    GRASP_FINGER = float(args.grasp_finger)
    ROBOT = robot_path or (f"{HARVESTER}/M0609" if robots else "/World/m0609_rg2_cutter")
    CRATE = crate_path or CRATE
    LOADER = loader_path or LOADER
    CARTER = carter_path or CARTER
    STEP_HOOK = step_hook
    DT = float(dt) if dt else DT
    set_base(np.eye(4) if t_base is None else t_base)


def set_base(t_world_base) -> None:
    global T_BASE, T_BASE_INV
    T_BASE = np.asarray(t_world_base, dtype=float).copy()
    T_BASE_INV = np.linalg.inv(T_BASE)


def to_world(p_base) -> np.ndarray:
    """팔 베이스 좌표의 점 → 월드."""
    return T_BASE[:3, :3] @ np.asarray(p_base, dtype=float)[:3] + T_BASE[:3, 3]


def to_base(p_world) -> np.ndarray:
    """월드의 점 → 팔 베이스 좌표."""
    return T_BASE_INV[:3, :3] @ np.asarray(p_world, dtype=float)[:3] + T_BASE_INV[:3, 3]


def fruit_pos(item) -> np.ndarray:
    """딸기 중심 (팔 베이스 좌표). item = 문혁 지그(StrawberryRig) 또는 HeldBerry."""
    if isinstance(item, HeldBerry):
        return item.get_active_fruit_world_pos()
    return to_base(item.get_active_fruit_world_pos())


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
    for robots, _, crate_path in MORE:
        build_crate(stage, crate_path, robots.demo_layout())

    berry_usd = None if ARGS.plain_berry or not BERRY_USD.is_file() else str(BERRY_USD)
    # 지그의 가지 막대(plant_anchor 의 2.5 × 12 × 2 cm 상자)는 만들지 않는다 (hide_anchor): 줄기 위 3.4 cm 에 혼자 떠 있어서,
    # 팔 뒤쪽(x < 0)에서 딴 딸기는 촬영 자세로 가면서 손가락이 이 막대를 쳐 딸기를 떨어뜨렸다 (12-14 접촉 기록으로 확인).
    # 매다는 점(키네마틱 강체)과 남은 줄기(upper_stub)는 그대로 있다.
    rigs = []
    for i, stem in enumerate([] if ARGS.hold else L.stem_positions(LAYOUT, ARGS.berries)):
        rig = StrawberryRig(stage=stage, cut_mode="dynamic_split", stem_center_world=to_world(stem), fruit_mass=ARGS.fruit_mass,
                            stem_flexibility=ARGS.stem_flexibility, spawn_basket=False, berry_usd_path=berry_usd, hide_anchor=True,  # 가지 막대는 만들지 않는다 (아래 설명)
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
        prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(*[float(v) for v in to_world(center)]))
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

    mats = {"belt": yu._physics_material(stage, "/World/PhysMat/Belt", 1.0, 0.9),
            "wall": yu._physics_material(stage, "/World/PhysMat/Wall", 0.1, 0.05)}
    out_dir = HERE / "out"
    out_dir.mkdir(parents=True, exist_ok=True)
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    cx = bc.ComputeWorldBound(stage.GetPrimAtPath(f"{CARTER}/chassis_link")).ComputeAlignedRange()
    wx = max(bc.ComputeWorldBound(stage.GetPrimAtPath(f"{CARTER}/{w}")).ComputeAlignedRange().GetMax()[0] for w in ("wheel_left", "wheel_right"))
    print(f"장면 확인 (팔 기준 x, m): 수확 로봇 차체 {cx.GetMin()[0]:.3f} ~ {cx.GetMax()[0]:.3f}, 바퀴 앞 끝 {wx:.3f} (세워 둔 강체 {n_carter}개)")
    for robots, loader in [(ROBOTS, LOADER)] + [(r, lp) for r, lp, _ in MORE]:
        cfg = YStationConfig(crate_rest_x=-robots.crate_rest)
        assert abs(cfg.lane_z - robots.lane_z) < 1e-9 and abs(cfg.robot_len - robots.loader_len) < 1e-9, "world/y_station 치수가 바뀜"
        info = mir_deck_conveyor.build_robot(stage, loader, YStationLayout(cfg), robots.loader_dock_xyz, robots.loader_yaw_deg, mats,
                                             mir="auto", layer_dir=str(out_dir), asset_dir=str(out_dir))
        for _ in range(10):
            simulation_app.update()
        n_loader = freeze(stage, loader)
        bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
        lx = bc.ComputeWorldBound(stage.GetPrimAtPath(info["mir_prim"])).ComputeAlignedRange()
        mx = bc.ComputeWorldBound(stage.GetPrimAtPath(f"{loader}/Module")).ComputeAlignedRange()
        print(f"적재 로봇 {loader} ({'앞' if robots.side > 0 else '뒤'}, {'수확 로봇을 등짐' if robots.facing_out else '마주 봄'}, {info['mir']}, 강체 {n_loader}개): "
              f"차체 x {lx.GetMin()[0]:.3f} ~ {lx.GetMax()[0]:.3f}, 덱 모듈 높이 {mx.GetMin()[2] - robots.ground_z:.3f} ~ {mx.GetMax()[2] - robots.ground_z:.3f} | "
              f"로봇 간격 {robots.robot_gap * 100:.1f} cm + 상자가 덱 안쪽으로 {robots.crate_inset * 100:.1f} cm = 상자까지 {robots.crate_gap * 100:.1f} cm")


def build_crate(stage, path: str | None = None, layout=None) -> None:
    """호태식 빈 상자 + crate_asset 충돌 조각. 덱에 잠긴 상태로 보고 키네마틱으로 둔다. 기본 = CRATE 를 LAYOUT 자리에."""
    CRATE, LAYOUT = path or globals()["CRATE"], layout or globals()["LAYOUT"]  # noqa: N806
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
    """prim의 변환 (열 벡터 규약 4×4). 팔 베이스 좌표로 돌려준다 (T_BASE가 단위행렬이면 월드 그대로)."""
    m = UsdGeom.XformCache(Usd.TimeCode.Default()).GetLocalToWorldTransform(stage.GetPrimAtPath(path))
    out = np.array(m, dtype=float).T
    for k in range(3):  # 스케일이 섞여 있어도 회전만 남긴다
        out[:3, k] /= max(np.linalg.norm(out[:3, k]), 1e-12)
    return T_BASE_INV @ out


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
        if STEP_HOOK is None:
            self.physx.update_simulation(DT, 0.0)
            self.physx.update_transformations(True, True, True, False)
        else:
            STEP_HOOK()
        self.time += DT
        self.steps += 1
        if self.cutter is not None and self.cut_event is None:
            self.cut_event = self.cutter.step(self.time)
        if self.probe is not None and self.steps % 6 == 0:
            self.probe()
        if STEP_HOOK is None and self.steps % (20 if ARGS.headless else 2) == 0:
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
                low[name] = round((float(rng.GetMin()[2]) - float(T_BASE[2, 3]) - seat_z) * 1000, 1)  # 팔은 수평으로 서 있다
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

    def __init__(self, sim: Sim, placed_centers, crate_path: str | None = None) -> None:
        self.sim, self.placed_centers = sim, placed_centers
        self.crate_path = crate_path or CRATE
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
        seat = L.seat_from_bottom(world_matrix(self.sim.stage, self.crate_path), self.dims.floor_t)
        # 상자는 앞뒤가 같다. 놓기 계산은 "팔이 상자 −X 끝 쪽" 을 전제로 하므로, 상자 X 축이 팔 쪽을 보고 있으면
        # (적재 로봇이 돌아서 서 있을 때) 자리 좌표를 z 둘레로 180° 돌려서 쓴다
        if float(seat[:2, 0] @ seat[:2, 3]) < 0.0:
            seat = seat @ np.diag([-1.0, -1.0, 1.0, 1.0])
        return seat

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
        local = L.to_frame(world_matrix(self.sim.stage, self.rig.whole_prim_path), to_base(blade))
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


def harvest_reach(stem) -> str:
    """이 자리의 줄기를 딸 수 있는지 미리 본다 (시뮬레이션 없이). 딸 수 있으면 "", 아니면 이유.

    수확 자세 IK(harvest 와 같은 계산)와, 자른 뒤 촬영 자세까지의 길(후퇴 + 식물 쪽 금지 영역)을 확인한다. 상자 충돌은 보지 않는다.
    """
    from strawberry_place.core.place_path import PlanError, plan_approach
    from strawberry_place.core.reachability import ShootParams

    poses = L.harvest_poses(stem, LAYOUT)
    found = [r.q for r in (solve_ik(ARM, poses[0], [seed]) for seed in L.harvest_seeds(stem, LAYOUT.approach_yaw)) if r.success]
    path = ik_path(ARM, poses[1:], L.least_wrist_twist(found)) if found else None
    if path is None:
        return "수확 자세 IK 실패"
    try:
        plan_approach(ARM, L.crate_seat_pose(LAYOUT), path[-1], ShootParams(eyes=L.LONG_SHOOT_EYES))
    except PlanError as e:
        return f"{e.code}: {e.message}"
    return ""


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
            b = L.to_frame(g, fruit_pos(rig))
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
    hang = L.hang_report(L.to_frame(sim.grasp_frame(), fruit_pos(rig)))
    return {"ok": True, "cut": sim.cut_event, **info, "hang_after_cut": {k: round(v, 4) for k, v in hang.items()}}


def hold(sim: Sim, berry: HeldBerry, layout=None) -> dict:
    """수확 대신: 자르는 자세와 같은 손 자세에서 딸기를 패드 사이에 두고 닫는다. layout = 쥐는 자리 (기본 HOLD_LAYOUT)."""
    HOLD_LAYOUT = layout or globals()["HOLD_LAYOUT"]  # noqa: N806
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
