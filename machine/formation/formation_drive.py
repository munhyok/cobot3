"""딸기 하우스 통로에서 [후방 적재 B: MiR250] — [수확 로봇 H: Nova Carter] — [전방 적재 A: MiR250] 대형 주행.

실행:
    # 하우스 씬 (개발용 0~10 m 구간만 포기를 심음)
    ~/isaacsim/python.sh build_scene.py --out out/house_dev.usd --x-range 0 10
    # 통로 1개를 대형으로 주행
    ~/isaacsim/python.sh formation_drive.py --house out/house_dev.usd
    # 로봇이 들어갈 수 있는 통로를 전부 지그재그로
    ~/isaacsim/python.sh formation_drive.py --house out/house_dev.usd --serpentine

구조
    새 stage (메모리)
      sublayer: <house>.usd
      /World/NovaCarter               Isaac 에셋 reference (nova_carter_drive.py 와 같은 방식)
      /World/RobotA, /World/RobotB    robot_a_conveyor.build_robot_a(mir_usd=...) : MiR250 + 컨베이어 모듈 + 상자
    MiR250 USD 는 mir250_asset.py 가 third_party/mir_description 의 URDF 로 만든다 (없으면 자동 생성)

제어 (매 물리 스텝)
    세 로봇의 자세 → nav_utils.FormationCoordinator.step() → 로봇별 (v, w) → DifferentialController → 바퀴 속도
    입력(자세)과 출력(v, w)만 주고받으므로 나중에 ROS 2 의 odom / cmd_vel 로 바꾸기 쉽다.
    적재 로봇의 레인(키네마틱)은 IsaacConveyorRuntime.sync_lane() 으로 모듈을 따라간다.
"""

from __future__ import annotations

import _paths  # noqa: F401  (world / machine / common 폴더를 import 경로에 추가)
import argparse
import math
import sys
from pathlib import Path
from scene_paths import asset_location, export_portable_scene, load_scene_inputs, project_path

HERE = Path(__file__).resolve().parent
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--house", default="out/strawberry_house.usd", help="build_scene.py 로 만든 하우스 USD")
ap.add_argument("--gt", default=None, help="GT json (기본: <house>_gt.json)")
ap.add_argument("--aisle", type=int, default=None, help="시작 통로 번호 (GT aisles[*].aisle)")
ap.add_argument("--serpentine", action="store_true", help="시작 통로부터 끝까지 지그재그로 모든 통로 주행")
ap.add_argument("--beds", default="auto", help="불러올 베드: auto(주행 통로 양옆) | all | 0,1,2")
ap.add_argument("--speed", type=float, default=0.4, help="수확 로봇 통로 주행 속도 [m/s]")
ap.add_argument("--gap", type=float, default=0.10, help="통로 안 로봇 사이 간격 [m]")
ap.add_argument("--asset", default=None, help="Nova Carter USD 경로/URL (기본: Isaac 에셋에서 자동 탐색)")
ap.add_argument("--mir-usd", default=None, help="MiR250 USD (기본: out/mir250.usd, 없으면 URDF 에서 생성)")
ap.add_argument("--yaw-offset", type=float, default=0.0, help="Nova Carter 앞 방향이 +X 가 아닐 때 보정 [deg]")
ap.add_argument("--physics-dt", type=float, default=1.0 / 60.0, help="물리 스텝 [s] (nova_carter_drive.py 와 같은 이유로 60 Hz)")
ap.add_argument("--max-seconds", type=float, default=3600.0, help="시뮬레이션 시간 상한")
ap.add_argument("--save", default=None, help="로봇을 넣은 씬(루트 레이어)을 이 경로로 저장")
ap.add_argument("--headless", action="store_true")
args, _ = ap.parse_known_args()
try:
    HOUSE_PATH, GT_PATH, SCENE_GT = load_scene_inputs(args.house, args.gt)
    if args.asset:
        args.asset = asset_location(args.asset)
    if args.save:
        args.save = str(project_path(args.save))
except (OSError, ValueError) as error:
    ap.error(str(error))

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": args.headless})

# ============================================================
# 2. Isaac 모듈 import (앱을 켠 뒤에)
# ============================================================
import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.robot.wheeled_robots.controllers.differential_controller import DifferentialController  # noqa: E402
from isaacsim.robot.wheeled_robots.robots import WheeledRobot  # noqa: E402
from pxr import Sdf, Usd, UsdGeom  # noqa: E402

sys.path.insert(0, str(HERE))
from mir250_asset import DEFAULT_USD, MIR250, ensure_usd  # noqa: E402
from nav_utils import FollowerConfig, FormationConfig, FormationCoordinator, aisle_route, yaw_from_quat_wxyz  # noqa: E402
from robot_a_conveyor import CrateState, Formation, IsaacConveyorRuntime, RobotAConfig, Role, build_robot_a  # noqa: E402
from robot_usd_utils import NOVA_CARTER_CANDIDATES, find_articulation_root, find_isaac_asset, find_wheels  # noqa: E402

# ============================================================
# 3. 상수
# ============================================================
HARVESTER_PATH = "/World/NovaCarter"
LOADER_PATHS = {"A": "/World/RobotA", "B": "/World/RobotB"}
LOADER_ROLES = {"A": Role.FRONT, "B": Role.REAR}
LOADER_CRATES = {"A": CrateState.EMPTY, "B": CrateState.FILLING}
HARVESTER_LEN = 0.725  # m, Nova Carter
LOG_PERIOD = 5.0  # s


def log(msg: str) -> None:
    print(f"[formation_drive] {msg}", flush=True)


# ============================================================
# 4. 함수
# ============================================================
def beds_to_load(gt: dict, route_aisles: list[int]) -> list[int]:
    if args.beds == "all":
        return list(range(gt["house"]["n_beds"]))
    if args.beds != "auto":
        return [int(v) for v in args.beds.split(",") if v.strip()]
    rows = set()
    for a in gt["aisles"]:
        if a["aisle"] in route_aisles:
            rows.update(r for r, _side in a["serves"])
    return sorted(rows)


def yaw_quat(yaw: float) -> np.ndarray:
    return np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)])  # w, x, y, z


def make_coordinator(route, cfg: RobotAConfig, form: Formation) -> FormationCoordinator:
    offsets = {n: form.robot_center_x(role, cfg) for n, role in LOADER_ROLES.items()}  # A +0.86, B -0.86 (gap 0.10)
    return FormationCoordinator(route, FormationConfig(offsets=offsets), FollowerConfig(v_max=args.speed))


def add_harvester(stage, start) -> tuple:
    asset = find_isaac_asset(NOVA_CARTER_CANDIDATES, args.asset)
    add_reference_to_stage(usd_path=asset, prim_path=HARVESTER_PATH)
    stage.Load(Sdf.Path(HARVESTER_PATH))  # stage 가 LoadNone 이라 에셋 안 payload 도 직접 로드
    art = find_articulation_root(stage, HARVESTER_PATH)
    lj, rj, radius, base_w = find_wheels(stage, HARVESTER_PATH)
    if not (lj and rj and radius and base_w):
        raise RuntimeError(f"Nova Carter 바퀴 정보를 찾지 못함 (joints={lj},{rj} radius={radius} base={base_w})")
    log(f"Nova Carter: {asset}, 바퀴 {lj}/{rj}, 반지름 {radius:.3f} m, 간격 {base_w:.3f} m")
    x, y, yaw = start
    robot = WheeledRobot(prim_path=art, name="harvester", wheel_dof_names=[lj, rj], create_robot=False,
                         position=np.array([x, y, 0.02]), orientation=yaw_quat(yaw + math.radians(args.yaw_offset)))
    ctrl = DifferentialController(name="diff_h", wheel_radius=radius, wheel_base=base_w,
                                  max_linear_speed=args.speed, max_angular_speed=1.0)
    return robot, ctrl


def add_loader(stage, name: str, start, cfg: RobotAConfig, mir_usd: str, max_speed: float) -> tuple:
    x, y, yaw = start
    info = build_robot_a(stage, LOADER_PATHS[name], (x, y, 0.0), math.degrees(yaw), cfg, LOADER_ROLES[name],
                         LOADER_CRATES[name], mir_usd=mir_usd, mir_body_center_x=MIR250.body_center_x)
    art = find_articulation_root(stage, info["mir"])
    lj, rj, radius, base_w = find_wheels(stage, info["mir"])
    if not (lj and rj and radius and base_w):
        raise RuntimeError(f"MiR250 바퀴 정보를 찾지 못함 ({info['mir']})")
    # 자세는 build_robot_a 가 USD 에 이미 넣었으므로 position/orientation 은 주지 않는다
    robot = WheeledRobot(prim_path=art, name=f"loader_{name}", wheel_dof_names=[lj, rj], create_robot=False)
    ctrl = DifferentialController(name=f"diff_{name}", wheel_radius=radius, wheel_base=base_w,
                                  max_linear_speed=max_speed, max_angular_speed=1.0)
    log(f"로봇 {name} (MiR250): {art}, 바퀴 반지름 {radius:.3f} m, 간격 {base_w:.3f} m, 상자 {LOADER_CRATES[name].value}")
    return info, robot, ctrl


def body_pose(robot, center_x: float = 0.0) -> tuple[float, float, float]:
    """로봇 원점 자세 → 차체 중심 자세 (x, y, yaw). MiR 는 원점(구동 바퀴 축)과 차체 중심이 4.5 mm 다르다."""
    p, q = robot.get_world_pose()
    yaw = yaw_from_quat_wxyz(q)
    return float(p[0]) + center_x * math.cos(yaw), float(p[1]) + center_x * math.sin(yaw), yaw


def bumper_gaps(fc: FormationCoordinator, cfg: RobotAConfig) -> dict:
    """경로 방향 차체 사이 간격 [m] (진행 거리 차이 - 반길이 합)."""
    half = HARVESTER_LEN / 2 + cfg.base_len / 2
    return {"A": fc.s["A"] - fc.s["H"] - half, "B": fc.s["H"] - fc.s["B"] - half}


# ============================================================
# 5. main
# ============================================================
def main() -> None:
    house, gt_path, gt = HOUSE_PATH, GT_PATH, SCENE_GT
    h = gt["house"]
    route = aisle_route(gt["aisles"], args.aisle, args.serpentine, front_x=h["x_range"][0] + 1.5)
    route_aisles = [a["aisle"] for a in gt["aisles"] if any(abs(w.y - a["start"][1]) < 1e-6 and w.in_aisle for w in route)]

    cfg = RobotAConfig()
    form = Formation(gap=args.gap, harvester_len=HARVESTER_LEN)
    fc = make_coordinator(route, cfg, form)
    starts = fc.start_poses()
    log(f"경로: 통로 {route_aisles}, 웨이포인트 {len(route)}개, 통로 안 중심 간격 A {fc.cfg.offsets['A']:+.3f} / "
        f"B {fc.cfg.offsets['B']:+.3f} m (회전 구간 +{fc.cfg.turn_extra_gap:.2f} m)")

    # --- stage: 하우스 sublayer + 필요한 베드만 ---
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    stage.SetLoadRules(Usd.StageLoadRules.LoadNone())
    stage.GetRootLayer().subLayerPaths.append(str(house))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    beds = beds_to_load(gt, route_aisles)
    for r in beds:
        stage.Load(Sdf.Path(f"/World/Farm/Row_{r:02d}"))
    log(f"불러온 베드: {beds}")

    # --- 로봇 (World 를 먼저 만들고 그 위에 올린다) ---
    world = World(stage_units_in_meters=1.0, physics_dt=args.physics_dt, rendering_dt=args.physics_dt)
    mir_usd = asset_location(args.mir_usd) if args.mir_usd else str(ensure_usd(DEFAULT_USD))
    log(f"MiR250 USD: {mir_usd}")
    harvester, ctrl_h = add_harvester(stage, starts["H"])
    loader_speed = args.speed * fc.cfg.speed_factor
    loaders = {n: add_loader(stage, n, starts[n], cfg, mir_usd, loader_speed) for n in LOADER_PATHS}
    if args.save:
        export_portable_scene(stage, args.save, gt_path)
        log(f"이동용 로봇 씬 저장: {args.save} (동명의 _assets 폴더·GT·bundle JSON과 함께 이동)")

    world.scene.add(harvester)
    for _info, robot, _ctrl in loaders.values():
        world.scene.add(robot)
    runtime = IsaacConveyorRuntime(world, stage, cfg)
    world.reset()

    robots = {"H": (harvester, ctrl_h, 0.0)} | {n: (r, c, MIR250.body_center_x) for n, (_i, r, c) in loaders.items()}
    yaw_off = {"H": math.radians(args.yaw_offset)}
    t, last_log, reset_needed, settle = 0.0, -LOG_PERIOD, False, 0.0
    worst_err, min_gap = 0.0, {"A": 9.0, "B": 9.0}
    while simulation_app.is_running() and not fc.done and t < args.max_seconds:
        world.step(render=not args.headless)
        # GUI Stop 은 물리·articulation 을 해제한다 → 재생 중일 때만 로봇을 다룬다 (nova_carter_drive.py 와 같음)
        if world.is_stopped():
            reset_needed = True
            continue
        if not world.is_playing():
            continue
        if reset_needed:
            reset_needed = False
            world.reset()
            fc = make_coordinator(route, cfg, form)
            runtime.__dict__.pop("_prims", None)  # reset 뒤에는 물리 핸들을 새로 잡는다
            t, last_log = 0.0, -LOG_PERIOD
            log("Stop 후 다시 Play → 출발 위치에서 대형 주행을 처음부터 다시 시작")
            continue

        poses = {}
        for n, (robot, _ctrl, cx) in robots.items():
            x, y, yaw = body_pose(robot, cx)
            poses[n] = (x, y, yaw - yaw_off.get(n, 0.0))
        cmds = fc.step(poses)
        for n, (robot, ctrl, _cx) in robots.items():
            robot.apply_wheel_actions(ctrl.forward(command=list(cmds[n])))
        for info, _r, _c in loaders.values():
            runtime.sync_lane(info)
        t += args.physics_dt

        gaps = bumper_gaps(fc, cfg)
        for n in gaps:
            min_gap[n] = min(min_gap[n], gaps[n])
        # 통로에 들어와 간격을 좁히는 동안(약 2 s)은 빼고, 셋 다 통로 안에서 5 s 지난 뒤의 간격 오차만 본다
        settle = settle + args.physics_dt if all(fc.in_aisle(n) for n in fc.names) else 0.0
        if settle > 5.0:
            worst_err = max(worst_err, *(abs(e) for e in fc.errors.values()))
        if t - last_log >= LOG_PERIOD:
            last_log = t
            x, y, _ = poses["H"]
            log(f"t={t:6.1f}s  H=({x:6.2f}, {y:5.2f})  간격 A {gaps['A'] * 100:5.1f} cm  B {gaps['B'] * 100:5.1f} cm  "
                f"{'통로' if fc.leader_in_aisle else '회전 구간'}")

    if world.is_playing():  # 정지 명령 (속도 목표가 남아 있으면 계속 굴러감)
        for robot, ctrl, _cx in robots.values():
            robot.apply_wheel_actions(ctrl.forward(command=[0.0, 0.0]))
    log(f"{'완료' if fc.done else '중단'}: t={t:.1f}s, 최소 간격 A {min_gap['A'] * 100:.1f} cm / B {min_gap['B'] * 100:.1f} cm, "
        f"통로 안 간격 오차 최대 {worst_err * 100:.1f} cm (목표 {args.gap * 100:.0f} cm)")
    if not args.headless:
        while simulation_app.is_running():  # 창을 닫을 때까지 유지
            world.step(render=True)
    simulation_app.close()


if __name__ == "__main__":
    main()
