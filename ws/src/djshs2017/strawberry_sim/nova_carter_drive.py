"""딸기 하우스 씬에 Nova Carter 를 불러와 통로를 주행시킨다 (Isaac Sim 5.x).

    # 하우스 씬을 먼저 만든다 (개발용: 0~10 m 구간만 포기를 심음)
    ~/isaacsim/python.sh build_scene.py --out out/house_dev.usd --x-range 0 10

    # 통로 1 을 따라 끝까지 주행
    ~/isaacsim/python.sh nova_carter_drive.py --house out/house_dev.usd
    # 로봇이 들어갈 수 있는 통로를 전부 지그재그로, 로봇 씬을 파일로도 저장
    ~/isaacsim/python.sh nova_carter_drive.py --house out/house_dev.usd --serpentine --save out/sim_scene.usd

구조
    새 stage (메모리)
      sublayer: <house>.usd          하우스 파일은 건드리지 않음 (다시 생성해도 로봇 설정이 안 지워짐)
      /World/NovaCarter              Isaac 에셋 reference
    베드 payload 는 주행할 통로 양옆 베드만 불러온다 (--beds 로 바꿀 수 있음) → 하우스 전체를 올리지 않음

로봇 정보 자동 확인
    바퀴 관절    : 이름에 'wheel' 이 있고 'caster' 가 없는 RevoluteJoint 중 left/right
    바퀴 반지름  : 바퀴 링크의 충돌 원통 중 가장 큰 반지름 (없으면 바퀴 축 높이)
    바퀴 간격    : 두 바퀴 링크 원점(관절 위치) 사이 거리
    못 찾으면 --wheel-radius / --wheel-base / --wheel-joints 로 지정
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--house", default="out/strawberry_house.usd", help="build_scene.py 로 만든 하우스 USD")
ap.add_argument("--gt", default=None, help="GT json (기본: <house>_gt.json)")
ap.add_argument("--aisle", type=int, default=None, help="시작 통로 번호 (GT aisles[*].aisle). 기본: 로봇이 들어갈 수 있는 첫 통로")
ap.add_argument("--serpentine", action="store_true", help="시작 통로부터 끝까지 지그재그로 모든 통로 주행")
ap.add_argument("--beds", default="auto", help="불러올 베드: auto(주행 통로 양옆) | all | 0,1,2")
ap.add_argument("--speed", type=float, default=0.4, help="통로 주행 속도 [m/s]")
ap.add_argument("--asset", default=None, help="Nova Carter USD 경로/URL (기본: Isaac 에셋에서 자동 탐색)")
ap.add_argument("--wheel-joints", nargs=2, default=None, metavar=("LEFT", "RIGHT"))
ap.add_argument("--wheel-radius", type=float, default=None)
ap.add_argument("--wheel-base", type=float, default=None)
ap.add_argument("--yaw-offset", type=float, default=0.0, help="에셋의 앞 방향이 +X 가 아닐 때 보정 [deg]")
ap.add_argument("--physics-dt", type=float, default=1.0 / 60.0,
                help="물리 스텝 [s]. Nova Carter 에셋은 60 Hz 기준이라 1/120 이하로 줄이면 바퀴 속도 제어가 진동해 차체가 떨림")
ap.add_argument("--max-seconds", type=float, default=1800.0, help="시뮬레이션 시간 상한")
ap.add_argument("--save", default=None, help="로봇을 넣은 씬(루트 레이어)을 이 경로로 저장")
ap.add_argument("--headless", action="store_true")
args, _ = ap.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402
import omni.client  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.utils.stage import add_reference_to_stage  # noqa: E402
from isaacsim.robot.wheeled_robots.controllers.differential_controller import DifferentialController  # noqa: E402
from isaacsim.robot.wheeled_robots.robots import WheeledRobot  # noqa: E402
from pxr import Sdf, Usd, UsdGeom, UsdPhysics  # noqa: E402

try:
    from isaacsim.storage.native import get_assets_root_path
except ImportError:  # 4.x
    from omni.isaac.nucleus import get_assets_root_path

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav_utils import FollowerConfig, RouteFollower, aisle_route, yaw_from_quat_wxyz  # noqa: E402

ROBOT_PATH = "/World/NovaCarter"
# Isaac Sim 버전마다 에셋 위치가 달라서 차례로 찾아본다
ASSET_CANDIDATES = [
    "/Isaac/Robots/NVIDIA/NovaCarter/nova_carter.usd",
    "/Isaac/Robots/Carter/nova_carter.usd",
    "/Isaac/Robots/NVIDIA/Carter/nova_carter/nova_carter.usd",
    "/Isaac/Robots/Carter/nova_carter_sensors.usd",
]


def log(msg):
    print(f"[nova_carter_drive] {msg}", flush=True)


def find_asset() -> str:
    if args.asset:
        return args.asset
    root = get_assets_root_path()
    if root is None:
        raise RuntimeError("Isaac 에셋 경로를 찾지 못함. --asset 으로 nova_carter.usd 경로를 직접 지정하세요.")
    for rel in ASSET_CANDIDATES:
        url = root + rel
        result, _ = omni.client.stat(url)
        if result == omni.client.Result.OK:
            return url
    raise RuntimeError(f"Nova Carter 에셋을 찾지 못함 (찾아본 곳: {ASSET_CANDIDATES}). --asset 으로 지정하세요.")


def find_articulation_root(stage, base: str) -> str:
    for prim in Usd.PrimRange(stage.GetPrimAtPath(base)):
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            return str(prim.GetPath())
    return base


def find_wheels(stage, base: str):
    """(left_joint_name, right_joint_name, wheel_radius, wheel_base). 못 찾은 값은 None."""
    joints = []
    for prim in Usd.PrimRange(stage.GetPrimAtPath(base)):
        name = prim.GetName().lower()
        if prim.IsA(UsdPhysics.RevoluteJoint) and "wheel" in name and "caster" not in name:
            joints.append(prim)
    left = next((j for j in joints if "left" in j.GetName().lower()), None)
    right = next((j for j in joints if "right" in j.GetName().lower()), None)
    if left is None or right is None:
        return None, None, None, None

    # 바퀴 링크의 bounding box 는 시각 메시 때문에 실제 바퀴보다 크게 잡힌다 (Nova Carter: 0.19 m / 0.65 m 로 계산됨).
    # 그래서 간격은 두 바퀴 관절(링크 원점) 사이 거리, 반지름은 바퀴 충돌 원통 중 가장 큰 반지름으로 구한다.
    xf = UsdGeom.XformCache()

    def wheel_link(joint):
        targets = UsdPhysics.Joint(joint).GetBody1Rel().GetTargets()
        return stage.GetPrimAtPath(targets[0]) if targets else None

    def link_origin(link):
        return np.array(xf.GetLocalToWorldTransform(link).ExtractTranslation())

    def collider_radius(link):
        radii = [UsdGeom.Cylinder(p).GetRadiusAttr().Get()
                 for p in Usd.PrimRange(link, Usd.TraverseInstanceProxies())
                 if p.IsA(UsdGeom.Cylinder) and p.HasAPI(UsdPhysics.CollisionAPI)]
        return max(radii) if radii else None

    ll, lr = wheel_link(left), wheel_link(right)
    radius = base_w = None
    if ll and lr and ll.IsValid() and lr.IsValid():
        ol, orr = link_origin(ll), link_origin(lr)
        base_w = float(np.linalg.norm(ol - orr))
        rl, rr = collider_radius(ll), collider_radius(lr)
        if rl and rr:
            radius = 0.5 * (rl + rr)
        else:  # 충돌 원통이 없으면 바퀴 축 높이 (로봇 원점이 바닥이라고 가정)
            root_z = xf.GetLocalToWorldTransform(stage.GetPrimAtPath(base)).ExtractTranslation()[2]
            radius = float(0.5 * (ol[2] + orr[2]) - root_z)
    return left.GetName(), right.GetName(), radius, base_w


def beds_to_load(gt, route_aisles: list[int]) -> list[int]:
    n_beds = gt["house"]["n_beds"]
    if args.beds == "all":
        return list(range(n_beds))
    if args.beds != "auto":
        return [int(v) for v in args.beds.split(",") if v.strip()]
    rows = set()
    for a in gt["aisles"]:
        if a["aisle"] in route_aisles:
            rows.update(r for r, _side in a["serves"])
    return sorted(rows)


def main():
    house = os.path.abspath(args.house)
    gt_path = args.gt or os.path.splitext(house)[0] + "_gt.json"
    with open(gt_path, encoding="utf-8") as f:
        gt = json.load(f)
    h = gt["house"]
    log(f"하우스 {h['width']:.1f} m × {h['length']:.0f} m, 베드 {h['n_beds']}줄, 통로 폭 {h['aisle_width']:.2f} m")

    route = aisle_route(gt["aisles"], args.aisle, args.serpentine, front_x=h["x_range"][0] + 1.5)
    route_aisles = [a["aisle"] for a in gt["aisles"]
                    if any(abs(w.y - a["start"][1]) < 1e-6 and w.in_aisle for w in route)]
    log(f"경로: 통로 {route_aisles}, 웨이포인트 {len(route)}개")

    # --- stage: 하우스를 sublayer 로 겹치고, 베드 payload 는 필요한 것만 불러온다 ---
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    stage.SetLoadRules(Usd.StageLoadRules.LoadNone())
    stage.GetRootLayer().subLayerPaths.append(house)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    beds = beds_to_load(gt, route_aisles)
    for r in beds:
        stage.Load(Sdf.Path(f"/World/Farm/Row_{r:02d}"))
    log(f"불러온 베드: {beds} (나머지는 unload 상태)")

    # --- 로봇 ---
    asset = find_asset()
    log(f"에셋: {asset}")
    add_reference_to_stage(usd_path=asset, prim_path=ROBOT_PATH)
    # stage 가 LoadNone 이라 에셋 안의 payload(/nova_carter 전체)도 unload 상태 → 로봇은 하위 payload 까지 전부 로드
    stage.Load(Sdf.Path(ROBOT_PATH))
    art_path = find_articulation_root(stage, ROBOT_PATH)
    lj, rj, radius, base_w = find_wheels(stage, ROBOT_PATH)
    if args.wheel_joints:
        lj, rj = args.wheel_joints
    radius = args.wheel_radius or radius
    base_w = args.wheel_base or base_w
    if not (lj and rj and radius and base_w):
        raise RuntimeError(f"바퀴 정보를 찾지 못함 (joints={lj},{rj} radius={radius} base={base_w}). "
                           "--wheel-joints / --wheel-radius / --wheel-base 로 지정하세요.")
    log(f"articulation root {art_path}, 바퀴 {lj}/{rj}, 반지름 {radius:.3f} m, 간격 {base_w:.3f} m")

    start = route[0]
    yaw0 = math.atan2(route[1].y - start.y, route[1].x - start.x) + math.radians(args.yaw_offset)
    quat = np.array([math.cos(yaw0 / 2), 0.0, 0.0, math.sin(yaw0 / 2)])  # w, x, y, z

    if args.save:
        stage.GetRootLayer().Export(os.path.abspath(args.save))
        log(f"로봇 씬 저장: {args.save} (하우스는 sublayer 로 참조)")

    # rendering_dt = physics_dt: GUI 에서도 world.step() 1번 = 물리 1스텝 → 바퀴 명령이 매 스텝 갱신되고 t 가 실제 시간과 맞음
    world = World(stage_units_in_meters=1.0, physics_dt=args.physics_dt, rendering_dt=args.physics_dt)
    robot = world.scene.add(WheeledRobot(prim_path=art_path, name="nova_carter", wheel_dof_names=[lj, rj],
                                         create_robot=False, position=np.array([start.x, start.y, 0.02]),
                                         orientation=quat))
    ctrl = DifferentialController(name="diff", wheel_radius=radius, wheel_base=base_w,
                                  max_linear_speed=args.speed, max_angular_speed=1.0)
    follower = RouteFollower(route, FollowerConfig(v_max=args.speed))
    world.reset()

    # 에셋의 앞 방향이 +X 인지 확인: 처음 2 초 동안 앞으로 간 방향을 본다
    p_check, t, checked = None, 0.0, False
    yaw_off = math.radians(args.yaw_offset)
    last_log = -10.0
    pos = np.array([start.x, start.y, 0.0])
    reset_needed = False
    while app.is_running() and not follower.done and t < args.max_seconds:
        world.step(render=not args.headless)
        # GUI 의 Stop 은 물리와 articulation 을 해제한다 → 그 상태에서 로봇에 접근하면 예외가 나서 프로그램이 꺼짐.
        # 재생 중일 때만 로봇을 다루고, Stop 뒤 다시 Play 하면 출발 위치에서 경로를 처음부터 다시 시작한다.
        if world.is_stopped():
            reset_needed = True
            continue
        if not world.is_playing():  # Pause: 그대로 멈춰 있다가 Play 하면 이어서 주행
            continue
        if reset_needed:
            reset_needed = False
            world.reset()
            follower = RouteFollower(route, FollowerConfig(v_max=args.speed))
            p_check, t, checked, last_log = None, 0.0, False, -10.0
            log("Stop 후 다시 Play → 출발 위치에서 경로를 처음부터 다시 시작")
            continue

        pos, q = robot.get_world_pose()
        yaw = yaw_from_quat_wxyz(q) + yaw_off
        v, w = follower.step(float(pos[0]), float(pos[1]), yaw)
        robot.apply_wheel_actions(ctrl.forward(command=[v, w]))
        t += args.physics_dt

        if not checked:
            if p_check is None and v > 0.05:
                p_check = np.array(pos[:2], float), yaw
            elif p_check is not None and np.linalg.norm(np.array(pos[:2]) - p_check[0]) > 0.15:
                d = np.array(pos[:2]) - p_check[0]
                diff = math.degrees(math.atan2(d[1], d[0]) - p_check[1])
                diff = (diff + 180) % 360 - 180
                if abs(diff) > 30:
                    log(f"⚠ 실제 이동 방향이 로봇 앞 방향과 {diff:.0f}° 다름 → --yaw-offset {-diff:.0f} 로 다시 실행해 보세요")
                checked = True
        if t - last_log >= 5.0:
            last_log = t
            log(f"t={t:6.1f}s  pos=({pos[0]:6.2f}, {pos[1]:5.2f})  웨이포인트 {follower.i}/{len(route)}"
                f"  통로 중심 최대 이탈 {follower.max_lateral_err * 100:.1f} cm")

    if world.is_playing():  # Stop 상태(물리 해제)에서는 로봇에 명령을 보낼 수 없다
        robot.apply_wheel_actions(ctrl.forward(command=[0.0, 0.0]))  # 정지 (속도 목표가 남아 있으면 계속 굴러감)
        pos, _ = robot.get_world_pose()
    half_gap = (h["aisle_width"] - 0.5) / 2  # Nova Carter 폭 약 0.5 m
    log(f"{'완료' if follower.done else '중단'}: t={t:.1f}s, 마지막 위치 ({pos[0]:.2f}, {pos[1]:.2f}), "
        f"통로 중심 최대 이탈 {follower.max_lateral_err * 100:.1f} cm (베드까지 여유 약 {half_gap * 100:.0f} cm)")
    if not args.headless:
        while app.is_running():  # 창을 닫을 때까지 유지
            world.step(render=True)
    app.close()


if __name__ == "__main__":
    main()
