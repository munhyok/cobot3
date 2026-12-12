"""Y자 상자 교환대 USD 생성기 (pxr 만 필요: usd-core 또는 Isaac Sim python).

    python3 y_station_usd.py --out out/y_station.usd
    ~/isaacsim/python.sh y_station_usd.py --out out/y_station.usd --dock 0 0 0

출력
    <out>.usd        : 교환대 + 도킹한 적재 로봇 자리표시자 + 상자들 (찬 상자 1, 빈 상자 n)
    <out>_info.json  : 치수·대기 위치·prim 경로 (isaac_y_station_demo.py 가 읽는다)

prim 구조 (/World/YStation 아래는 모두 교환대 좌표계)
    /World/YStation                    Xform  도킹 자세(위치 + yaw)
      Belts/<stem|pad|a_out|b_feed|b_store>   키네마틱 강체 + 표면 속도(PhysxSurfaceVelocityAPI)
      Walls/<이름>                     고정 가이드 벽 (충돌체)
      Frame/<이름>                     받침 구조 (시각용)
      Markers/<J|A_park_k|B_queue_k|Rest>     기준 위치 표시 (Xform)
    /World/Robot                       적재 로봇 자리표시자 (교환대와 같은 도킹 자세)
      Body                             차체 상자 (고정 충돌체)
      Belts/deck                       덱 벨트 (키네마틱 + 표면 속도)
      Walls/<deck_guide, deck_flare, stopper>
      Lock                             FixedJoint world ↔ 로봇 위 상자 (주행 중 잠금, 교환 때 해제)
    /World/Crates/<full_0|empty_k>     동적 강체 상자 (위가 열린 5면)

벨트 표면 속도는 **강체 로컬 좌표** 기준이다 (SV_LOCAL = True). 사각 벨트는 로컬 +X 가 벨트 방향,
분기 패드는 로컬 축 = 교환대 축이라 (vx, vy) 를 그대로 넣는다.
"""

from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np

# Isaac Sim 5.x 의 python.sh 는 Kit 앱이 뜬 뒤에야 pxr 를 쓸 수 있다 (omni.usd.libs 확장).
# usd-core 가 있거나 이미 SimulationApp 이 떠 있으면(데모에서 import) 그대로 쓰고, 없을 때만 headless 로 띄운다.
_SIM_APP = None
try:
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt
except ModuleNotFoundError:
    from isaacsim import SimulationApp

    _SIM_APP = SimulationApp({"headless": True})
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from y_station_layout import Belt, YStationConfig, YStationLayout  # noqa: E402
from y_station_sim import initial_crates  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SURFACE_VEL_API = "PhysxSurfaceVelocityAPI"
SV_ENABLED = "physxSurfaceVelocity:surfaceVelocityEnabled"
SV_VELOCITY = "physxSurfaceVelocity:surfaceVelocity"
SV_LOCAL = "physxSurfaceVelocity:surfaceVelocityLocalSpace"
BELT_T = 0.02  # 벨트 판 두께

COL = {
    "belt": (0.20, 0.22, 0.24), "pad": (0.16, 0.30, 0.42), "wall": (0.92, 0.55, 0.12), "frame": (0.62, 0.64, 0.66),
    "full": (0.75, 0.15, 0.15), "empty": (0.15, 0.35, 0.75), "robot": (0.95, 0.80, 0.10), "stop": (0.8, 0.1, 0.1),
}


# ---------------------------------------------------------------------------
# 헬퍼
# ---------------------------------------------------------------------------
def _box(stage, path, center, size, color, yaw_deg=0.0, collider=True, material=None):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    if yaw_deg:
        c.AddRotateZOp().Set(float(yaw_deg))
    c.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if collider:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
        if material is not None:
            UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(material, UsdShade.Tokens.weakerThanDescendants, "physics")
    return c


def _physics_material(stage, path, static_f, dynamic_f):
    m = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
    api.CreateStaticFrictionAttr(static_f)
    api.CreateDynamicFrictionAttr(dynamic_f)
    api.CreateRestitutionAttr(0.0)
    return m


def _belt_body(stage, path, pos_xy=(0.0, 0.0), yaw_deg=0.0):
    """키네마틱 강체 + 표면 속도 속성 (처음엔 정지)."""
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(float(pos_xy[0]), float(pos_xy[1]), 0.0))
    x.AddRotateZOp().Set(float(yaw_deg))
    p = x.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(p).CreateKinematicEnabledAttr(True)
    p.AddAppliedSchema(SURFACE_VEL_API)
    p.CreateAttribute(SV_ENABLED, Sdf.ValueTypeNames.Bool).Set(False)
    p.CreateAttribute(SV_VELOCITY, Sdf.ValueTypeNames.Vector3f).Set(Gf.Vec3f(0, 0, 0))
    p.CreateAttribute(SV_LOCAL, Sdf.ValueTypeNames.Bool).Set(True)
    return x


def _prism_mesh(stage, path, polygon, z_top, thickness, color, material):
    """다각형을 아래로 thickness 만큼 밀어낸 판 (분기 패드). 삼각형 메시 충돌체 (키네마틱이라 가능)."""
    poly = np.asarray(polygon, float)
    n = len(poly)
    ctr = poly.mean(axis=0)
    ctr[1] = 0.0  # 좌우 대칭 축 위의 점 → 모든 꼭짓점이 보이는 부채꼴 중심
    top = [(*ctr, z_top)] + [(x, y, z_top) for x, y in poly]
    bot = [(*ctr, z_top - thickness)] + [(x, y, z_top - thickness) for x, y in poly]
    pts = top + bot
    counts, idx = [], []
    for i in range(n):
        a, b = 1 + i, 1 + (i + 1) % n
        counts += [3, 3, 4]
        idx += [0, a, b]  # 윗면 (반시계 = +Z)
        idx += [n + 1, n + 1 + b, n + 1 + a]  # 아랫면
        idx += [a, n + 1 + a, n + 1 + b, b]  # 옆면
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, p)) for p in pts]))
    m.CreateFaceVertexCountsAttr(counts)
    m.CreateFaceVertexIndicesAttr(idx)
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    arr = np.array(pts)
    m.CreateExtentAttr([Gf.Vec3f(*map(float, arr.min(0))), Gf.Vec3f(*map(float, arr.max(0)))])
    UsdPhysics.CollisionAPI.Apply(m.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.none)
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(material, UsdShade.Tokens.weakerThanDescendants, "physics")
    return m


def _wall(stage, path, p0, p1, z0, h, t, color, material):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    return _box(stage, path, (*(p0 + p1) / 2, z0 + h / 2), (float(np.linalg.norm(d)), t, h), color,
                yaw_deg=float(np.rad2deg(np.arctan2(d[1], d[0]))), material=material)


def build_crate(stage, path, pos_xyz, cfg: YStationConfig, color, mass, yaw_deg=0.0, material=None, wall=0.006):
    """동적 강체 상자 (위가 열린 5면). pos = 바닥 아랫면 중심."""
    sx, sy, sz = cfg.crate
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos_xyz)))
    x.AddRotateZOp().Set(float(yaw_deg))
    UsdPhysics.RigidBodyAPI.Apply(x.GetPrim()).CreateKinematicEnabledAttr(False)
    UsdPhysics.MassAPI.Apply(x.GetPrim()).CreateMassAttr(float(mass))
    for name, ctr, size in (
        ("Floor", (0, 0, wall / 2), (sx, sy, wall)),
        ("WallXp", (sx / 2 - wall / 2, 0, sz / 2), (wall, sy, sz)),
        ("WallXn", (-sx / 2 + wall / 2, 0, sz / 2), (wall, sy, sz)),
        ("WallYp", (0, sy / 2 - wall / 2, sz / 2), (sx, wall, sz)),
        ("WallYn", (0, -sy / 2 + wall / 2, sz / 2), (sx, wall, sz)),
    ):
        _box(stage, f"{path}/{name}", ctr, size, color, material=material)
    return x


def _to_world(dock_pos, dock_yaw_deg, p_xy, z=0.0):
    a = np.deg2rad(dock_yaw_deg)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    xy = np.asarray(dock_pos[:2], float) + R @ np.asarray(p_xy, float)
    return np.array([xy[0], xy[1], dock_pos[2] + z])


# ---------------------------------------------------------------------------
# 교환대 / 로봇 / 상자
# ---------------------------------------------------------------------------
def _add_belt(stage, path, belt: Belt, cfg: YStationConfig, mats):
    if belt.polygon is not None:
        body = _belt_body(stage, path)
        _prism_mesh(stage, f"{path}/Surface", belt.polygon, cfg.lane_z, BELT_T, COL["pad"], mats["belt"])
    else:
        body = _belt_body(stage, path, belt.center, belt.yaw_deg)
        _box(stage, f"{path}/Surface", (0, 0, cfg.lane_z - BELT_T / 2), (belt.length, belt.width, BELT_T), COL["belt"], material=mats["belt"])
    return body


def build_station(stage, root: str, layout: YStationLayout, dock_pos=(0, 0, 0), dock_yaw_deg=0.0, mats=None) -> dict:
    cfg = layout.cfg
    x = UsdGeom.Xform.Define(stage, root)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, dock_pos)))
    x.AddRotateZOp().Set(float(dock_yaw_deg))
    info = {"root": root, "dock_pos": list(map(float, dock_pos)), "dock_yaw_deg": float(dock_yaw_deg), "belts": {}}

    for name in ("stem", "pad", "a_out", "b_feed", "b_store"):
        b = layout.belts[name]
        _add_belt(stage, f"{root}/Belts/{name}", b, cfg, mats)
        info["belts"][name] = {"prim": f"{root}/Belts/{name}", "yaw_deg": b.yaw_deg}
        if b.polygon is None:  # 받침 (시각용): 벨트 아래 좁은 상자
            _box(stage, f"{root}/Frame/{name}", (*b.center, (cfg.lane_z - BELT_T) / 2), (b.length * 0.9, b.width * 0.5, cfg.lane_z - BELT_T),
                 COL["frame"], yaw_deg=b.yaw_deg, collider=False)
    _box(stage, f"{root}/Frame/pad", (float(layout.J[0]) + 0.1, 0, (cfg.lane_z - BELT_T) / 2), (0.6, 0.5, cfg.lane_z - BELT_T), COL["frame"], collider=False)

    for w in layout.walls:
        if w["name"].startswith("deck_"):
            continue
        _wall(stage, f"{root}/Walls/{w['name']}", w["p0"], w["p1"], cfg.lane_z, cfg.wall_h, cfg.wall_t, COL["wall"], mats["wall"])

    marks = {"J": layout.J, "Rest": np.array([layout.rest_x, 0.0])}
    marks.update({f"A_park_{k}": layout.branch_point("A", layout.a_park_s(k)) for k in range(layout.a_capacity)})
    marks.update({f"B_queue_{k}": layout.branch_point("B", layout.b_queue_s(k)) for k in range(layout.b_capacity)})
    for n, p in marks.items():
        UsdGeom.Xform.Define(stage, f"{root}/Markers/{n}").AddTranslateOp().Set(Gf.Vec3d(float(p[0]), float(p[1]), cfg.lane_z))
    return info


def build_robot_placeholder(stage, root: str, layout: YStationLayout, dock_pos=(0, 0, 0), dock_yaw_deg=0.0, mats=None) -> dict:
    """도킹한 적재 로봇 자리표시자. 실제 MiR250 을 붙일 때는 Body 를 빼고 Belts/Walls 를 로봇 모듈 아래로 옮긴다."""
    cfg = layout.cfg
    x = UsdGeom.Xform.Define(stage, root)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, dock_pos)))
    x.AddRotateZOp().Set(float(dock_yaw_deg))
    body_h = cfg.lane_z - BELT_T
    _box(stage, f"{root}/Body", (-cfg.robot_len / 2, 0, body_h / 2), (cfg.robot_len, cfg.robot_wid, body_h), COL["robot"])
    _add_belt(stage, f"{root}/Belts/deck", layout.belts["deck"], cfg, mats)
    for w in layout.walls:
        if w["name"].startswith("deck_"):
            _wall(stage, f"{root}/Walls/{w['name']}", w["p0"], w["p1"], cfg.lane_z, cfg.wall_h, cfg.wall_t, COL["wall"], mats["wall"])
    s = layout.stopper
    _wall(stage, f"{root}/Walls/stopper", s["p0"], s["p1"], cfg.lane_z, cfg.wall_h, cfg.wall_t, COL["stop"], mats["wall"])
    return {"root": root, "deck": {"prim": f"{root}/Belts/deck", "yaw_deg": 0.0}}


def build_demo_stage(out_path: str, cfg: YStationConfig | None = None, dock_pos=(0, 0, 0), dock_yaw_deg=0.0) -> dict:
    layout = YStationLayout(cfg or YStationConfig())
    cfg = layout.cfg
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    stage = Usd.Stage.CreateNew(out_path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    UsdLux.DomeLight.Define(stage, "/World/Lights/Sky").CreateIntensityAttr(800.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(2000.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-40, 15, 0))
    gc = _to_world(dock_pos, dock_yaw_deg, (1.5, 0.0))
    _box(stage, "/World/Ground", (gc[0], gc[1], dock_pos[2] - 0.01), (9, 7, 0.02), (0.72, 0.72, 0.70))

    mats = {  # 벨트는 잘 붙고(상자를 끌고 감), 벽은 미끄럽게(상자가 걸려 돌지 않게)
        "belt": _physics_material(stage, "/World/PhysMat/Belt", 1.0, 0.9),
        "wall": _physics_material(stage, "/World/PhysMat/Wall", 0.1, 0.05),
        "crate": _physics_material(stage, "/World/PhysMat/Crate", 0.6, 0.5),
    }
    station = build_station(stage, "/World/YStation", layout, dock_pos, dock_yaw_deg, mats)
    robot = build_robot_placeholder(stage, "/World/Robot", layout, dock_pos, dock_yaw_deg, mats)

    crates_xy, b_queue = initial_crates(layout)
    crates = {}
    for cid, xy in crates_xy.items():
        full = cid.startswith("full")
        pos = _to_world(dock_pos, dock_yaw_deg, xy, cfg.lane_z + 0.002)
        path = f"/World/Crates/{cid}"
        build_crate(stage, path, pos, cfg, COL["full"] if full else COL["empty"], cfg.crate_mass + (5.0 if full else 0.0),
                    yaw_deg=dock_yaw_deg, material=mats["crate"])
        crates[cid] = path

    # 로봇 위 상자 잠금 (world ↔ 상자). 자리표시자 로봇이 고정이라 world 에 건다
    rest_w = _to_world(dock_pos, dock_yaw_deg, (layout.rest_x, 0.0), cfg.lane_z + 0.002)
    half = np.deg2rad(dock_yaw_deg) / 2
    lock = UsdPhysics.FixedJoint.Define(stage, "/World/Robot/Lock")
    lock.CreateBody1Rel().SetTargets([crates["full_0"]])
    lock.CreateLocalPos0Attr(Gf.Vec3f(*map(float, rest_w)))
    lock.CreateLocalRot0Attr(Gf.Quatf(float(np.cos(half)), 0.0, 0.0, float(np.sin(half))))
    lock.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    lock.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    lock.CreateJointEnabledAttr(True)
    robot["lock"] = "/World/Robot/Lock"

    stage.GetRootLayer().Save()
    station["belts"]["deck"] = robot["deck"]
    return {"usd": os.path.basename(out_path), "station": station, "robot": robot, "crates": crates, "b_queue": b_queue,
            "full_on_robot": "full_0", "layout": layout.to_dict()}


def main(argv=None):
    ap = argparse.ArgumentParser(description="Y자 상자 교환대 USD 생성")
    ap.add_argument("--out", default="out/y_station.usd", help="상대경로는 이 코드 폴더 기준")
    ap.add_argument("--dock", type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=("X", "Y", "Z"), help="도킹 지점 (월드)")
    ap.add_argument("--dock-yaw", type=float, default=0.0, help="도킹 방향 [deg] (교환대 +X 의 월드 방향)")
    ap.add_argument("--angle", type=float, default=None, help="가지 각도 [deg] (기본 30)")
    ap.add_argument("--n-empty", type=int, default=None, help="처음 빈 상자 수 (기본 3)")
    a = ap.parse_args(argv)
    out = a.out if os.path.isabs(a.out) else os.path.join(HERE, a.out)
    cfg = YStationConfig()
    if a.angle is not None:
        cfg.branch_angle_deg = a.angle
    if a.n_empty is not None:
        cfg.n_empty = a.n_empty
    info = build_demo_stage(out, cfg, tuple(a.dock), a.dock_yaw)
    info_path = os.path.splitext(out)[0] + "_info.json"
    with open(info_path, "w", encoding="utf-8") as f:
        json.dump(info, f, ensure_ascii=False, indent=1)
    fp = info["layout"]["footprint"]
    print(f"[y_station_usd] {out}")
    print(f"  교환대 크기: 깊이 {fp['depth_m']:.2f} m × 폭 {fp['width_m']:.2f} m, 벨트 높이 {cfg.lane_z:.2f} m")
    print(f"  찬 상자 자리 {info['layout']['a_capacity']}개, 빈 상자 자리 {info['layout']['b_capacity']}개 → {info_path}")
    return info


if __name__ == "__main__":
    if _SIM_APP is None:
        main()
    else:
        # SimulationApp.close() 가 이 환경(Isaac Sim 5.1)에서 종료 중 멈추는 일이 있어,
        # 파일을 다 쓴 뒤 출력만 비우고 프로세스를 바로 끝낸다.
        code = 0
        try:
            main()
        except SystemExit as e:
            code = e.code if isinstance(e.code, int) else (0 if e.code is None else 1)
        except BaseException:
            import traceback

            traceback.print_exc()
            code = 1
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(code)
