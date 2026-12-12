"""Y자 상자 교환대 USD 생성기 (pxr 만 필요: usd-core 또는 Isaac Sim python).

    python3 y_station_usd.py --out out/y_station.usd
    ~/isaacsim/python.sh y_station_usd.py --out out/y_station.usd --dock 0 0 0

출력
    <out>.usd        : 교환대 + 도킹한 적재 로봇 자리표시자 + 상자들 (찬 상자 1, 빈 상자 n)
    <out>_info.json  : 치수·대기 위치·prim 경로·움직이는 표시(가로줄, 분류 휠) 정보

prim 구조 (/World/YStation 아래는 모두 교환대 좌표계)
    /World/YStation                    Xform  도킹 자세(위치 + yaw)
      Belts/<stem|pad|a_out|b_feed|b_store>   키네마틱 강체 + 표면 속도(PhysxSurfaceVelocityAPI) = 실제로 상자를 움직이는 면
      Visual/<벨트>/Slats/Slat_i       벨트 위 가로줄 (시각용). 데모가 벨트 속도만큼 흘려보내 '벨트가 도는 것'을 보여 준다
      Visual/<벨트>/{DrumHead,DrumTail,RailL,RailR,Leg_i}   구동 드럼, 옆 프레임, 다리 (시각용)
      Visual/pad/Wheels                분기 패드의 분류 휠 (PointInstancer). 데모가 이송 방향으로 휠을 돌려 세운다
      Walls/<이름>                     고정 가이드 (충돌체)
      Markers/<J|A_park_k|B_queue_k|Rest>     기준 위치 표시 (Xform)
    /World/Robot                       적재 로봇 자리표시자 (교환대와 같은 도킹 자세)
      Body, Belts/deck, Visual/deck, Walls/<deck_guide, deck_flare, stopper>
      Lock                             FixedJoint world ↔ 로봇 위 상자 (주행 중 잠금, 교환 때 해제)
    /World/Crates/<full_0|empty_k>     동적 강체 상자 (위가 열린 5면). 놓인 벨트 방향과 나란하다

표면 속도는 **강체 로컬 좌표** 기준이다. 사각 벨트는 로컬 +X 가 벨트 방향.
분기 패드는 원점 = J, 로컬 축 = 교환대 축이고, 선속도 + 각속도(surfaceAngularVelocity)로 원호 이송을 만든다.

표면 속도 자체는 눈에 보이지 않는다 (판은 가만히 있고 접촉면 속도만 생긴다). 그래서 시각용 가로줄을 따로 둔다.
"""

from __future__ import annotations

import argparse
import json
import os
import sys

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from y_station_layout import Belt, YStationConfig, YStationLayout  # noqa: E402
from y_station_sim import initial_crates  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SURFACE_VEL_API = "PhysxSurfaceVelocityAPI"
SV_ENABLED = "physxSurfaceVelocity:surfaceVelocityEnabled"
SV_VELOCITY = "physxSurfaceVelocity:surfaceVelocity"
SV_ANGULAR = "physxSurfaceVelocity:surfaceAngularVelocity"
SV_LOCAL = "physxSurfaceVelocity:surfaceVelocityLocalSpace"
BELT_T = 0.02  # 벨트 판 두께
SLAT_PITCH = 0.10  # 가로줄 간격
WHEEL_PITCH = 0.085  # 분류 휠 간격

# 겉보기 재질 (UsdPreviewSurface): (색, 거칠기, 금속성)
LOOKS = {
    "belt": ((0.05, 0.27, 0.16), 0.85, 0.0),  # PVC 컨베이어 벨트 (녹색)
    "slat": ((0.02, 0.10, 0.06), 0.9, 0.0),  # 벨트 가로줄 (짙은 녹색 돌기)
    "steel": ((0.72, 0.74, 0.76), 0.28, 1.0),  # 드럼·가이드 (스테인리스)
    "alu": ((0.80, 0.81, 0.83), 0.45, 1.0),  # 프레임 (알루미늄 프로파일)
    "plate": ((0.40, 0.42, 0.45), 0.5, 1.0),  # 분기 패드 바닥판
    "wheel": ((0.95, 0.45, 0.05), 0.6, 0.0),  # 분류 휠 (우레탄, 주황)
    "rubber": ((0.03, 0.03, 0.03), 0.95, 0.0),
    "stop": ((0.80, 0.08, 0.08), 0.5, 0.0),
    "full": ((0.75, 0.15, 0.15), 0.55, 0.0),  # 찬 상자 (빨강)
    "empty": ((0.12, 0.32, 0.72), 0.55, 0.0),  # 빈 상자 (파랑)
    "robot": ((0.93, 0.78, 0.10), 0.5, 0.0),
    "floor": ((0.62, 0.62, 0.60), 0.9, 0.0),
}


# ---------------------------------------------------------------------------
# 헬퍼
# ---------------------------------------------------------------------------
def _look(stage, name):
    path = f"/World/Looks/{name}"
    if stage.GetPrimAtPath(path).IsValid():
        return UsdShade.Material(stage.GetPrimAtPath(path))
    color, rough, metal = LOOKS[name]
    m = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, f"{path}/Surface")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(rough)
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metal)
    m.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput("surface", Sdf.ValueTypeNames.Token))
    return m


def _bind(stage, prim, look, phys=None):
    api = UsdShade.MaterialBindingAPI.Apply(prim)
    api.Bind(_look(stage, look))
    if phys is not None:
        api.Bind(phys, UsdShade.Tokens.weakerThanDescendants, "physics")
    UsdGeom.Gprim(prim).CreateDisplayColorAttr([Gf.Vec3f(*LOOKS[look][0])])  # 재질을 못 읽는 뷰어용


def _box(stage, path, center, size, look, yaw_deg=0.0, collider=True, phys=None):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    if yaw_deg:
        c.AddRotateZOp().Set(float(yaw_deg))
    c.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    if collider:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    _bind(stage, c.GetPrim(), look, phys if collider else None)
    return c


def _cyl_y(stage, path, center, radius, length, look):
    """Y 축 방향 원기둥 (드럼, 시각용)."""
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateAxisAttr(UsdGeom.Tokens.y)
    c.CreateRadiusAttr(float(radius))
    c.CreateHeightAttr(float(length))
    c.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    _bind(stage, c.GetPrim(), look)
    return c


def _physics_material(stage, path, static_f, dynamic_f):
    m = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
    api.CreateStaticFrictionAttr(static_f)
    api.CreateDynamicFrictionAttr(dynamic_f)
    api.CreateRestitutionAttr(0.0)
    return m


def _pose_xform(stage, path, pos_xy=(0.0, 0.0), yaw_deg=0.0):
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(float(pos_xy[0]), float(pos_xy[1]), 0.0))
    x.AddRotateZOp().Set(float(yaw_deg))
    return x


def _belt_body(stage, path, pos_xy=(0.0, 0.0), yaw_deg=0.0):
    """키네마틱 강체 + 표면 속도 속성 (처음엔 정지)."""
    p = _pose_xform(stage, path, pos_xy, yaw_deg).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(p).CreateKinematicEnabledAttr(True)
    UsdPhysics.MassAPI.Apply(p).CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))  # 각속도 기준점 = 강체 원점
    p.AddAppliedSchema(SURFACE_VEL_API)
    p.CreateAttribute(SV_ENABLED, Sdf.ValueTypeNames.Bool).Set(False)
    p.CreateAttribute(SV_VELOCITY, Sdf.ValueTypeNames.Vector3f).Set(Gf.Vec3f(0, 0, 0))
    p.CreateAttribute(SV_ANGULAR, Sdf.ValueTypeNames.Vector3f).Set(Gf.Vec3f(0, 0, 0))
    p.CreateAttribute(SV_LOCAL, Sdf.ValueTypeNames.Bool).Set(True)
    return p


def _prism_mesh(stage, path, polygon, origin, z_top, thickness, look, phys):
    """다각형을 아래로 thickness 만큼 밀어낸 판 (분기 패드). 좌표는 origin 기준. 삼각형 메시 충돌체."""
    poly = np.asarray(polygon, float) - np.asarray(origin, float)
    n = len(poly)
    ctr = np.array([poly[:, 0].mean(), 0.0])  # 좌우 대칭 축 위의 점 → 모든 꼭짓점이 보이는 부채꼴 중심
    top = [(*ctr, z_top)] + [(x, y, z_top) for x, y in poly]
    bot = [(*ctr, z_top - thickness)] + [(x, y, z_top - thickness) for x, y in poly]
    pts = top + bot
    counts, idx = [], []
    for i in range(n):
        a, b = 1 + i, 1 + (i + 1) % n
        counts += [3, 3, 4]
        idx += [0, a, b, n + 1, n + 1 + b, n + 1 + a, a, n + 1 + a, n + 1 + b, b]  # 윗면 / 아랫면 / 옆면
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, p)) for p in pts]))
    m.CreateFaceVertexCountsAttr(counts)
    m.CreateFaceVertexIndicesAttr(idx)
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    arr = np.array(pts)
    m.CreateExtentAttr([Gf.Vec3f(*map(float, arr.min(0))), Gf.Vec3f(*map(float, arr.max(0)))])
    UsdPhysics.CollisionAPI.Apply(m.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.none)
    _bind(stage, m.GetPrim(), look, phys)
    return m


def _wall(stage, path, p0, p1, z0, h, t, look, phys):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    return _box(stage, path, (*(p0 + p1) / 2, z0 + h / 2), (float(np.linalg.norm(d)) + t, t, h), look,
                yaw_deg=float(np.rad2deg(np.arctan2(d[1], d[0]))), phys=phys)


def build_crate(stage, path, pos_xyz, cfg: YStationConfig, look, mass, yaw_deg=0.0, phys=None, wall=0.006):
    """동적 강체 상자 (위가 열린 5면 + 윗테두리). pos = 바닥 아랫면 중심, 긴 변 = 로컬 X."""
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
        _box(stage, f"{path}/{name}", ctr, size, look, phys=phys)
    return x


def _to_world(dock_pos, dock_yaw_deg, p_xy, z=0.0):
    a = np.deg2rad(dock_yaw_deg)
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    xy = np.asarray(dock_pos[:2], float) + R @ np.asarray(p_xy[:2], float)
    return np.array([xy[0], xy[1], dock_pos[2] + z])


# ---------------------------------------------------------------------------
# 벨트 (물리 면 + 겉모습)
# ---------------------------------------------------------------------------
def _add_straight_belt(stage, root: str, belt: Belt, cfg: YStationConfig, mats, legs=True) -> dict:
    """직선 벨트 컨베이어: PVC 벨트면(충돌체) + 가로줄 + 양 끝 드럼 + 옆 프레임 + 다리."""
    z = cfg.lane_z
    body = f"{root}/Belts/{belt.name}"
    _belt_body(stage, body, belt.center, belt.yaw_deg)
    _box(stage, f"{body}/Surface", (0, 0, z - BELT_T / 2), (belt.length, belt.width, BELT_T), "belt", phys=mats["belt"])

    vis = f"{root}/Visual/{belt.name}"
    _pose_xform(stage, vis, belt.center, belt.yaw_deg)
    n = int(belt.length / SLAT_PITCH)
    span = n * SLAT_PITCH  # 가로줄이 도는 구간 길이 (이 길이로 나머지 연산)
    slats = []
    for i in range(n):
        p = f"{vis}/Slats/Slat_{i:02d}"
        _box(stage, p, (-span / 2 + (i + 0.5) * SLAT_PITCH, 0, z + 0.001), (0.014, belt.width - 0.02, 0.002), "slat", collider=False)
        slats.append(p)
    r = 0.028
    for name, x in (("DrumHead", belt.length / 2 - 0.004), ("DrumTail", -belt.length / 2 + 0.004)):
        _cyl_y(stage, f"{vis}/{name}", (x, 0, z - r), r, belt.width + 0.03, "steel")
    rail_h = 0.07
    for name, y in (("RailL", belt.width / 2 + 0.03), ("RailR", -belt.width / 2 - 0.03)):
        _box(stage, f"{vis}/{name}", (0, y, z - 0.01 - rail_h / 2), (belt.length, 0.03, rail_h), "alu", collider=False)
    if legs:
        leg_h = z - 0.01 - rail_h
        for i, (lx, ly) in enumerate([(sx * (belt.length / 2 - 0.08), sy * (belt.width / 2 + 0.03)) for sx in (-1, 1) for sy in (-1, 1)]):
            _box(stage, f"{vis}/Leg_{i}", (lx, ly, leg_h / 2), (0.04, 0.04, leg_h), "alu", collider=False)
    return {"prim": body, "yaw_deg": belt.yaw_deg, "kind": "belt", "slats": slats, "slat_span": span}


def _add_pad(stage, root: str, layout: YStationLayout, mats) -> dict:
    """분기 패드: 강판(충돌체, 표면 속도장) + 분류 휠 격자. 휠은 이송 방향으로 돌려 세운다 (데모가 갱신)."""
    cfg, belt = layout.cfg, layout.belts["pad"]
    z = cfg.lane_z
    body = f"{root}/Belts/pad"
    _belt_body(stage, body, belt.center, 0.0)
    _prism_mesh(stage, f"{body}/Surface", belt.polygon, belt.center, z, BELT_T, "plate", mats["belt"])

    poly = np.asarray(belt.polygon)
    xs = np.arange(poly[:, 0].min() + 0.04, poly[:, 0].max(), WHEEL_PITCH)
    ys = np.arange(0.0, poly[:, 1].max(), WHEEL_PITCH)
    ys = np.concatenate([-ys[:0:-1], ys])
    grid = np.array([[x, y] for x in xs for y in ys])
    # 가장자리에서 3 cm 안쪽에 있는 점만 (휠이 벽에 걸치지 않게)
    keep = belt.contains(grid)
    for dx, dy in ((0.03, 0), (-0.03, 0), (0, 0.03), (0, -0.03)):
        keep &= belt.contains(grid + np.array([dx, dy]))
    grid = grid[keep]
    inst = UsdGeom.PointInstancer.Define(stage, f"{root}/Visual/pad/Wheels")
    wheel = _cyl_y(stage, f"{root}/Visual/pad/Wheels/Proto/Wheel", (0, 0, 0), 0.018, 0.022, "wheel")
    inst.CreatePrototypesRel().SetTargets([wheel.GetPath()])
    inst.CreatePositionsAttr([Gf.Vec3f(float(x), float(y), z - 0.018 + 0.002) for x, y in grid])  # 휠 윗부분이 판 위로 2 mm
    inst.CreateOrientationsAttr([Gf.Quath(1, 0, 0, 0)] * len(grid))
    inst.CreateProtoIndicesAttr([0] * len(grid))
    # 받침: 패드 아래 기둥 3개
    for i, (px, py) in enumerate([(layout.J[0] - 0.15, 0.0), (layout.nose["A"][0] - 0.1, -0.3), (layout.nose["B"][0] - 0.1, 0.3)]):
        _box(stage, f"{root}/Visual/pad/Leg_{i}", (px, py, (z - BELT_T) / 2), (0.06, 0.06, z - BELT_T), "alu", collider=False)
    return {"prim": body, "yaw_deg": 0.0, "kind": "pad", "wheels": f"{root}/Visual/pad/Wheels", "wheel_xy": grid.tolist()}


# ---------------------------------------------------------------------------
# 교환대 / 로봇 / 씬
# ---------------------------------------------------------------------------
def build_station(stage, root: str, layout: YStationLayout, dock_pos=(0, 0, 0), dock_yaw_deg=0.0, mats=None) -> dict:
    cfg = layout.cfg
    x = UsdGeom.Xform.Define(stage, root)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, dock_pos)))
    x.AddRotateZOp().Set(float(dock_yaw_deg))
    info = {"root": root, "dock_pos": list(map(float, dock_pos)), "dock_yaw_deg": float(dock_yaw_deg), "belts": {}}
    for name in ("stem", "a_out", "b_feed", "b_store"):
        info["belts"][name] = _add_straight_belt(stage, root, layout.belts[name], cfg, mats)
    info["belts"]["pad"] = _add_pad(stage, root, layout, mats)
    for w in layout.walls:
        if not w["name"].startswith("deck_"):
            _wall(stage, f"{root}/Walls/{w['name']}", w["p0"], w["p1"], cfg.lane_z, cfg.wall_h, cfg.wall_t, "steel", mats["wall"])
    marks = {"J": [*layout.J, 0.0], "Rest": [layout.rest_x, 0.0, 0.0]}
    marks.update({f"A_park_{k}": layout.spot("A", layout.a_park_s(k)) for k in range(layout.a_capacity)})
    marks.update({f"B_queue_{k}": layout.spot("B", layout.b_queue_s(k)) for k in range(layout.b_capacity)})
    for n, (mx, my, myaw) in marks.items():
        m = UsdGeom.Xform.Define(stage, f"{root}/Markers/{n}")
        m.AddTranslateOp().Set(Gf.Vec3d(float(mx), float(my), cfg.lane_z))
        m.AddRotateZOp().Set(float(myaw))
    return info


def build_robot_placeholder(stage, root: str, layout: YStationLayout, dock_pos=(0, 0, 0), dock_yaw_deg=0.0, mats=None) -> dict:
    """도킹한 적재 로봇 자리표시자. 실제 MiR250 을 붙일 때는 Body 를 빼고 Belts/Visual/Walls 를 로봇 모듈 아래로 옮긴다."""
    cfg = layout.cfg
    x = UsdGeom.Xform.Define(stage, root)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, dock_pos)))
    x.AddRotateZOp().Set(float(dock_yaw_deg))
    body_h = cfg.lane_z - 0.09  # 덱 프레임 아래까지
    _box(stage, f"{root}/Body", (-cfg.robot_len / 2, 0, body_h / 2), (cfg.robot_len, cfg.robot_wid, body_h), "robot")
    deck = _add_straight_belt(stage, root, layout.belts["deck"], cfg, mats, legs=False)
    for w in layout.walls:
        if w["name"].startswith("deck_"):
            _wall(stage, f"{root}/Walls/{w['name']}", w["p0"], w["p1"], cfg.lane_z, cfg.wall_h, cfg.wall_t, "steel", mats["wall"])
    s = layout.stopper
    _wall(stage, f"{root}/Walls/stopper", s["p0"], s["p1"], cfg.lane_z, cfg.wall_h, cfg.wall_t, "stop", mats["wall"])
    return {"root": root, "deck": deck}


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
    _box(stage, "/World/Ground", (gc[0], gc[1], dock_pos[2] - 0.01), (9, 7, 0.02), "floor")

    mats = {  # 벨트는 잘 붙고(상자를 끌고 감), 벽은 미끄럽게(상자가 걸려 멈추지 않게)
        "belt": _physics_material(stage, "/World/PhysMat/Belt", 1.0, 0.9),
        "wall": _physics_material(stage, "/World/PhysMat/Wall", 0.1, 0.05),
        "crate": _physics_material(stage, "/World/PhysMat/Crate", 0.6, 0.5),
    }
    station = build_station(stage, "/World/YStation", layout, dock_pos, dock_yaw_deg, mats)
    robot = build_robot_placeholder(stage, "/World/Robot", layout, dock_pos, dock_yaw_deg, mats)

    crates_state, b_queue = initial_crates(layout)
    crates = {}
    for cid, (cx, cy, cyaw) in crates_state.items():
        full = cid.startswith("full")
        pos = _to_world(dock_pos, dock_yaw_deg, (cx, cy), cfg.lane_z + 0.003)
        path = f"/World/Crates/{cid}"
        build_crate(stage, path, pos, cfg, "full" if full else "empty", cfg.crate_mass + (5.0 if full else 0.0),
                    yaw_deg=dock_yaw_deg + float(np.rad2deg(cyaw)), phys=mats["crate"])
        crates[cid] = path

    # 로봇 위 상자 잠금 (world ↔ 상자). 자리표시자 로봇이 고정이라 world 에 건다
    rest_w = _to_world(dock_pos, dock_yaw_deg, (layout.rest_x, 0.0), cfg.lane_z + 0.003)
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
    main()
