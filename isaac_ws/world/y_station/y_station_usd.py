"""Y자 상자 교환대 USD 생성기 (pxr 만 필요: usd-core 또는 Isaac Sim python).

    python3 y_station_usd.py --out out/y_station.usd
    ~/isaacsim/python.sh y_station_usd.py --out out/y_station.usd --dock 0 0 0
    # 팀 월드에 올리기: 원본 월드는 그대로 두고, 그것을 하위 레이어로 부르는 새 파일에 교환대를 얹는다
    python3 y_station_usd.py --into ../1m_test_v2.usd --out ../1m_test_v2_ystation.usd \
        --dock -4.8 1.5 0 --dock-yaw -90 --pad -6.5 -3.5 -3.0 3.5

출력
    <out>.usd        : 교환대 + 도킹한 적재 로봇(MiR250 + 덱 컨베이어 모듈) + 상자들 (찬 상자 1, 빈 상자 n)
                       상자는 팀 수확상자(world/box)를 참조한다. 옮길 때는 world/box 와의 상대 위치를 유지한다
    <out>_info.json  : 치수·대기 위치·prim 경로·움직이는 표시(가로줄, 분류 휠) 정보

prim 구조 (/World/YStation 아래는 모두 교환대 좌표계)
    /World/YStation                    Xform  도킹 자세(위치 + yaw)
      Belts/<stem|pivot|a_out|b_feed|b_store>   키네마틱 강체 + 표면 속도(PhysxSurfaceVelocityAPI) = 실제로 상자를 움직이는 면
      Belts/pivot                      피벗 벨트. 원점 = 피벗 축 P, xformOp:rotateZ 를 바꿔 돌린다 (데모가 매 스텝 설정)
        Surface, Plate_<head|tail>, Walls/<이름>   벨트면, 같이 도는 데드플레이트, 같이 도는 가이드 (모두 충돌체)
      Visual/<벨트>/Slats/Slat_i       벨트 위 가로줄 (시각용). 데모가 벨트 속도만큼 흘려보내 '벨트가 도는 것'을 보여 준다
      Visual/<벨트>/{DrumHead,DrumTail,RailL,RailR,Leg_i}   구동 드럼, 옆 프레임, 다리 (시각용)
      Visual/pivot                     피벗 벨트의 겉모습. Belts/pivot 과 같은 rotateZ 를 넣어 같이 돌린다
      Visual/pivot_base/<Ring|Column|Foot>      턴테이블 선회 베어링과 받침 (고정, 시각용)
      Visual/plates/<stem|A|B>         고정 데드플레이트 (시각용. 틈이 좁아 상자는 판 없이도 건넌다)
      Walls/<이름>                     고정 가이드 (충돌체)
      Markers/<P|A_park_k|B_queue_k|Rest>     기준 위치 표시 (Xform)
    /World/Robot                       적재 로봇 (처음 자세 = 도킹 자세) → mir_deck_conveyor.py
      MiR250                           차체 (articulation)
      Module/<조각>, Module/Walls/<deck_guide, deck_flare, stopper>   덱 모듈 (동적 강체)
      Belts/deck, Belts/deck/Visual    덱 벨트 (동적 강체 + 표면 속도)와 겉모습
      Mount, DeckMount                 FixedJoint MiR250 base_link ↔ 모듈 / 덱 벨트 (차체와 같이 움직인다)
      Lock                             FixedJoint 덱 벨트 ↔ 로봇 위 상자 (주행 중 잠금, 교환 때 해제)
    /World/Crates/<full_0|empty_k>     동적 강체 상자 → crate_asset.py. 놓인 벨트 방향과 나란하다
      Model                            팀 상자 USD 참조 (모양만, 원본 충돌체는 끔)
      Collision/<조각>                 바닥·기운 벽·테두리·손잡이·클립 (보이지 않는 충돌체)

표면 속도는 **강체 로컬 좌표** 기준이고 로컬 +X 가 벨트 방향이다. 선속도만 쓴다.
(surfaceAngularVelocity 는 쓰지 않는다. 단위가 deg/s 라서 예전 분기 패드가 rad/s 값을 넣고 직진했던 속성이다)

--into 로 월드에 올릴 때 달라지는 점 (build_into_world)
    - 물리 씬·조명·바닥은 만들지 않는다 (월드 것을 쓴다). 대신 --pad 로 교환대 밑 바닥판 /World/YStationPad 를 깐다
    - 겉보기 재질은 /World/YStationLooks 에 둔다 (월드의 /World/Looks 와 섞이지 않게)
    - MiR250 USD 는 이 폴더의 assets/ 에 만든다 (out/ 은 git 에 안 올라가므로)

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

import crate_asset  # noqa: E402
import mir_deck_conveyor  # noqa: E402
from y_station_layout import Belt, YStationConfig, YStationLayout  # noqa: E402
from y_station_sim import initial_crates  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SURFACE_VEL_API = "PhysxSurfaceVelocityAPI"
SV_ENABLED = "physxSurfaceVelocity:surfaceVelocityEnabled"
SV_VELOCITY = "physxSurfaceVelocity:surfaceVelocity"
SV_LOCAL = "physxSurfaceVelocity:surfaceVelocityLocalSpace"
BELT_T = 0.02  # 벨트 판 두께
SLAT_PITCH = 0.10  # 가로줄 간격
PLATE_T = 0.006  # 데드플레이트 두께
PLATE_DROP = 0.001  # 데드플레이트 윗면을 벨트보다 이만큼 낮춘다 (상자 모서리가 걸리지 않게)
LOOKS_ROOT = "/World/Looks"  # 겉보기 재질을 두는 곳. 월드에 올릴 때는 WORLD_LOOKS_ROOT 로 바꾼다
WORLD_LOOKS_ROOT = "/World/YStationLooks"
PAD_PATH = "/World/YStationPad"
PAD_T = 0.02  # 바닥판 두께. 윗면 = 도킹 높이 (팀 월드의 Ground 윗면이 온실 바닥보다 20 mm 낮다)

# 겉보기 재질 (UsdPreviewSurface): (색, 거칠기, 금속성)
LOOKS = {
    "belt": ((0.05, 0.27, 0.16), 0.85, 0.0),  # PVC 컨베이어 벨트 (녹색)
    "slat": ((0.02, 0.10, 0.06), 0.9, 0.0),  # 벨트 가로줄 (짙은 녹색 돌기)
    "steel": ((0.72, 0.74, 0.76), 0.28, 1.0),  # 드럼·가이드 (스테인리스)
    "alu": ((0.80, 0.81, 0.83), 0.45, 1.0),  # 프레임 (알루미늄 프로파일)
    "plate": ((0.55, 0.57, 0.60), 0.35, 1.0),  # 데드플레이트 (스테인리스 판)
    "base": ((0.20, 0.22, 0.25), 0.6, 1.0),  # 턴테이블 받침 (도장 강재)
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
    path = f"{LOOKS_ROOT}/{name}"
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


def _cyl_y(stage, path, center, radius, length, look, axis=UsdGeom.Tokens.y):
    """원기둥 (드럼·선회 베어링, 시각용). 기본은 Y 축 방향."""
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateAxisAttr(axis)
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


def _belt_body(stage, path, pos_xy=(0.0, 0.0), yaw_deg=0.0, mass=None):
    """벨트 강체 + 표면 속도 속성 (처음엔 정지).

    mass = None : 키네마틱 (교환대의 고정 벨트, 피벗).
    mass = 값   : 동적 강체 [kg]. 로봇 덱 벨트처럼 고정 관절로 차체에 붙여 같이 움직일 때 쓴다.
                  표면 속도는 동적 강체에서도 똑같이 먹는다 (Isaac Sim 5.1, 12-14 실측: 0.25 m/s 명령 → 상자 0.250 m/s).
    """
    p = _pose_xform(stage, path, pos_xy, yaw_deg).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(p).CreateKinematicEnabledAttr(mass is None)
    if mass is None:
        UsdPhysics.MassAPI.Apply(p).CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0))  # 각속도 기준점 = 강체 원점
    else:
        UsdPhysics.MassAPI.Apply(p).CreateMassAttr(float(mass))  # 무게중심·관성은 벨트 판 충돌체에서 계산된다
    p.AddAppliedSchema(SURFACE_VEL_API)
    p.CreateAttribute(SV_ENABLED, Sdf.ValueTypeNames.Bool).Set(False)
    p.CreateAttribute(SV_VELOCITY, Sdf.ValueTypeNames.Vector3f).Set(Gf.Vec3f(0, 0, 0))
    p.CreateAttribute(SV_LOCAL, Sdf.ValueTypeNames.Bool).Set(True)
    return p


def _plate_mesh(stage, path, plate, z_top, look, phys=None, collider=False):
    """데드플레이트: 두 변(a, b = 같은 폭 위치의 점 쌍) 사이를 메운 얇은 판. collider 면 볼록 껍질 충돌체."""
    a, b = np.asarray(plate["a"], float), np.asarray(plate["b"], float)
    n = len(a)
    pts = [(x, y, z) for z in (z_top, z_top - PLATE_T) for edge in (a, b) for x, y in edge]  # 위 a, 위 b, 아래 a, 아래 b
    ta, tb, ba, bb = 0, n, 2 * n, 3 * n
    counts, idx = [], []
    for i in range(n - 1):
        up = np.cross([*(a[i + 1] - a[i]), 0.0], [*(b[i] - a[i]), 0.0])[2] > 0  # 윗면 법선이 +Z 가 되게 감는 순서를 고른다
        top = [ta + i, ta + i + 1, tb + i + 1, tb + i]
        bot = [ba + i, ba + i + 1, bb + i + 1, bb + i]
        counts += [4, 4, 4, 4]
        idx += (top if up else top[::-1]) + (bot[::-1] if up else bot)
        idx += [ta + i, ba + i, ba + i + 1, ta + i + 1] + [tb + i, tb + i + 1, bb + i + 1, bb + i]  # 옆면 (a 변, b 변)
    for i in (0, n - 1):  # 양 끝 마구리
        counts.append(4)
        idx += [ta + i, tb + i, bb + i, ba + i]
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, p)) for p in pts]))
    m.CreateFaceVertexCountsAttr(counts)
    m.CreateFaceVertexIndicesAttr(idx)
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateDoubleSidedAttr(True)
    arr = np.array(pts)
    m.CreateExtentAttr([Gf.Vec3f(*map(float, arr.min(0))), Gf.Vec3f(*map(float, arr.max(0)))])
    if collider:
        UsdPhysics.CollisionAPI.Apply(m.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    _bind(stage, m.GetPrim(), look, phys if collider else None)
    return m


def _wall(stage, path, p0, p1, z0, h, t, look, phys):
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    return _box(stage, path, (*(p0 + p1) / 2, z0 + h / 2), (float(np.linalg.norm(d)) + t, t, h), look,
                yaw_deg=float(np.rad2deg(np.arctan2(d[1], d[0]))), phys=phys)


def build_crate(stage, path, pos_xyz, cfg: YStationConfig, look, mass, yaw_deg=0.0, phys=None, wall=0.006):
    """단순 직육면체 상자 (예전 방식, 지금 장면은 crate_asset.add_crate 를 쓴다). pos = 바닥 아랫면 중심, 긴 변 = 로컬 X."""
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
def _add_straight_belt(stage, root: str, belt: Belt, cfg: YStationConfig, mats, legs=True, mass=None,
                       visual_in_body=False) -> dict:
    """직선 벨트 컨베이어: PVC 벨트면(충돌체) + 가로줄 + 양 끝 드럼 + 옆 프레임 + 다리.

    mass: _belt_body 참고 (None = 키네마틱). visual_in_body = True 면 겉모습을 벨트 강체의 자식(<body>/Visual)으로
    둔다 → 강체가 움직이면 겉모습도 같이 간다 (로봇 덱 벨트). False 면 <root>/Visual/<이름> 에 따로 둔다.
    """
    z = cfg.lane_z
    body = f"{root}/Belts/{belt.name}"
    _belt_body(stage, body, belt.center, belt.yaw_deg, mass)
    _box(stage, f"{body}/Surface", (0, 0, z - BELT_T / 2), (belt.length, belt.width, BELT_T), "belt", phys=mats["belt"])

    if visual_in_body:
        vis = f"{body}/Visual"
        UsdGeom.Xform.Define(stage, vis)
    else:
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


def _add_pivot(stage, root: str, layout: YStationLayout, mats) -> dict:
    """피벗 벨트: 턴테이블 위의 짧은 직선 벨트. 벨트면 + 같이 도는 데드플레이트·가이드가 한 키네마틱 강체다.

    회전은 강체의 xformOp:rotateZ 로 한다 (데모가 매 스텝 설정). 겉모습(Visual/pivot)에도 같은 값을 넣는다.
    """
    cfg, belt = layout.cfg, layout.belts["pivot"]
    z = cfg.lane_z
    info = _add_straight_belt(stage, root, belt, cfg, mats, legs=False)
    body = info["prim"]
    for name, plate in layout.pivot_plates.items():
        _plate_mesh(stage, f"{body}/Plate_{name}", plate, z - PLATE_DROP, "plate", mats["wall"], collider=True)
    for w in layout.pivot_walls:
        _wall(stage, f"{body}/Walls/{w['name']}", w["p0"], w["p1"], z, cfg.wall_h, cfg.wall_t, "steel", mats["wall"])
    # 고정 받침: 선회 베어링 + 기둥 + 바닥판 (시각용)
    base = f"{root}/Visual/pivot_base"
    px, py = layout.P
    ring_z = z - 0.13
    _cyl_y(stage, f"{base}/Ring", (px, py, ring_z), 0.26, 0.05, "steel", axis=UsdGeom.Tokens.z)
    _box(stage, f"{base}/Column", (px, py, (ring_z - 0.025) / 2), (0.22, 0.22, ring_z - 0.025), "base", collider=False)
    _box(stage, f"{base}/Foot", (px, py, 0.01), (0.50, 0.50, 0.02), "base", collider=False)
    # 고정 데드플레이트 (줄기·가지 벨트 끝 ~ 피벗 회전 원). 가장 넓은 곳도 수 cm 라 상자는 판 없이 건넌다 → 시각용
    for name, plate in layout.fixed_plates.items():
        _plate_mesh(stage, f"{root}/Visual/plates/{name}", plate, z - PLATE_DROP, "plate")
    info.update(kind="pivot", visual=f"{root}/Visual/pivot", rate_deg_s=cfg.pivot_rate_deg_s)
    return info


# ---------------------------------------------------------------------------
# 교환대 / 로봇 / 씬
# ---------------------------------------------------------------------------
def build_station(stage, root: str, layout: YStationLayout, dock_pos=(0, 0, 0), dock_yaw_deg=0.0, mats=None) -> dict:
    cfg = layout.cfg
    x = UsdGeom.Xform.Define(stage, root)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, dock_pos)))
    x.AddRotateZOp().Set(float(dock_yaw_deg))
    info = {"root": root, "dock_pos": list(map(float, dock_pos)), "dock_yaw_deg": float(dock_yaw_deg), "belts": {}}
    for name in [n for n in layout.belts if n not in ("deck", "pivot")]:
        info["belts"][name] = _add_straight_belt(stage, root, layout.belts[name], cfg, mats)
    info["belts"]["pivot"] = _add_pivot(stage, root, layout, mats)
    for w in layout.walls:
        if not w["name"].startswith("deck_"):
            _wall(stage, f"{root}/Walls/{w['name']}", w["p0"], w["p1"], cfg.lane_z, cfg.wall_h, cfg.wall_t, "steel", mats["wall"])
    marks = {"P": [*layout.P, 0.0], "Rest": [layout.rest_x, 0.0, 0.0]}
    marks.update({f"A_park_{k}": layout.spot("A", layout.a_park_s(k)) for k in range(layout.a_capacity)})
    marks.update({f"B_queue_{k}": layout.spot("B", layout.b_queue_s(k)) for k in range(layout.b_capacity)})
    for n, (mx, my, myaw) in marks.items():
        m = UsdGeom.Xform.Define(stage, f"{root}/Markers/{n}")
        m.AddTranslateOp().Set(Gf.Vec3d(float(mx), float(my), cfg.lane_z))
        m.AddRotateZOp().Set(float(myaw))
    return info


def build_robot_placeholder(stage, root: str, layout: YStationLayout, dock_pos=(0, 0, 0), dock_yaw_deg=0.0, mats=None) -> dict:
    """예전 자리표시자 로봇 (노란 상자 + 덱 벨트). 지금 장면은 mir_deck_conveyor.build_robot 을 쓴다."""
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


def physics_materials(stage) -> dict:
    """벨트는 잘 붙고(상자를 끌고 감), 벽은 미끄럽게(상자가 걸려 멈추지 않게)."""
    return {
        "belt": _physics_material(stage, "/World/PhysMat/Belt", 1.0, 0.9),
        "wall": _physics_material(stage, "/World/PhysMat/Wall", 0.1, 0.05),
        "crate": _physics_material(stage, "/World/PhysMat/Crate", 0.6, 0.5),
    }


def new_stage(out_path: str, ground_xy, ground_size=(9, 7), ground_z: float = 0.0) -> tuple:
    """빈 단독 씬: 물리 씬 + 조명 + 바닥(윗면 = ground_z). 반환: (stage, 저장 폴더)."""
    layer_dir = os.path.dirname(os.path.abspath(out_path))
    os.makedirs(layer_dir, exist_ok=True)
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
    _box(stage, "/World/Ground", (ground_xy[0], ground_xy[1], ground_z - 0.01), (*ground_size, 0.02), "floor")
    return stage, layer_dir


def _populate(stage, layout: YStationLayout, layer_dir: str, dock_pos, dock_yaw_deg, mir: str, box_dir, asset_dir=None,
              deck_style: str = "nvidia", station_style: str = "nvidia",
              belt_physics: str = "nvidia") -> dict:
    """교환대 + 적재 로봇 + 상자 + 잠금 관절을 stage 의 /World 아래에 만든다 (물리 씬·조명·바닥은 만들지 않는다)."""
    cfg = layout.cfg
    mats = physics_materials(stage)
    station = build_station(stage, "/World/YStation", layout, dock_pos, dock_yaw_deg, mats)
    if station_style != "legacy":
        import nvidia_conveyor

        nvidia_conveyor.set_station_style(stage, station, layout, station_style, layer_dir)
    if belt_physics != "legacy":
        import nvidia_conveyor

        nvidia_conveyor.set_station_physics(stage, station, layout, belt_physics, layer_dir)
    robot = mir_deck_conveyor.build_robot(stage, "/World/Robot", layout, dock_pos, dock_yaw_deg, mats, mir=mir,
                                          layer_dir=layer_dir, asset_dir=asset_dir, deck_style=deck_style,
                                          belt_physics=belt_physics)

    crates_state, b_queue = initial_crates(layout)
    crates, crate_models = {}, {}
    for cid, (cx, cy, cyaw) in crates_state.items():
        full = cid.startswith("full")
        # 로봇 위 상자는 처음부터 잠겨 있으므로 잠금 기준점과 같은 높이에 놓는다
        pos = _to_world(dock_pos, dock_yaw_deg, (cx, cy), cfg.lane_z + mir_deck_conveyor.LOCK_Z_OFFSET)
        path = f"/World/Crates/{cid}"
        made = crate_asset.add_crate(stage, path, pos, dock_yaw_deg + float(np.rad2deg(cyaw)),
                                     cfg.crate_mass + (cfg.full_extra_mass if full else 0.0), full, layer_dir,
                                     box_dir=box_dir, phys=mats["crate"], fallback_color=LOOKS["full" if full else "empty"][0])
        crates[cid] = path
        crate_models[cid] = made["model"]
    if not all(crate_models.values()):
        print("[y_station_usd] ⚠ 팀 상자 USD(world/box)를 찾지 못해 단순 상자로 만들었다")

    # 로봇 위 상자 잠금 (덱 벨트 ↔ 상자). 기준점은 덱 벨트 강체 로컬 좌표라 도킹 자세와 무관하다
    lock = UsdPhysics.FixedJoint.Define(stage, "/World/Robot/Lock")
    lock.CreateBody0Rel().SetTargets([robot["deck"]["prim"]])
    lock.CreateBody1Rel().SetTargets([crates["full_0"]])
    lock.CreateLocalPos0Attr(Gf.Vec3f(*map(float, mir_deck_conveyor.lock_local_pos(layout))))
    lock.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
    lock.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    lock.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    lock.CreateJointEnabledAttr(True)
    lock.CreateCollisionEnabledAttr(mir_deck_conveyor.LOCK_COLLISION_ENABLED)  # 끄면 풀린 상자가 벨트를 뚫는다
    # 덱 벨트는 MiR250 articulation 에 고정 관절로 붙은 링크다. 잠금은 실행 중에 켜고 끄므로 articulation 밖 관절로 둔다
    # (안 그러면 상자까지 articulation 의 링크가 된다)
    lock.CreateExcludeFromArticulationAttr(True)
    robot["lock"] = "/World/Robot/Lock"

    station["belts"]["deck"] = robot["deck"]
    return {"station": station, "robot": robot, "crates": crates, "b_queue": b_queue,
            "crate_models": crate_models, "full_on_robot": "full_0", "layout": layout.to_dict()}


def build_demo_stage(out_path: str, cfg: YStationConfig | None = None, dock_pos=(0, 0, 0), dock_yaw_deg=0.0,
                     mir: str = "auto", box_dir: str | None = None, deck_style: str = "nvidia", station_style: str = "nvidia",
              belt_physics: str = "nvidia", layout: YStationLayout | None = None) -> dict:
    """교환대만 있는 단독 씬 (물리 씬·조명·바닥 포함)."""
    layout = layout or YStationLayout(cfg or YStationConfig())
    stage, layer_dir = new_stage(out_path, _to_world(dock_pos, dock_yaw_deg, (1.5, 0.0)), ground_z=dock_pos[2])
    info = _populate(stage, layout, layer_dir, dock_pos, dock_yaw_deg, mir, box_dir, deck_style=deck_style,
                     station_style=station_style, belt_physics=belt_physics)
    stage.GetRootLayer().Save()
    return {"usd": os.path.basename(out_path), **info}


def build_into_world(out_path: str, world_usd: str, cfg: YStationConfig | None = None, dock_pos=(0, 0, 0), dock_yaw_deg=0.0,
                     mir: str = "auto", box_dir: str | None = None, pad=None, deck_style: str = "nvidia", station_style: str = "nvidia",
              belt_physics: str = "nvidia") -> dict:
    """팀 월드 위에 교환대를 올린 새 USD 를 만든다. 원본 월드 파일은 읽기만 한다.

    out_path 의 루트 레이어가 world_usd 를 하위 레이어(상대경로)로 부르고, 그 위에 교환대·로봇·상자를 정의한다.
    물리 씬·조명·바닥은 월드 것을 쓴다. pad = (x0, y0, x1, y1) 이면 윗면이 도킹 높이인 바닥판(충돌체)을 깐다.
    월드의 기본 prim 은 /World, Z-up, 1 m 단위여야 한다.
    """
    global LOOKS_ROOT
    layout = YStationLayout(cfg or YStationConfig())
    out_path, world_usd = os.path.abspath(out_path), os.path.abspath(world_usd)
    assert out_path != world_usd, "--out 이 원본 월드와 같다 (원본을 덮어쓰지 않는다)"
    layer_dir = os.path.dirname(out_path)
    os.makedirs(layer_dir, exist_ok=True)
    src = Usd.Stage.Open(world_usd)
    assert src, f"월드를 열 수 없다: {world_usd}"
    dp = src.GetDefaultPrim()
    assert dp and str(dp.GetPath()) == "/World", f"월드의 기본 prim 이 /World 가 아니다: {dp.GetPath() if dp else None}"
    assert UsdGeom.GetStageUpAxis(src) == UsdGeom.Tokens.z and abs(UsdGeom.GetStageMetersPerUnit(src) - 1.0) < 1e-9, "월드가 Z-up · 1 m 단위가 아니다"
    clash = [p for p in ("/World/YStation", "/World/Robot", "/World/Crates", "/World/PhysMat", WORLD_LOOKS_ROOT, PAD_PATH)
             if src.GetPrimAtPath(p).IsValid()]
    assert not clash, f"월드에 같은 이름의 prim 이 이미 있다: {clash}"
    has_scene = any(p.IsA(UsdPhysics.Scene) for p in src.Traverse())
    tcps, fps = src.GetTimeCodesPerSecond(), src.GetFramesPerSecond()
    del src

    if os.path.exists(out_path):
        os.remove(out_path)  # CreateNew 는 있는 파일을 덮어쓰지 못한다
    stage = Usd.Stage.CreateNew(out_path)
    rel = os.path.relpath(world_usd, layer_dir).replace(os.sep, "/")
    stage.GetRootLayer().subLayerPaths.append(rel if rel.startswith(".") else "./" + rel)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(tcps)
    stage.SetFramesPerSecond(fps)
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    if not has_scene:
        scene = UsdPhysics.Scene.Define(stage, "/World/physicsScene")
        scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
        scene.CreateGravityMagnitudeAttr(9.81)

    old_looks, LOOKS_ROOT = LOOKS_ROOT, WORLD_LOOKS_ROOT
    try:
        if pad is not None:
            x0, y0, x1, y1 = map(float, pad)
            assert x1 > x0 and y1 > y0, f"--pad 는 X0 Y0 X1 Y1 (작은 쪽 먼저): {pad}"
            _box(stage, PAD_PATH, ((x0 + x1) / 2, (y0 + y1) / 2, dock_pos[2] - PAD_T / 2), (x1 - x0, y1 - y0, PAD_T), "floor")
        info = _populate(stage, layout, layer_dir, dock_pos, dock_yaw_deg, mir, box_dir, asset_dir=os.path.join(HERE, "assets"),
                         deck_style=deck_style, station_style=station_style, belt_physics=belt_physics)
    finally:
        LOOKS_ROOT = old_looks
    stage.GetRootLayer().Save()
    return {"usd": os.path.basename(out_path), "world": stage.GetRootLayer().subLayerPaths[0],
            "pad": {"prim": PAD_PATH, "rect": list(map(float, pad))} if pad is not None else None, **info}


def main(argv=None):
    ap = argparse.ArgumentParser(description="Y자 상자 교환대 USD 생성")
    ap.add_argument("--out", default="out/y_station.usd", help="상대경로는 이 코드 폴더 기준")
    ap.add_argument("--dock", type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=("X", "Y", "Z"), help="도킹 지점 (월드)")
    ap.add_argument("--dock-yaw", type=float, default=0.0, help="도킹 방향 [deg] (교환대 +X 의 월드 방향)")
    ap.add_argument("--angle", type=float, default=None, help="가지 각도 [deg] (기본 30)")
    ap.add_argument("--n-empty", type=int, default=None, help="처음 빈 상자 수 (기본 3)")
    ap.add_argument("--mir", choices=("auto", "urdf", "box"), default="auto", help="차체: 팀 MiR250 USD / 치수만 맞춘 상자")
    ap.add_argument("--deck", choices=("legacy", "nvidia"), default="nvidia",
                    help="로봇 덱 벨트의 겉모습: 기존 / NVIDIA ConveyorBelt_A06 (물리는 같다, nvidia_conveyor.py)")
    ap.add_argument("--station", choices=("legacy", "nvidia"), default="nvidia", help="교환대 벨트 5개의 겉모습 (--deck 과 같은 방식)")
    ap.add_argument("--belt-physics", choices=("legacy", "nvidia"), default="nvidia",
                    help="벨트 충돌체·마찰·프레임 충돌체: 기존 / 원본 A06 것 (덱과 교환대 모두)")
    ap.add_argument("--gap", type=float, default=None, help="벨트 사이를 이만큼 [m] 벌린 교환대 (belt_gap.py, 단독 씬 전용)")
    ap.add_argument("--box-dir", default=None, help="팀 수확상자 폴더 (기본 <저장소>/world/box)")
    ap.add_argument("--into", default=None, metavar="WORLD_USD",
                    help="이 월드 위에 교환대를 올린 새 파일을 --out 에 만든다 (원본은 그대로). 상대경로는 이 코드 폴더 기준")
    ap.add_argument("--pad", type=float, nargs=4, default=None, metavar=("X0", "Y0", "X1", "Y1"),
                    help="--into 일 때 교환대 밑에 까는 바닥판 범위 (월드 좌표). 윗면 = 도킹 높이")
    a = ap.parse_args(argv)
    out = a.out if os.path.isabs(a.out) else os.path.join(HERE, a.out)
    cfg = YStationConfig()
    if a.angle is not None:
        cfg.branch_angle_deg = a.angle
    if a.n_empty is not None:
        cfg.n_empty = a.n_empty
    layout = None
    if a.gap is not None:
        from belt_gap import GapLayout

        assert a.into is None, "--gap 은 단독 씬에서만 쓴다"
        layout = GapLayout(cfg, gap=a.gap)
    if a.into is not None:
        world = a.into if os.path.isabs(a.into) else os.path.join(HERE, a.into)
        info = build_into_world(out, world, cfg, tuple(a.dock), a.dock_yaw, mir=a.mir, box_dir=a.box_dir, pad=a.pad,
                                deck_style=a.deck, station_style=a.station, belt_physics=a.belt_physics)
    else:
        assert a.pad is None, "--pad 는 --into 와 같이 쓴다"
        info = build_demo_stage(out, cfg, tuple(a.dock), a.dock_yaw, mir=a.mir, box_dir=a.box_dir, deck_style=a.deck, station_style=a.station, belt_physics=a.belt_physics,
                                layout=layout)
    info_path = os.path.splitext(out)[0] + "_info.json"
    with open(info_path, "w", encoding="utf-8") as f:
        json.dump(info, f, ensure_ascii=False, indent=1)
    fp = info["layout"]["footprint"]
    print(f"[y_station_usd] {out}" + (f"  (월드 {info['world']} 위에 올림)" if a.into is not None else ""))
    print(f"  교환대 크기: 깊이 {fp['depth_m']:.2f} m × 폭 {fp['width_m']:.2f} m, 벨트 높이 {cfg.lane_z:.2f} m")
    print(f"  찬 상자 자리 {info['layout']['a_capacity']}개, 빈 상자 자리 {info['layout']['b_capacity']}개 → {info_path}")
    print(f"  로봇 차체: {info['robot']['mir']}, 상자 모델: {info['crate_models']['full_0'] or '단순 상자'}")
    return info


if __name__ == "__main__":
    main()
