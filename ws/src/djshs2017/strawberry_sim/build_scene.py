"""딸기 고설 재배 온실 USD 씬 생성기.

Isaac Sim 없이 `pip install usd-core numpy` 만으로도 실행되고, Isaac Sim 의 python.sh 로도 실행된다.

    # 일반 python (usd-core)
    python build_scene.py --out out/strawberry_farm.usd --seed 0

    # Isaac Sim python
    ~/isaacsim/python.sh build_scene.py --out out/strawberry_farm.usd

출력
    <out>.usd           : 온실 + 거터 + 잎 + 딸기(물리/절단 관절 포함) + 상자 교환대 + 수확 카트
    <out>_gt.json       : 딸기별 ground truth (위치, 절단점, 성숙도, 착색률, prim 경로) + 통로 웨이포인트

prim 구조
    /World/Farm/Row_00/Plants/Plant_0003
      Foliage    Mesh  잎자루 + 3출엽 전부를 합친 mesh 1개 (충돌체 없음, 양면)
      Stems      Mesh  크라운 + 화방 줄기 + 2차 분지 + 과경(절단점 위까지) 합친 mesh 1개 (충돌체 없음)
    /World/Farm/Row_00/Berries/Berry_0007   (strawberry:* 커스텀 속성: ripeness, colorRatio, stage, harvestable)
      Fruit      RigidBody  원점 = 절단점. Stub(절단점~꽃받침 과경, 그리퍼가 무는 곳) + Calyx + Body
      CutJoint   FixedJoint world ↔ Fruit  ← physics:jointEnabled=False 로 바꾸면 "절단" → 과실만 떨어짐

    줄기·잎은 정적 시각 요소로 두고, 과실만 절단점에 고정된 강체로 만든다.
    (몇 g 짜리 줄기 강체 사슬은 PhysX 에서 떨림이 심하고 2주 범위에서 튜닝 부담이 커서 제외)
"""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict
import os
import sys

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from farm_layout import BerrySpec, FarmConfig, Plant, aisle_waypoints, generate_farm, row_center_y  # noqa: E402
from harvest_utils import CrateSlots, classify_stage  # noqa: E402
from strawberry_mesh import fruit_mass, make_calyx_mesh, make_fruit_mesh  # noqa: E402

STATION_X = -1.3  # 상자 교환대 위치 (거터 시작점 앞)
CRATE_SIZE = (0.40, 0.30, 0.10)  # 외곽 [m]
CART_DECK_Z = 0.65  # 수확 카트 위 상자 바닥 높이


# ---------------------------------------------------------------------------
# 공통 헬퍼
# ---------------------------------------------------------------------------
def _xform(stage, path, pos=(0, 0, 0), quat: Gf.Quatd | None = None, scale=None):
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    if quat is not None:
        x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(quat)
    if scale is not None:
        x.AddScaleOp().Set(Gf.Vec3f(*map(float, scale)))
    return x


def _box(stage, path, center, size, material=None, collider=True):
    """크기 1 Cube 를 scale 로 늘린 박스."""
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
    c.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    if collider:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    if material is not None:
        UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(material)
    return c


def _material(stage, path, color=(0.8, 0.8, 0.8), roughness=0.5, use_display_color=False, clearcoat=0.0):
    """UsdPreviewSurface 재질. use_display_color=True 면 정점 색(primvars:displayColor)을 그대로 사용."""
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, f"{path}/Surface")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    sh.CreateInput("clearcoat", Sdf.ValueTypeNames.Float).Set(clearcoat)
    sh.CreateInput("clearcoatRoughness", Sdf.ValueTypeNames.Float).Set(0.2)
    if use_display_color:
        rd = UsdShade.Shader.Define(stage, f"{path}/DisplayColor")
        rd.CreateIdAttr("UsdPrimvarReader_float3")
        rd.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("displayColor")
        rd.CreateInput("fallback", Sdf.ValueTypeNames.Float3).Set(Gf.Vec3f(*color))
        out = rd.CreateOutput("result", Sdf.ValueTypeNames.Float3)
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(out)
    else:
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput("surface", Sdf.ValueTypeNames.Token))
    return mat


def _mesh(stage, path, md, material, z_offset=0.0, double_sided=False):
    m = UsdGeom.Mesh.Define(stage, path)
    pts = np.asarray(md.points, np.float32).copy()
    pts[:, 2] += z_offset
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts))
    m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.asarray(md.face_vertex_counts, np.int32)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.asarray(md.face_vertex_indices, np.int32)))
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateDoubleSidedAttr(double_sided)
    if md.normals is not None:
        m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(md.normals, np.float32)))
        m.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    if md.colors is not None:
        pv = m.CreateDisplayColorPrimvar(UsdGeom.Tokens.vertex)
        pv.Set(Vt.Vec3fArray.FromNumpy(np.asarray(md.colors, np.float32)))
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    m.CreateExtentAttr([Gf.Vec3f(*map(float, lo)), Gf.Vec3f(*map(float, hi))])
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(material)
    return m


def _capsule(stage, path, length, radius, material, collider=False):
    """로컬 원점에서 -Z 방향으로 length 만큼 뻗은 캡슐."""
    c = UsdGeom.Capsule.Define(stage, path)
    c.CreateAxisAttr(UsdGeom.Tokens.z)
    c.CreateRadiusAttr(radius)
    c.CreateHeightAttr(max(length - 2 * radius, 1e-4))
    c.AddTranslateOp().Set(Gf.Vec3d(0, 0, -length / 2))
    UsdShade.MaterialBindingAPI.Apply(c.GetPrim()).Bind(material)
    if collider:
        UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    return c


def _physx_body_tuning(prim, lin_damp=0.3, ang_damp=2.0, iters=16):
    """PhysxSchema 없이(usd-core 환경) PhysX 전용 속성을 직접 기록. Isaac Sim 에서 그대로 인식된다."""
    prim.AddAppliedSchema("PhysxRigidBodyAPI")
    prim.CreateAttribute("physxRigidBody:linearDamping", Sdf.ValueTypeNames.Float).Set(lin_damp)
    prim.CreateAttribute("physxRigidBody:angularDamping", Sdf.ValueTypeNames.Float).Set(ang_damp)
    prim.CreateAttribute("physxRigidBody:solverPositionIterationCount", Sdf.ValueTypeNames.Int).Set(iters)
    prim.CreateAttribute("physxRigidBody:solverVelocityIterationCount", Sdf.ValueTypeNames.Int).Set(4)


def _quat_down_to(d) -> Gf.Quatd:
    """로컬 -Z 축을 방향 d 로 돌리는 회전."""
    return Gf.Rotation(Gf.Vec3d(0, 0, -1), Gf.Vec3d(*map(float, d))).GetQuat()


# ---------------------------------------------------------------------------
# 씬 구성 요소
# ---------------------------------------------------------------------------
def build_environment(stage, cfg: FarmConfig, mats):
    UsdPhysics.Scene.Define(stage, "/World/physicsScene").CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    stage.GetPrimAtPath("/World/physicsScene").CreateAttribute(
        "physics:gravityMagnitude", Sdf.ValueTypeNames.Float
    ).Set(9.81)

    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(2500.0)
    sun.CreateAngleAttr(1.0)
    UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-35, 20, 0))
    dome = UsdLux.DomeLight.Define(stage, "/World/Lights/Sky")
    dome.CreateIntensityAttr(700.0)

    _box(stage, "/World/Ground", (cfg.row_length / 2 - 1, 0, -0.01), (cfg.row_length + 6, cfg.n_rows * cfg.row_pitch + 4, 0.02), mats["floor"])

    for r in range(cfg.n_rows):
        y0 = row_center_y(cfg, r)
        base = f"/World/Farm/Row_{r:02d}"
        _xform(stage, base)
        gz = cfg.gutter_height - cfg.gutter_depth / 2
        _box(stage, f"{base}/Gutter", (cfg.row_length / 2, y0, gz), (cfg.row_length, cfg.gutter_width, cfg.gutter_depth), mats["gutter"])
        # 배지(흙) 윗면
        _box(stage, f"{base}/Substrate", (cfg.row_length / 2, y0, cfg.gutter_height + 0.005), (cfg.row_length - 0.04, cfg.gutter_width - 0.04, 0.01), mats["soil"], collider=False)
        n_posts = int(cfg.row_length / cfg.post_spacing) + 1
        post_h = cfg.gutter_height - cfg.gutter_depth
        for i in range(n_posts):
            x = min(i * cfg.post_spacing, cfg.row_length - 0.05) + 0.025
            p = UsdGeom.Cylinder.Define(stage, f"{base}/Posts/Post_{i:02d}")
            p.CreateRadiusAttr(0.025)
            p.CreateHeightAttr(post_h)
            p.CreateAxisAttr(UsdGeom.Tokens.z)
            p.AddTranslateOp().Set(Gf.Vec3d(x, y0, post_h / 2))
            UsdPhysics.CollisionAPI.Apply(p.GetPrim())
            UsdShade.MaterialBindingAPI.Apply(p.GetPrim()).Bind(mats["metal"])


def build_plant(stage, plant: Plant, mats) -> str:
    """포기 1개 = Foliage + Stems (+ Flowers) mesh (world 좌표로 구워져 있음, 충돌체 없음)."""
    root = f"/World/Farm/Row_{plant.row:02d}/Plants/Plant_{plant.id:04d}"
    prim = _xform(stage, root).GetPrim()
    prim.CreateAttribute("strawberry:plantId", Sdf.ValueTypeNames.Int, custom=True).Set(plant.id)
    if plant.state is not None:
        prim.CreateAttribute("strawberry:gdd", Sdf.ValueTypeNames.Float, custom=True).Set(plant.state.gdd_fruit)
    parts = [(_mesh(stage, f"{root}/Foliage", plant.foliage, mats["plant"], double_sided=True), "leaf"),
             (_mesh(stage, f"{root}/Stems", plant.stems, mats["plant"]), "stem")]
    if plant.flowers is not None:
        parts.append((_mesh(stage, f"{root}/Flowers", plant.flowers, mats["plant"], double_sided=True), "flower"))
    for p, part in parts:
        p.GetPrim().CreateAttribute("strawberry:part", Sdf.ValueTypeNames.String, custom=True).Set(part)
    return root


def build_berry(stage, spec: BerrySpec, mats, rng, physics: bool) -> dict:
    root = f"/World/Farm/Row_{spec.row:02d}/Berries/Berry_{spec.id:04d}"
    q = _quat_down_to(spec.direction)
    fruit_md = make_fruit_mesh(spec.shape, spec.ripeness, n_rings=24, n_seg=32)
    calyx_md = make_calyx_mesh(rng, spec.shape.radius)
    stage_name, harvestable = classify_stage(fruit_md.color_ratio, spec.ripeness)

    berry = _xform(stage, root).GetPrim()
    for k, v, t in [
        ("strawberry:id", spec.id, Sdf.ValueTypeNames.Int),
        ("strawberry:ripeness", spec.ripeness, Sdf.ValueTypeNames.Float),
        ("strawberry:colorRatio", fruit_md.color_ratio, Sdf.ValueTypeNames.Float),
        ("strawberry:stage", stage_name, Sdf.ValueTypeNames.String),
        ("strawberry:harvestable", harvestable, Sdf.ValueTypeNames.Bool),
    ]:
        berry.CreateAttribute(k, t, custom=True).Set(v)

    # 절단점 위쪽 과경은 포기의 Stems mesh 에 들어 있다. 여기서는 절단점 아래(Stub)부터.
    fruit = _xform(stage, f"{root}/Fruit", spec.cut_point, q)
    _capsule(stage, f"{root}/Fruit/Stub", spec.cut_offset, 0.0013, mats["stem"], collider=True)
    _mesh(stage, f"{root}/Fruit/Calyx", calyx_md, mats["stem"], z_offset=-spec.cut_offset, double_sided=True)
    body = _mesh(stage, f"{root}/Fruit/Body", fruit_md, mats["berry"], z_offset=-spec.cut_offset - 0.001)
    UsdPhysics.CollisionAPI.Apply(body.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(body.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)

    mass = fruit_mass(spec.shape)
    if physics:
        # kinematicEnabled 를 미리 만들어 둬야 런타임에 True 로 바꿔 '집게로 고정'을 흉내낼 수 있다
        UsdPhysics.RigidBodyAPI.Apply(fruit.GetPrim()).CreateKinematicEnabledAttr(False)
        UsdPhysics.MassAPI.Apply(fruit.GetPrim()).CreateMassAttr(mass)
        _physx_body_tuning(fruit.GetPrim(), ang_damp=1.0)

        # 과실을 절단점에 고정 (body0 비움 = world). 해제하면 과실만 떨어진다
        cut = UsdPhysics.FixedJoint.Define(stage, f"{root}/CutJoint")
        cut.CreateBody1Rel().SetTargets([fruit.GetPath()])
        cut.CreateLocalPos0Attr(Gf.Vec3f(*map(float, spec.cut_point)))
        cut.CreateLocalRot0Attr(Gf.Quatf(q))
        cut.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        cut.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        cut.CreateJointEnabledAttr(True)

    d = spec.to_dict()
    d.update(
        color_ratio=fruit_md.color_ratio,
        stage=stage_name,
        harvestable=bool(harvestable),
        mass_kg=mass,
        diameter_mm=2 * spec.shape.radius * 1e3,
        physics=physics,
        prim=root,
        fruit_prim=f"{root}/Fruit",
        cut_joint=f"{root}/CutJoint" if physics else None,
        # 그리퍼 접근 방향: 통로 쪽(거터 바깥)에서 수평으로 들어온다
        approach_dir=[0.0, -float(spec.side), 0.0],
    )
    return d


def _crate(stage, path, center_bottom, mats, size=CRATE_SIZE, wall=0.006):
    """위가 열린 상자 (바닥 + 벽 4개). center_bottom = 바닥 윗면 중심."""
    sx, sy, sz = size
    cx, cy, cz = center_bottom
    _xform(stage, path)
    _box(stage, f"{path}/Floor", (cx, cy, cz - wall / 2), (sx, sy, wall), mats["crate"])
    _box(stage, f"{path}/WallXp", (cx + sx / 2 - wall / 2, cy, cz + sz / 2), (wall, sy, sz), mats["crate"])
    _box(stage, f"{path}/WallXn", (cx - sx / 2 + wall / 2, cy, cz + sz / 2), (wall, sy, sz), mats["crate"])
    _box(stage, f"{path}/WallYp", (cx, cy + sy / 2 - wall / 2, cz + sz / 2), (sx, wall, sz), mats["crate"])
    _box(stage, f"{path}/WallYn", (cx, cy - sy / 2 + wall / 2, cz + sz / 2), (sx, wall, sz), mats["crate"])


def build_station_and_cart(stage, cfg: FarmConfig, mats, aisles) -> dict:
    """상자 교환대(빈 상자 3개 + 가득 찬 상자 놓는 칸) + 수확 카트(카트 위 상자, 키네마틱)."""
    table_z = 0.75
    y_mid = aisles[len(aisles) // 2]["start"][1]
    _box(stage, "/World/Station/Table", (STATION_X, y_mid, table_z - 0.02), (0.6, 1.5, 0.04), mats["metal"])
    empties = []
    for i in range(3):
        y = y_mid - 0.45 + i * 0.32
        _crate(stage, f"/World/Station/EmptyCrate_{i}", (STATION_X, y, table_z), mats)
        empties.append([STATION_X, y, table_z])
    full_zone = [STATION_X - 0.6, y_mid, 0.0]
    _xform(stage, "/World/Station/FullCrateZone", full_zone)

    # 수확 카트: 실제 로봇(AMR+리프트+암)을 붙이기 전까지 쓰는 자리표시자. 통째로 키네마틱 강체.
    a0 = aisles[0]
    cart_pos = [0.0, a0["start"][1], 0.0]
    cart = _xform(stage, "/World/Cart", cart_pos)
    UsdPhysics.RigidBodyAPI.Apply(cart.GetPrim()).CreateKinematicEnabledAttr(True)
    _box(stage, "/World/Cart/Base", (0, 0, 0.15), (0.7, 0.5, 0.3), mats["cart"])
    _box(stage, "/World/Cart/Deck", (0, 0, CART_DECK_Z - 0.02), (0.45, 0.35, 0.04), mats["metal"])
    _crate(stage, "/World/Cart/Crate", (0, 0, CART_DECK_Z), mats)
    _xform(stage, "/World/Cart/ArmMount", (0.25, 0, 0.30))  # 로봇 암/리프트를 붙일 자리
    return {
        "station_x": STATION_X,
        "empty_crates": empties,
        "full_crate_zone": full_zone,
        "cart_prim": "/World/Cart",
        "cart_crate_floor_local": [0.0, 0.0, CART_DECK_Z],
        "crate_size": list(CRATE_SIZE),
        "crate_slots_local": CrateSlots(CRATE_SIZE).slots.tolist(),
    }


def build(cfg: FarmConfig, out_path: str, physics_mode: str = "ripe") -> dict:
    rng = np.random.default_rng(cfg.seed + 1000)
    stage = Usd.Stage.CreateNew(out_path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())

    mats = {
        "berry": _material(stage, "/World/Looks/Strawberry", (0.7, 0.05, 0.05), roughness=0.32, use_display_color=True, clearcoat=0.4),
        "stem": _material(stage, "/World/Looks/Stem", (0.20, 0.42, 0.13), roughness=0.6),
        # 잎·줄기는 정점 색(잎맥, 잎 나이, 줄기 밑동 붉은 기)을 그대로 쓴다
        "plant": _material(stage, "/World/Looks/Plant", (0.14, 0.38, 0.10), roughness=0.55, use_display_color=True),
        "gutter": _material(stage, "/World/Looks/Gutter", (0.92, 0.92, 0.90), roughness=0.4),
        "soil": _material(stage, "/World/Looks/Soil", (0.25, 0.18, 0.12), roughness=0.95),
        "metal": _material(stage, "/World/Looks/Metal", (0.62, 0.64, 0.66), roughness=0.35),
        "floor": _material(stage, "/World/Looks/Floor", (0.70, 0.70, 0.68), roughness=0.8),
        "crate": _material(stage, "/World/Looks/Crate", (0.55, 0.55, 0.55), roughness=0.6),
        "cart": _material(stage, "/World/Looks/Cart", (0.95, 0.80, 0.10), roughness=0.5),
    }

    build_environment(stage, cfg, mats)

    berries, plants_gt = [], []
    for plant in generate_farm(cfg):
        path = build_plant(stage, plant, mats)
        plants_gt.append({"id": plant.id, "row": plant.row, "crown": plant.crown.tolist(), "prim": path,
                          "n_leaves": plant.n_leaves, "n_trusses": plant.n_trusses,
                          "gdd": plant.state.gdd_fruit if plant.state else None,
                          "counts": plant.counts, "berry_ids": [b.id for b in plant.berries]})
        for spec in plant.berries:
            # physics_mode: all = 전부 물리, ripe = 수확 대상만 물리(나머지 정적, 가벼움), none = 전부 정적
            if physics_mode == "all":
                phys = True
            elif physics_mode == "none":
                phys = False
            else:
                phys = spec.ripeness >= 0.6  # 착색률 판정 전 대략적 필터 (경계 과실도 물리 포함)
            berries.append(build_berry(stage, spec, mats, rng, phys))

    aisles = aisle_waypoints(cfg)
    for a in aisles:
        _xform(stage, f"/World/Paths/Aisle_{a['aisle']}/Start", a["start"])
        _xform(stage, f"/World/Paths/Aisle_{a['aisle']}/End", a["end"])
    station = build_station_and_cart(stage, cfg, mats, aisles)

    stage.GetRootLayer().Save()
    gt = {
        "usd": os.path.abspath(out_path),
        "config": asdict(cfg),
        "physics_mode": physics_mode,
        "aisles": aisles,
        "station": station,
        "plants": plants_gt,
        "berries": berries,
    }
    return gt


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="out/strawberry_farm.usd")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--rows", type=int, default=2)
    ap.add_argument("--length", type=float, default=6.0)
    ap.add_argument("--physics", choices=["ripe", "all", "none"], default="ripe")
    ap.add_argument("--day", type=float, default=75.0, help="정식 후 일수 (생육 단계)")
    ap.add_argument("--tmax", type=float, default=None, help="온실 일 최고기온 [°C]")
    ap.add_argument("--tmin", type=float, default=None, help="온실 일 최저기온 [°C]")
    args = ap.parse_args(argv)

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    cfg = FarmConfig(n_rows=args.rows, row_length=args.length, seed=args.seed, day=args.day)
    if args.tmax is not None:
        cfg.growth.tmax = args.tmax
    if args.tmin is not None:
        cfg.growth.tmin = args.tmin
    gt = build(cfg, args.out, args.physics)
    gt_path = os.path.splitext(args.out)[0] + "_gt.json"
    with open(gt_path, "w", encoding="utf-8") as f:
        json.dump(gt, f, ensure_ascii=False, indent=1)

    n = len(gt["berries"])
    n_h = sum(b["harvestable"] for b in gt["berries"])
    n_p = sum(b["physics"] for b in gt["berries"])
    n_pl = len(gt["plants"])
    n_lf = sum(p["n_leaves"] for p in gt["plants"])
    tot = {k: sum(p["counts"].get(k, 0) for p in gt["plants"]) for k in ("bud", "flower", "harvested", "aborted")}
    print(f"[build_scene] {args.out}: 정식 {args.day:g}일째, 포기 {n_pl}개 (잎 {n_lf}장)")
    print(f"              봉오리 {tot['bud']} / 꽃 {tot['flower']} / 과실 {n} (수확 대상 {n_h}, 물리 적용 {n_p})"
          f" / 수확된 자리 {tot['harvested']} / 자리 없어 생략 {tot['aborted']} → GT {gt_path}")


if __name__ == "__main__":
    main()
