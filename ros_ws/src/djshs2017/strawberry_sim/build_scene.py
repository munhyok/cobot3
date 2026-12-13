"""딸기 고설재배 비닐하우스 1동 USD 씬 생성기.

Isaac Sim 없이 `pip install usd-core numpy` 만으로도 실행되고, Isaac Sim 의 python.sh 로도 실행된다.

    # 하우스 1동 전체 (기본: 농진청 6벤치형 7.6 m × 70 m, 베드 6줄 × 65 m, 약 3,900포기)
    python build_scene.py --out out/strawberry_house.usd
    # 개발용: 구조는 전체, 포기는 0~5 m 구간만, 근접용 고해상도
    python build_scene.py --out out/house_dev.usd --x-range 0 5 --detail high

    # Isaac Sim python
    ~/isaacsim/python.sh build_scene.py --out out/strawberry_house.usd

출력
    <out>.usd               : 하우스(바닥·골조·조명·물리 씬) + 통로 웨이포인트. 베드는 payload 로 연결
    <out>_beds/bed_XX.usd   : 베드 1줄 = 거터 + 기둥 + 포기(잎·줄기·꽃) + 딸기(물리/절단 관절 포함)
    <out>_gt.json           : 하우스 치수, 통로, 포기·딸기별 ground truth (위치, 절단점, 성숙도, 생육 정보, prim 경로)
    딸기 수거 구역(상자 교환대)·로봇은 아직 넣지 않는다. 출입구 쪽 front_margin(3 m) 공간을 비워 둔다.

prim 구조 (하우스 씬 기준)
    /World/House/Floor, /World/House/Frame (서까래·도리), /World/House/Cover (--cover)
    /World/Farm/Row_00                    ← payload: <out>_beds/bed_00.usd
      Gutter, Substrate, Posts/Post_000
      Plants/Plant_00003   Foliage / Stems / Flowers  Mesh (world 좌표로 구워짐, 충돌체 없음)
      Berries/Berry_00007  (strawberry:* 커스텀 속성: ripeness, colorRatio, stage, harvestable, order)
        Fruit      RigidBody  원점 = 절단점. Stub(절단점~꽃받침 과경, 그리퍼가 무는 곳) + Calyx + Body
        CutJoint   FixedJoint world ↔ Fruit  ← physics:jointEnabled=False 로 바꾸면 "절단" → 과실만 떨어짐
      Looks/…              베드 파일 안 재질 (payload 는 자기 안의 재질만 참조 가능)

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

from farm_layout import BerrySpec, FarmConfig, Plant, aisle_waypoints, iter_beds, row_center_y  # noqa: E402
from harvest_utils import classify_stage, quat_from_matrix  # noqa: E402
from plant_mesh import merge_meshes, tube_mesh  # noqa: E402
from strawberry_mesh import fruit_mass_properties, make_calyx_mesh, make_fruit_collision_mesh, make_fruit_mesh  # noqa: E402
from scene_paths import project_path  # noqa: E402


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


def _physx_collision_tuning(prim, radius):
    """cm 크기 과실/과경에 맞춘 접촉 여유 [m]. 성장 크기에 비례한다."""
    prim.AddAppliedSchema("PhysxCollisionAPI")
    prim.CreateAttribute("physxCollision:contactOffset", Sdf.ValueTypeNames.Float).Set(float(min(0.0005, 0.05 * radius)))
    prim.CreateAttribute("physxCollision:restOffset", Sdf.ValueTypeNames.Float).Set(0.0)


def _quat_down_to(d) -> Gf.Quatd:
    """로컬 -Z 축을 방향 d 로 돌리는 회전."""
    return Gf.Rotation(Gf.Vec3d(0, 0, -1), Gf.Vec3d(*map(float, d))).GetQuat()


# ---------------------------------------------------------------------------
# 씬 구성 요소
# ---------------------------------------------------------------------------
def _materials(stage, root: str) -> dict:
    """재질 묶음. 베드 파일(payload)은 자기 안의 재질만 참조할 수 있어서 파일마다 따로 만든다."""
    return {
        "berry": _material(stage, f"{root}/Looks/Strawberry", (0.7, 0.05, 0.05), roughness=0.32, use_display_color=True, clearcoat=0.4),
        "stem": _material(stage, f"{root}/Looks/Stem", (0.20, 0.42, 0.13), roughness=0.6),
        # 잎·줄기·꽃은 정점 색(잎맥, 잎 나이, 줄기 밑동 붉은 기, 꽃잎)을 그대로 쓴다
        "plant": _material(stage, f"{root}/Looks/Plant", (0.14, 0.38, 0.10), roughness=0.55, use_display_color=True),
        "gutter": _material(stage, f"{root}/Looks/Gutter", (0.92, 0.92, 0.90), roughness=0.4),
        "soil": _material(stage, f"{root}/Looks/Soil", (0.25, 0.18, 0.12), roughness=0.95),
        "metal": _material(stage, f"{root}/Looks/Metal", (0.62, 0.64, 0.66), roughness=0.35),
        "floor": _material(stage, f"{root}/Looks/Floor", (0.32, 0.32, 0.30), roughness=0.85),  # 바닥 부직포/멀칭
    }


def _arch_profile(cfg: FarmConfig, n: int = 24) -> np.ndarray:
    """단동 하우스 단면 (YZ): 측벽 수직 → 지붕 반타원 → 반대쪽 측벽."""
    hw = cfg.house_width / 2
    th = np.linspace(np.pi, 0.0, n)
    roof = np.stack([hw * np.cos(th), cfg.sidewall_height + (cfg.ridge_height - cfg.sidewall_height) * np.sin(th)], axis=1)
    return np.vstack([[[-hw, 0.0]], roof, [[hw, 0.0]]])


def build_house(stage, cfg: FarmConfig, mats):
    """바닥 + 하우스 골조(서까래·도리) + (선택) 비닐 피복 + 조명 + 물리 씬."""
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

    x0, x1 = cfg.house_x_range
    W = cfg.house_width
    _box(stage, "/World/House/Floor", ((x0 + x1) / 2, 0, -0.01), (x1 - x0, W, 0.02), mats["floor"])
    # 바깥 땅 (하우스 밖으로 걸어 나가도 떨어지지 않게)
    _box(stage, "/World/Ground", ((x0 + x1) / 2, 0, -0.03), (x1 - x0 + 10, W + 10, 0.02), mats["soil"])

    # 골조: 서까래(아치 파이프) arch_spacing 간격 + 도리(길이 방향 파이프) 5줄. 시각 요소 (충돌체 없음)
    prof = _arch_profile(cfg)
    parts = []
    n_arch = int(np.floor((x1 - x0) / cfg.arch_spacing)) + 1
    for k in range(n_arch):
        x = min(x0 + k * cfg.arch_spacing, x1)
        pts = np.column_stack([np.full(len(prof), x), prof[:, 0], prof[:, 1]])
        parts.append(tube_mesh(pts, 0.0127, n_side=6, color0=np.array([0.70, 0.71, 0.72])))  # φ25.4 mm 파이프
    for j in (1, 6, 12, 18, 23):  # 측벽 위 · 지붕 · 용마루
        y, z = prof[j]
        parts.append(tube_mesh(np.array([[x0, y, z], [x1, y, z]]), 0.0127, n_side=6, color0=np.array([0.70, 0.71, 0.72])))
    _mesh(stage, "/World/House/Frame", merge_meshes(parts), mats["frame"])

    if cfg.cover:  # 비닐: 반투명 단면 sweep (끝벽 포함 안 함)
        P = np.vstack([np.column_stack([np.full(len(prof), x), prof[:, 0], prof[:, 1]]) for x in (x0, x1)])
        n = len(prof)
        quads = np.array([[i, i + 1, n + i + 1, n + i] for i in range(n - 1)], np.int32)
        from strawberry_mesh import MeshData, vertex_normals
        counts = np.full(len(quads), 4, np.int32)
        md = MeshData(P.astype(np.float32), counts, quads.ravel(), None, None)
        md.normals = vertex_normals(md.points, counts, md.face_vertex_indices)
        _mesh(stage, "/World/House/Cover", md, mats["cover"], double_sided=True)


def build_bed_structure(stage, cfg: FarmConfig, mats, base: str, row: int):
    """고설 베드 1줄: 베드(거터) + 배지 윗면 + 지지 기둥."""
    y0 = row_center_y(cfg, row)
    gz = cfg.gutter_height - cfg.gutter_depth / 2
    _box(stage, f"{base}/Gutter", (cfg.row_length / 2, y0, gz), (cfg.row_length, cfg.gutter_width, cfg.gutter_depth), mats["gutter"])
    # 배지(흙) 윗면
    _box(stage, f"{base}/Substrate", (cfg.row_length / 2, y0, cfg.gutter_height + 0.005), (cfg.row_length - 0.04, cfg.gutter_width - 0.04, 0.01), mats["soil"], collider=False)
    n_posts = int(cfg.row_length / cfg.post_spacing) + 1
    post_h = cfg.gutter_height - cfg.gutter_depth
    for i in range(n_posts):
        x = min(i * cfg.post_spacing, cfg.row_length - 0.05) + 0.025
        p = UsdGeom.Cylinder.Define(stage, f"{base}/Posts/Post_{i:03d}")
        p.CreateRadiusAttr(0.025)
        p.CreateHeightAttr(post_h)
        p.CreateAxisAttr(UsdGeom.Tokens.z)
        p.AddTranslateOp().Set(Gf.Vec3d(x, y0, post_h / 2))
        UsdPhysics.CollisionAPI.Apply(p.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(p.GetPrim()).Bind(mats["metal"])


def build_plant(stage, plant: Plant, mats, base: str) -> str:
    """포기 1개 = Foliage + Stems (+ Flowers) mesh (world 좌표로 구워져 있음, 충돌체 없음). base 기준 상대 경로 반환."""
    rel = f"Plants/Plant_{plant.id:05d}"
    root = f"{base}/{rel}"
    prim = _xform(stage, root).GetPrim()
    prim.CreateAttribute("strawberry:plantId", Sdf.ValueTypeNames.Int, custom=True).Set(plant.id)
    prim.CreateAttribute("strawberry:line", Sdf.ValueTypeNames.Int, custom=True).Set(plant.line)
    if plant.state is not None:
        prim.CreateAttribute("strawberry:gdd", Sdf.ValueTypeNames.Float, custom=True).Set(plant.state.gdd_fruit)
    parts = [(_mesh(stage, f"{root}/Foliage", plant.foliage, mats["plant"], double_sided=True), "leaf"),
             (_mesh(stage, f"{root}/Stems", plant.stems, mats["plant"]), "stem")]
    if plant.flowers is not None:
        parts.append((_mesh(stage, f"{root}/Flowers", plant.flowers, mats["plant"], double_sided=True), "flower"))
    for p, part in parts:
        p.GetPrim().CreateAttribute("strawberry:part", Sdf.ValueTypeNames.String, custom=True).Set(part)
    return rel


FRUIT_RES = {"high": (24, 32), "low": (14, 18)}  # 과실 mesh (링 수, 둘레 분할)


def build_berry(stage, spec: BerrySpec, mats, rng, physics: bool, base: str, world_base: str, detail: str = "low") -> dict:
    """과실 1개. base = 이 stage 안의 베드 경로, world_base = 최종 하우스 씬에서의 베드 경로 (GT 용)."""
    rel = f"Berries/Berry_{spec.id:05d}"
    root = f"{base}/{rel}"
    q = _quat_down_to(spec.direction)
    fruit_md = make_fruit_mesh(spec.shape, spec.ripeness, *FRUIT_RES[detail])
    collision_md = make_fruit_collision_mesh(spec.shape)
    properties = fruit_mass_properties(spec.shape, spec.density)
    # 곡선 과경의 호 길이 대신 실제 절단점~꽃받침 거리를 사용한다.
    calyx_distance = float(np.linalg.norm(np.subtract(spec.calyx_point, spec.cut_point)))
    body_offset = -calyx_distance - 0.001
    center = properties.center + np.array([0.0, 0.0, body_offset])
    diagonal, axes = np.linalg.eigh(properties.inertia)
    if np.any(diagonal <= 0):
        raise ValueError("Fruit inertia must be positive")
    if np.linalg.det(axes) < 0:
        axes[:, 0] *= -1
    principal = quat_from_matrix(axes)
    calyx_md = make_calyx_mesh(rng, spec.shape.radius)
    stage_name, harvestable = classify_stage(fruit_md.color_ratio, spec.ripeness)

    berry = _xform(stage, root).GetPrim()
    for k, v, t in [
        ("strawberry:id", spec.id, Sdf.ValueTypeNames.Int),
        ("strawberry:ripeness", spec.ripeness, Sdf.ValueTypeNames.Float),
        ("strawberry:colorRatio", fruit_md.color_ratio, Sdf.ValueTypeNames.Float),
        ("strawberry:stage", stage_name, Sdf.ValueTypeNames.String),
        ("strawberry:harvestable", harvestable, Sdf.ValueTypeNames.Bool),
        ("strawberry:order", spec.order, Sdf.ValueTypeNames.Int),
        ("strawberry:shapeSource", spec.shape.source, Sdf.ValueTypeNames.String),
        ("strawberry:profileId", spec.shape.profile_id, Sdf.ValueTypeNames.String),
        ("strawberry:sizeFraction", spec.size_frac, Sdf.ValueTypeNames.Float),
    ]:
        berry.CreateAttribute(k, t, custom=True).Set(v)

    # 절단점 위쪽 과경은 포기의 Stems mesh 에 들어 있다. 여기서는 절단점 아래(Stub)부터.
    fruit = _xform(stage, f"{root}/Fruit", spec.cut_point, q)
    stub = _capsule(stage, f"{root}/Fruit/Stub", calyx_distance, 0.0013, mats["stem"], collider=True)
    _physx_collision_tuning(stub.GetPrim(), 0.0013)
    _mesh(stage, f"{root}/Fruit/Calyx", calyx_md, mats["stem"], z_offset=-calyx_distance, double_sided=True)
    _mesh(stage, f"{root}/Fruit/Body", fruit_md, mats["berry"], z_offset=body_offset)
    collider = _mesh(stage, f"{root}/Fruit/Collision", collision_md, mats["berry"], z_offset=body_offset)
    collider.CreatePurposeAttr(UsdGeom.Tokens.guide)
    collider.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    UsdPhysics.CollisionAPI.Apply(collider.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(collider.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    collider.GetPrim().AddAppliedSchema("PhysxConvexHullCollisionAPI")
    collider.GetPrim().CreateAttribute("physxConvexHullCollision:hullVertexLimit", Sdf.ValueTypeNames.Int).Set(64)
    _physx_collision_tuning(collider.GetPrim(), min(spec.shape.radius, spec.shape.length / 2))

    mass = properties.mass
    if physics:
        # kinematicEnabled 를 미리 만들어 둬야 런타임에 True 로 바꿔 '집게로 고정'을 흉내낼 수 있다
        UsdPhysics.RigidBodyAPI.Apply(fruit.GetPrim()).CreateKinematicEnabledAttr(False)
        mass_api = UsdPhysics.MassAPI.Apply(fruit.GetPrim())
        mass_api.CreateMassAttr(mass)
        mass_api.CreateDensityAttr(spec.density)
        mass_api.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, center)))
        mass_api.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float, diagonal)))
        mass_api.CreatePrincipalAxesAttr(Gf.Quatf(float(principal[0]), Gf.Vec3f(*map(float, principal[1:]))))
        _physx_body_tuning(fruit.GetPrim(), ang_damp=1.0)

        # 과실을 절단점에 고정 (body0 비움 = world). 해제하면 과실만 떨어진다
        cut = UsdPhysics.FixedJoint.Define(stage, f"{root}/CutJoint")
        cut.CreateBody1Rel().SetTargets([fruit.GetPath()])
        cut.CreateLocalPos0Attr(Gf.Vec3f(*map(float, spec.cut_point)))
        cut.CreateLocalRot0Attr(Gf.Quatf(q))
        cut.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
        cut.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        cut.CreateJointEnabledAttr(True)

    wroot = f"{world_base}/{rel}"
    d = spec.to_dict()
    d.update(
        color_ratio=fruit_md.color_ratio,
        stage=stage_name,
        harvestable=bool(harvestable),
        mass_kg=mass,
        volume_m3=properties.volume,
        density_kg_m3=spec.density,
        center_of_mass_local_m=center.tolist(),
        inertia_tensor_kg_m2=properties.inertia.tolist(),
        diameter_mm=2 * spec.shape.radius * 1e3,
        length_mm=spec.shape.length * 1e3,
        body_extent_mm=(np.ptp(fruit_md.points, axis=0) * 1e3).tolist(),
        physics=physics,
        prim=wroot,
        fruit_prim=f"{wroot}/Fruit",
        collider_prim=f"{wroot}/Fruit/Collision",
        collider_approximation="convexHull",
        collider_vertices=len(collision_md.points),
        collider_hull_vertex_limit=64,
        cut_joint=f"{wroot}/CutJoint" if physics else None,
        # 그리퍼 접근 방향: 통로 쪽(베드 바깥)에서 수평으로 들어온다
        approach_dir=[0.0, -float(spec.side), 0.0],
    )
    return d


def _wants_physics(spec: BerrySpec, physics_mode: str) -> bool:
    # all = 전부 물리, ripe = 수확 대상만 물리(나머지 정적, 가벼움), none = 전부 정적
    if physics_mode == "all":
        return True
    if physics_mode == "none":
        return False
    return spec.ripeness >= 0.6  # 착색률 판정 전 대략적 필터 (경계 과실도 물리 포함)


def build(cfg: FarmConfig, out_path: str, physics_mode: str = "ripe", progress: bool = False) -> dict:
    """하우스 씬을 만든다.

    <out>.usd                 : 하우스(바닥·골조·조명·물리 씬) + 통로 웨이포인트 + 베드마다 payload 1개
    <out>_beds/bed_XX.usd     : 베드 1줄 (거터·기둥·포기·딸기). Isaac Sim 에서 베드 단위로 load/unload 가능
    """
    rng = np.random.default_rng(cfg.seed + 1000)
    out_path = str(project_path(out_path))
    stem = os.path.splitext(os.path.basename(out_path))[0]
    bed_dir = os.path.join(os.path.dirname(out_path), f"{stem}_beds")
    os.makedirs(bed_dir, exist_ok=True)

    stage = Usd.Stage.CreateNew(out_path)
    if cfg.shape_source == "d4":
        stage.GetRootLayer().customLayerData = {
            "shapeSource": "https://github.com/imanlab/strawberry-pp-w-r-dataset",
            "dataAttribution": "Tafuro et al., Strawberry picking point localization ripeness and weight estimation, ICRA 2022, pp. 2295-2302; Intelligent Manipulation Lab",
            "dataLicense": "CC-BY-NC-SA (source README does not specify version); noncommercial",
            "shapeInference": "2D silhouette profiles revolved to infer hidden surfaces",
        }
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    mats = _materials(stage, "/World")
    mats["frame"] = _material(stage, "/World/Looks/Frame", (0.70, 0.71, 0.72), roughness=0.35, use_display_color=True)
    mats["cover"] = _material(stage, "/World/Looks/Cover", (0.92, 0.95, 0.97), roughness=0.1)
    UsdShade.Shader(stage.GetPrimAtPath("/World/Looks/Cover/Surface")).CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(0.15)
    build_house(stage, cfg, mats)
    _xform(stage, "/World/Farm")

    berries, plants_gt = [], []
    for row, plants in iter_beds(cfg):
        bed_file = os.path.join(bed_dir, f"bed_{row:02d}.usd")
        bstage = Usd.Stage.CreateNew(bed_file)
        bstage.GetRootLayer().customLayerData = dict(stage.GetRootLayer().customLayerData)
        UsdGeom.SetStageUpAxis(bstage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(bstage, 1.0)
        base = f"/Row_{row:02d}"
        bstage.SetDefaultPrim(UsdGeom.Xform.Define(bstage, base).GetPrim())
        bmats = _materials(bstage, base)
        world_base = f"/World/Farm/Row_{row:02d}"
        build_bed_structure(bstage, cfg, bmats, base, row)
        for plant in plants:
            rel = build_plant(bstage, plant, bmats, base)
            plants_gt.append({"id": plant.id, "row": plant.row, "line": plant.line, "crown": plant.crown.tolist(),
                              "prim": f"{world_base}/{rel}", "n_leaves": plant.n_leaves, "n_trusses": plant.n_trusses,
                              "gdd": plant.state.gdd_fruit if plant.state else None,
                              "counts": plant.counts, "berry_ids": [b.id for b in plant.berries]})
            for spec in plant.berries:
                berries.append(build_berry(bstage, spec, bmats, rng, _wants_physics(spec, physics_mode), base, world_base, cfg.detail))
        bstage.GetRootLayer().Save()
        del bstage, plants
        # 하우스 씬에서 베드를 payload 로 연결 (경로: 하우스 파일 기준 상대)
        prim = UsdGeom.Xform.Define(stage, world_base).GetPrim()
        prim.GetPayloads().AddPayload(f"./{stem}_beds/bed_{row:02d}.usd")
        if progress:
            print(f"  bed {row + 1}/{cfg.n_rows}: 포기 {sum(1 for p in plants_gt if p['row'] == row)}, "
                  f"딸기 누적 {len(berries)}", flush=True)

    aisles = aisle_waypoints(cfg)
    for a in aisles:
        _xform(stage, f"/World/Paths/Aisle_{a['aisle']}/Start", a["start"])
        _xform(stage, f"/World/Paths/Aisle_{a['aisle']}/End", a["end"])

    stage.GetRootLayer().Save()
    return {
        "usd": os.path.basename(out_path),
        "bed_files": [f"{stem}_beds/bed_{row:02d}.usd" for row in range(cfg.n_rows)],
        "house": cfg.house_info(),
        "config": asdict(cfg),
        "physics_mode": physics_mode,
        "aisles": aisles,
        "plants": plants_gt,
        "berries": berries,
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="out/strawberry_house.usd")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--rows", type=int, default=None, help="베드 줄 수 (기본 6 = 7.6 m 하우스)")
    ap.add_argument("--length", type=float, default=None, help="베드 길이 [m] (기본 65)")
    ap.add_argument("--x-range", type=float, nargs=2, default=None, metavar=("X0", "X1"),
                    help="이 구간에만 포기를 심는다 (하우스·베드 구조는 전체). 개발용")
    ap.add_argument("--detail", choices=["low", "high"], default="low", help="잎·과실 mesh 해상도")
    ap.add_argument("--cover", action="store_true", help="비닐 피복 mesh 추가 (반투명)")
    ap.add_argument("--physics", choices=["ripe", "all", "none"], default="ripe")
<<<<<<< HEAD:ws/src/djshs2017/strawberry_sim/build_scene.py
    ap.add_argument("--fruit-mode", choices=["mature", "growth"], default="mature",
                    help="mature: 다 자란 과실 + 비교용 살짝 덜 자란 과실 (기본) / growth: 생육 모델 그대로 (봉오리·꽃·녹색과)")
    ap.add_argument("--shape-source", choices=["d4", "procedural"], default="d4", help="형상: D4 윤곽 추정값(기본) / 기존 무작위 생성")
    ap.add_argument("--fruit-density", type=float, default=950.0, help="과실 밀도 [kg/m³], 기본 950")
    ap.add_argument("--unripe-fraction", type=float, default=None, help="mature 모드에서 살짝 덜 자란 과실 비율 (기본 0.3)")
=======
>>>>>>> f0b06622babfee6e6830357adc8518b93be6c698:ros_ws/src/djshs2017/strawberry_sim/build_scene.py
    ap.add_argument("--day", type=float, default=75.0, help="정식 후 일수 (생육 단계)")
    ap.add_argument("--tmax", type=float, default=None, help="온실 일 최고기온 [°C]")
    ap.add_argument("--tmin", type=float, default=None, help="온실 일 최저기온 [°C]")
    args = ap.parse_args(argv)

    args.out = str(project_path(args.out))

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
<<<<<<< HEAD:ws/src/djshs2017/strawberry_sim/build_scene.py
    cfg = FarmConfig(seed=args.seed, day=args.day, detail=args.detail, cover=args.cover, fruit_mode=args.fruit_mode,
                     shape_source=args.shape_source, fruit_density=args.fruit_density,
=======
    cfg = FarmConfig(seed=args.seed, day=args.day, detail=args.detail, cover=args.cover,
>>>>>>> f0b06622babfee6e6830357adc8518b93be6c698:ros_ws/src/djshs2017/strawberry_sim/build_scene.py
                     populate_x=tuple(args.x_range) if args.x_range else None)
    if args.rows is not None:
        cfg.n_rows = args.rows
    if args.length is not None:
        cfg.row_length = args.length
    if args.tmax is not None:
        cfg.growth.tmax = args.tmax
    if args.tmin is not None:
        cfg.growth.tmin = args.tmin
    h = cfg.house_info()
    print(f"[build_scene] 하우스 {h['width']:.1f} m × {h['length']:.0f} m = {h['area_m2']:.0f} m² "
          f"({h['area_m2'] / 3.3058:.0f}평), 베드 {cfg.n_rows}줄 × {cfg.row_length:g} m", flush=True)
    gt = build(cfg, args.out, args.physics, progress=True)
    gt_path = os.path.splitext(args.out)[0] + "_gt.json"
    with open(gt_path, "w", encoding="utf-8") as f:
        json.dump(gt, f, ensure_ascii=False, indent=None if len(gt["berries"]) > 2000 else 1)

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
