"""딸기 고설재배 비닐하우스 1동 USD 씬 생성기.

Isaac Sim 없이 `pip install usd-core numpy` 만으로도 실행되고, Isaac Sim 의 python.sh 로도 실행된다.

    # 하우스 1동 전체 (기본: 베드 6줄 × 30 m)
    python build_scene.py --out out/strawberry_house.usd
    # 개발용: 구조는 전체, 포기는 0~5 m 구간만
    python build_scene.py --out out/house_dev.usd --x-range 0 5

    # Isaac Sim python
    ~/isaacsim/python.sh build_scene.py --out out/strawberry_house.usd

포기와 딸기는 태호님이 만든 모종 변형 USD (world/variants/v2/strawberry_plant_*.usd) 를 자리마다 참조한다.
어느 자리에 어느 변형을 심을지는 farm_layout.plant_slots() 가 seed 로 정한다.

출력
    <out>.usd               : 하우스(바닥·골조·조명·물리 씬) + 통로 웨이포인트. 베드는 payload 로 연결
    <out>_beds/bed_XX.usd   : 베드 1줄 = 거터 + 기둥 + 모종 (변형 USD 참조)
    <out>_gt.json           : 하우스 치수, 통로, 포기·딸기별 ground truth (위치, 절단점, 성숙도, prim 경로)
    딸기 수거 구역(상자 교환대)·로봇은 아직 넣지 않는다. 출입구 쪽 front_margin(3 m) 공간을 비워 둔다.

prim 구조 (하우스 씬 기준, world/1m_test_v2.usd 와 같은 경로)
    /World/House/Floor, /World/House/Frame (서까래·도리), /World/House/Cover (--cover)
    /World/Farm/Row_00                    ← payload: <out>_beds/bed_00.usd
      Gutter, Substrate, Posts/Post_000
      PlantsV2/Plant_00003                 Xform (translate + rotateZ) = 포기 밑동 자리, strawberry:plantId / line / variant
        Strawberry                         ← reference: world/variants/v2/strawberry_plant_*.usd (밑동을 원점으로 옮기는 translate:crown)
          Plant/Foliage                    잎
          Plant/Variant/Truss_0/Stalk      화방 줄기
          Plant/Variant/Truss_0/Fruit_0    딸기 (strawberry:* 커스텀 속성: id, ripeness, stage, harvestable, order, berryAsset)
            Berry / Calyx / Stub           원점 = 꽃받침, 로컬 +Z = 과실 끝 방향
      Looks/…                              베드 구조 재질

    모종 USD 에는 강체·관절이 없다. 절단 물리는 수확 쪽 (PlantVariantCutter) 이 실행 중에 붙인다.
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

from farm_layout import FarmConfig, PlantSlot, aisle_waypoints, load_variants, plant_slots, row_center_y  # noqa: E402
from plant_mesh import merge_meshes, tube_mesh  # noqa: E402
from scene_paths import PROJECT_DIR, project_path  # noqa: E402



def _find_variants_dir():
    """태호님 모종 변형 폴더 = 저장소 루트/world/variants/v2. 이 코드 폴더에서 위로 올라가며 찾는다."""
    for parent in PROJECT_DIR.parents:
        candidate = parent / "world" / "variants" / "v2"
        if (candidate / "variants.json").is_file():
            return candidate
    return PROJECT_DIR / "world" / "variants" / "v2"  # 없는 경로. build() 가 --variants 를 안내한다


DEFAULT_VARIANTS = _find_variants_dir()
# 모종 USD 좌표계(/Strawberry) 에서 포기 밑동(크라운 바로 아래, 배지 윗면에 닿는 점) 위치 [m].
# 모종 원점이 밑동이 아니어서 이만큼 되돌려 놓아야 자리(PlantSlot.position)에 밑동이 온다.
# world/1m_test_v2.usd 의 xformOp:translate:crown 과 같은 값이고, xy 는 strawberry_asset/truss_math.py 의 CROWN 과 같다.
PLANT_BASE_IN_ASSET = (0.03707197777284893, 0.14346223196889518, 0.17154245454405626)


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


# ---------------------------------------------------------------------------
# 씬 구성 요소
# ---------------------------------------------------------------------------
def _materials(stage, root: str) -> dict:
    """하우스·베드 구조 재질. 베드 파일(payload)은 자기 안의 재질만 참조할 수 있어서 파일마다 따로 만든다.

    모종(잎·줄기·딸기) 재질은 변형 USD 안에 들어 있다.
    """
    return {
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


def build_plant(stage, slot: PlantSlot, variant: dict, asset_path: str, base: str, first_berry_id: int) -> str:
    """모종 1포기 = 변형 USD 참조. base 기준 상대 경로 반환.

    과실 prim(Fruit_j) 에는 strawberry:* 속성을 over 로 덧붙인다 (변형 USD 원본은 건드리지 않음).
    """
    rel = f"PlantsV2/Plant_{slot.id:05d}"
    root = f"{base}/{rel}"
    x = UsdGeom.Xform.Define(stage, root)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, slot.position)))
    x.AddRotateZOp().Set(float(slot.yaw_deg))
    prim = x.GetPrim()
    prim.CreateAttribute("strawberry:plantId", Sdf.ValueTypeNames.Int, custom=True).Set(slot.id)
    prim.CreateAttribute("strawberry:line", Sdf.ValueTypeNames.Int, custom=True).Set(slot.line)
    prim.CreateAttribute("strawberry:variant", Sdf.ValueTypeNames.String, custom=True).Set(slot.variant)
    asset = UsdGeom.Xform.Define(stage, f"{root}/Strawberry")
    asset.GetPrim().GetReferences().AddReference(asset_path)
    # 모종 USD 가 가진 translate op (값 없음) 뒤에 덧붙는다
    asset.AddTranslateOp(opSuffix="crown").Set(Gf.Vec3d(*(-c for c in PLANT_BASE_IN_ASSET)))
    for n, fr in enumerate(variant["fruits"]):
        fruit = stage.OverridePrim(f"{root}/Strawberry/{fruit_rel(fr)}")
        for k, v, t in [
            ("strawberry:id", first_berry_id + n, Sdf.ValueTypeNames.Int),
            ("strawberry:ripeness", fr["ripeness"], Sdf.ValueTypeNames.Float),
            ("strawberry:stage", "ripe" if fr["ripe"] else "unripe", Sdf.ValueTypeNames.String),
            ("strawberry:harvestable", fr["ripe"], Sdf.ValueTypeNames.Bool),
            ("strawberry:order", fr["order"], Sdf.ValueTypeNames.Int),
            ("strawberry:berryAsset", fr["berry"], Sdf.ValueTypeNames.String),
        ]:
            fruit.CreateAttribute(k, t, custom=True).Set(v)
    return rel


def fruit_rel(fr: dict) -> str:
    """모종 루트(Strawberry) 기준 과실 prim 경로."""
    return f"Plant/Variant/Truss_{fr['truss']}/Fruit_{fr['index']}"


def berry_gt(stage, slot: PlantSlot, fr: dict, berry_id: int, root: str, world_root: str, xf: UsdGeom.XformCache) -> dict:
    """과실 1개의 GT. root = 이 stage 안의 모종 루트(.../Strawberry), world_root = 하우스 씬에서의 같은 prim.

    베드 파일의 루트 prim 은 변환이 없어서 베드 stage 의 world 좌표가 곧 하우스 좌표다.
    """
    fruit = stage.GetPrimAtPath(f"{root}/{fruit_rel(fr)}")
    stub = fruit.GetChild("Stub")
    if not fruit.IsValid() or not stub.IsValid():
        raise ValueError(f"{slot.variant}: variants.json 과 USD 가 맞지 않습니다 ({fruit_rel(fr)})")
    m = xf.GetLocalToWorldTransform(fruit)
    wroot = f"{world_root}/{fruit_rel(fr)}"
    return {
        "id": berry_id, "plant_id": slot.id, "row": slot.row, "line": slot.line,
        "truss": fr["truss"], "index": fr["index"], "order": fr["order"], "berry_asset": fr["berry"],
        "shape_class": fr["shape_class"], "ripeness": fr["ripeness"],
        "stage": "ripe" if fr["ripe"] else "unripe", "harvestable": fr["ripe"],
        "length_mm": fr["length"] * 1e3, "diameter_mm": 2 * fr["max_radius"] * 1e3,
        "calyx_point": list(m.ExtractTranslation()),  # 과실 윗면 (Fruit 원점)
        "cut_point": list(xf.GetLocalToWorldTransform(stub).ExtractTranslation()),  # 꼭지(Stub) 가운데
        "direction": list(m.TransformDir(Gf.Vec3d(0, 0, 1)).GetNormalized()),  # 꽃받침 → 과실 끝
        "physics": False,  # 강체·절단 관절은 수확 쪽이 실행 중에 붙인다
        "prim": wroot, "fruit_prim": wroot, "body_prim": f"{wroot}/Berry/Body", "cut_joint": None,
        # 그리퍼 접근 방향: 통로 쪽(베드 바깥)에서 수평으로 들어온다
        "approach_dir": [0.0, -float(slot.line), 0.0],
    }


def build(cfg: FarmConfig, out_path: str, variants_dir: str | os.PathLike | None = None, progress: bool = False) -> dict:
    """하우스 씬을 만든다.

    <out>.usd                 : 하우스(바닥·골조·조명·물리 씬) + 통로 웨이포인트 + 베드마다 payload 1개
    <out>_beds/bed_XX.usd     : 베드 1줄 (거터·기둥·모종 참조). Isaac Sim 에서 베드 단위로 load/unload 가능
    """
    out_path = str(project_path(out_path))
    variants_dir = project_path(variants_dir) if variants_dir is not None else DEFAULT_VARIANTS
    if not (variants_dir / "variants.json").is_file():
        raise FileNotFoundError(f"모종 변형 폴더가 없습니다: {variants_dir}. "
                                "--variants 로 world/variants/v2 (variants.json 이 있는 폴더) 를 지정하세요.")
    variants = {v["file"]: v for v in load_variants(variants_dir)}
    stem = os.path.splitext(os.path.basename(out_path))[0]
    bed_dir = os.path.join(os.path.dirname(out_path), f"{stem}_beds")
    os.makedirs(bed_dir, exist_ok=True)

    stage = Usd.Stage.CreateNew(out_path)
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
    for row in range(cfg.n_rows):
        bed_file = os.path.join(bed_dir, f"bed_{row:02d}.usd")
        bstage = Usd.Stage.CreateNew(bed_file)
        UsdGeom.SetStageUpAxis(bstage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(bstage, 1.0)
        base = f"/Row_{row:02d}"
        bstage.SetDefaultPrim(UsdGeom.Xform.Define(bstage, base).GetPrim())
        bmats = _materials(bstage, base)
        world_base = f"/World/Farm/Row_{row:02d}"
        build_bed_structure(bstage, cfg, bmats, base, row)
        slots = plant_slots(cfg, row, list(variants), len(plants_gt))
        placed = []
        n_berry = len(berries)
        for slot in slots:
            variant = variants[slot.variant]
            # 참조 경로: 베드 파일 기준 상대
            asset = os.path.relpath(os.path.join(str(variants_dir), slot.variant), bed_dir).replace(os.sep, "/")
            rel = build_plant(bstage, slot, variant, asset, base, n_berry)
            placed.append((slot, variant, rel, n_berry))
            n_berry += len(variant["fruits"])
        xf = UsdGeom.XformCache()
        for slot, variant, rel, first_id in placed:
            ids = list(range(first_id, first_id + len(variant["fruits"])))
            plants_gt.append({"id": slot.id, "row": slot.row, "line": slot.line, "crown": list(slot.position),
                              "yaw_deg": slot.yaw_deg, "prim": f"{world_base}/{rel}", "variant": slot.variant,
                              "n_trusses": variant["k"], "berry_ids": ids})
            for bid, fr in zip(ids, variant["fruits"]):
                berries.append(berry_gt(bstage, slot, fr, bid, f"{base}/{rel}/Strawberry", f"{world_base}/{rel}/Strawberry", xf))
        bstage.GetRootLayer().Save()
        del bstage, xf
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
        "variants_dir": os.path.relpath(str(variants_dir), os.path.dirname(out_path)).replace(os.sep, "/"),
        "aisles": aisles,
        "plants": plants_gt,
        "berries": berries,
    }


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default="out/strawberry_house.usd")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--rows", type=int, default=None, help="베드 줄 수 (기본 6 = 7.6 m 하우스)")
    ap.add_argument("--length", type=float, default=None, help="베드 길이 [m] (기본 30)")
    ap.add_argument("--x-range", type=float, nargs=2, default=None, metavar=("X0", "X1"),
                    help="이 구간에만 포기를 심는다 (하우스·베드 구조는 전체). 개발용")
    ap.add_argument("--cover", action="store_true", help="비닐 피복 mesh 추가 (반투명)")
    ap.add_argument("--variants", default=None, help=f"모종 변형 USD 폴더 (기본: {DEFAULT_VARIANTS})")
    args = ap.parse_args(argv)

    args.out = str(project_path(args.out))

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    cfg = FarmConfig(seed=args.seed, cover=args.cover, populate_x=tuple(args.x_range) if args.x_range else None)
    if args.rows is not None:
        cfg.n_rows = args.rows
    if args.length is not None:
        cfg.row_length = args.length
    h = cfg.house_info()
    print(f"[build_scene] 하우스 {h['width']:.1f} m × {h['length']:.0f} m = {h['area_m2']:.0f} m² "
          f"({h['area_m2'] / 3.3058:.0f}평), 베드 {cfg.n_rows}줄 × {cfg.row_length:g} m", flush=True)
    gt = build(cfg, args.out, args.variants, progress=True)
    gt_path = os.path.splitext(args.out)[0] + "_gt.json"
    with open(gt_path, "w", encoding="utf-8") as f:
        json.dump(gt, f, ensure_ascii=False, indent=None if len(gt["berries"]) > 2000 else 1)

    n = len(gt["berries"])
    n_h = sum(b["harvestable"] for b in gt["berries"])
    print(f"[build_scene] {args.out}: 포기 {len(gt['plants'])}개 (변형 {len({p['variant'] for p in gt['plants']})}종), "
          f"과실 {n} (수확 대상 {n_h}) → GT {gt_path}")

if __name__ == "__main__":
    main()
