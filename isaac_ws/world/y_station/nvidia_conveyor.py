"""적재 로봇 덱과 Y 교환대 컨베이어의 겉모습을 NVIDIA 컨베이어 에셋(ConveyorBelt_A06)으로 바꾼다.

두 부분으로 나뉜다 (둘 다 pxr 만 필요, Isaac 앱 불필요)
  1) 경량 에셋 만들기: 원본 A06 (2.00 × 1.15 × 2.31 m, 약 11.3만 면) 에서 벨트·옆 프레임 2개·밑판만 꺼내 약 4.2만 면으로 줄인다.
         python.sh nvidia_conveyor.py --src <받은 폴더>/ConveyorBelt_A06.usd      → assets/nvidia_conveyor/deck_belt_a06.usd
     다리·볼트·덮개·전선관·스티커와 원본 충돌체는 넣지 않는다.
     원점 = 벨트 윗면 가운데, +X = 벨트 방향, 크기는 원본 그대로 (붙일 때 줄인다).
  2) 벨트에 붙이기: set_deck_style (로봇 덱), set_station_style (교환대 벨트 5개)

겉모습을 바꿔도 물리는 바뀌지 않는다: 상자가 닿는 면은 기존 벨트의 상자 모양 충돌체(<벨트>/Surface)와 표면 속도 그대로이고,
Surface 는 보이지 않게만 한다. 원본 A06 에도 구동(표면 속도) 설정은 들어 있지 않다 (고정된 벨트 충돌체만 있다).
"nvidia" 로 바꾸면 벨트 정보의 "slats" 가 빈 목록이 되어 매 스텝 가로줄을 옮기는 일이 없어진다 (벨트 무늬는 멈춰 보인다).

  3) 벨트 물리: set_deck_physics, set_station_physics (--belt-physics, 겉모습과 따로 고른다)
     원본 A06 의 충돌체(에셋마다 하나, 이음매를 합치지 않는다)·마찰·프레임 충돌체를 쓴다. 구동은 원본에 없어 기존 표면 속도를 쓴다.
"""

from __future__ import annotations

import argparse
import os
import shutil
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ASSET = HERE / "assets" / "nvidia_conveyor" / "deck_belt_a06.usd"
ASSET_COL = ASSET.with_name("deck_belt_a06_collision.usd")  # 충돌체용 (모양만, 재질·무늬 없음)
STYLES = ("legacy", "nvidia")
SRC_FRAME = "/World/SM_ConveyorBelt_A06_02"
SRC_BELT = "/World/Belt/SM_ConveyorBelt_A06_Belt_02"
SRC_LEN, SRC_WID, SRC_TOP_Z = 2.0, 0.9, 1.781  # 원본 벨트 길이·폭·윗면 높이 [m] (extract 가 실제 메시와 대조한다)
BELT_TEXTURES = {  # OmniPBR 입력: (파일, 색 공간)
    "diffuse_texture": ("T_ConveyorBelt_A01_Belt_Albedo.png", "sRGB"),
    "normalmap_texture": ("T_ConveyorBelt_A01_Belt_Normal.png", "raw"),
    "ORM_texture": ("T_ConveyorBelt_A01_Belt_ORM.png", "raw"),
}
ALU = ((0.80, 0.81, 0.83), 0.45, 1.0)  # 프레임 색 = 기존 덱의 알루미늄 (y_station_usd.LOOKS["alu"])
NV_PRIM, NV_LEGS = "NvidiaBelt", "NvidiaLegs"  # 벨트의 겉모습 prim 아래에 붙는 이름
Z_SCALE = 0.4  # 높이 배율 (덱 길이 배율 0.80 / 2.00 과 같다)
MAX_UNIT = 0.8  # 에셋 하나로 덮는 가장 긴 벨트 [m]
RAIL_DROP, RAIL_MID_Y = 0.178, 0.476  # 원본 옆 프레임: 벨트 윗면에서 밑면까지, 중심선에서 프레임 가운데까지 [m]
STATION_BELTS = ("stem", "pivot", "a_out", "b_feed", "b_store")
LEGACY_PARTS = ("Slats", "DrumHead", "DrumTail", "RailL", "RailR")  # nvidia 일 때 끄는 기존 겉모습


def belt_scale(length: float, width: float) -> tuple[float, float, float]:
    """원본 → 벨트 크기 배율 (길이, 폭, 높이). 높이는 덱과 교환대의 프레임 두께가 같도록 고정값이다."""
    return length / SRC_LEN, width / SRC_WID, Z_SCALE


def tiles_for(length: float) -> int:
    """긴 벨트(0.8 m 초과)는 둘 이상을 이어 붙인다. 하나를 늘리면 무늬와 프레임 구멍이 크게 늘어진다."""
    return max(1, int(np.ceil(length / MAX_UNIT - 1e-9)))


# --- --belt-physics nvidia 에서 쓰는 값 ---
NV_COL = "NvidiaCollision"  # 벨트 강체 아래: 에셋마다 벨트 충돌체 하나
NV_FRAME = "NvidiaFrame"  # 옆 프레임·밑판 충돌체
NV_MAT = "/World/PhysMat/NvidiaBelt"
NV_FRICTION, NV_COMBINE = 0.9, "max"  # 원본 재질 ConveyorBelt_Mat (정지·운동 마찰 0.9, 상대 재질과 비교해 큰 값)
NV_FRAME_METRIC = 0.4  # 원본 프레임 충돌체(meshSimplification)의 단순화 정도
FRAME_PARTS = ("RailL", "RailR", "Sheet")


# ---------------------------------------------------------------------------
# 1) 경량 에셋 만들기
# ---------------------------------------------------------------------------
def connected_parts(n_pts_welded: int, counts: np.ndarray, welded_idx: np.ndarray) -> np.ndarray:
    """면마다 속한 조각 번호 (꼭짓점을 나눠 쓰는 면끼리 한 조각)."""
    parent = np.arange(n_pts_welded)

    def find(a):
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    off = np.r_[0, np.cumsum(counts)]
    for i in range(len(counts)):
        f = welded_idx[off[i]:off[i + 1]]
        r = find(f[0])
        for q in f[1:]:
            parent[find(q)] = r
    return np.array([find(welded_idx[o]) for o in off[:-1]])


def _read_mesh(stage, path: str) -> dict:
    """메시를 원점 = 벨트 윗면 가운데인 좌표로 읽는다. uv·normal 은 면 꼭짓점마다 펼친 값."""
    from pxr import UsdGeom

    prim = stage.GetPrimAtPath(path)
    assert prim.IsValid(), f"원본에 {path} 가 없다 (ConveyorBelt_A06.usd 가 맞는지 확인)"
    m = UsdGeom.Mesh(prim)
    T = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(prim))  # 행 벡터 규약: p' = p · T
    p = np.array(m.GetPointsAttr().Get(), float) @ T[:3, :3] + T[3, :3]
    nrm = np.array(m.GetNormalsAttr().Get(), float) @ np.linalg.inv(T[:3, :3]).T
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-12)
    uv = np.array(UsdGeom.PrimvarsAPI(prim).GetPrimvar("st").ComputeFlattened(), float)
    counts, idx = np.array(m.GetFaceVertexCountsAttr().Get()), np.array(m.GetFaceVertexIndicesAttr().Get())
    assert len(nrm) == len(uv) == len(idx), "normal·uv 가 면 꼭짓점마다 있지 않다"
    if np.linalg.det(T[:3, :3]) < 0:
        raise ValueError("원본 변환이 거울 대칭이다 (면 방향이 뒤집힌다)")
    return {"prim": prim, "p": p - np.array([SRC_LEN / 2, 0.0, SRC_TOP_Z]), "n": nrm, "uv": uv, "counts": counts, "idx": idx}


def _write_mesh(stage, path: str, src: dict, faces: np.ndarray, mat) -> int:
    """src 에서 faces 만 골라 새 메시로 쓴다 (쓰지 않는 꼭짓점은 버린다)."""
    from pxr import Gf, Sdf, UsdGeom, UsdShade, Vt

    off = np.r_[0, np.cumsum(src["counts"])]
    corners = np.concatenate([np.arange(off[f], off[f + 1]) for f in faces])
    used, new_idx = np.unique(src["idx"][corners], return_inverse=True)
    pts = src["p"][used]
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts.astype(np.float32)))
    m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(src["counts"][faces].astype(np.int32)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(new_idx.ravel().astype(np.int32)))
    m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(src["n"][corners].astype(np.float32)))
    m.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateExtentAttr([Gf.Vec3f(*map(float, pts.min(0))), Gf.Vec3f(*map(float, pts.max(0)))])
    UsdGeom.PrimvarsAPI(m).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying).Set(
        Vt.Vec2fArray.FromNumpy(src["uv"][corners].astype(np.float32)))
    UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
    return len(faces)


def _belt_material(stage, path: str):
    """NVIDIA 벨트 재질 (OmniPBR + 텍스처 3장, 상대경로)."""
    from pxr import Sdf, UsdShade

    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, f"{path}/Shader")
    sh.SetSourceAsset(Sdf.AssetPath("OmniPBR.mdl"), "mdl")
    sh.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
    for name, (tex, space) in BELT_TEXTURES.items():
        sh.CreateInput(name, Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(f"./textures/{tex}"))
        sh.GetInput(name).GetAttr().SetColorSpace(space)
    sh.CreateInput("enable_ORM_texture", Sdf.ValueTypeNames.Bool).Set(True)
    sh.CreateOutput("out", Sdf.ValueTypeNames.Token)
    for out in (mat.CreateSurfaceOutput("mdl"), mat.CreateDisplacementOutput("mdl"), mat.CreateVolumeOutput("mdl")):
        out.ConnectToSource(sh.ConnectableAPI(), "out")
    return mat


def _alu_material(stage, path: str):
    from pxr import Gf, Sdf, UsdShade

    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, f"{path}/Shader")
    sh.CreateIdAttr("UsdPreviewSurface")
    sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*ALU[0]))
    sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(ALU[1])
    sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(ALU[2])
    mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput("surface", Sdf.ValueTypeNames.Token))
    return mat


def extract(src_usd: Path | str, out_usd: Path | str = ASSET) -> dict:
    """원본 A06 → 경량 에셋. 텍스처는 원본 옆 Textures/ 에서 복사한다. 반환: 조각별 면 수."""
    from pxr import Usd, UsdGeom

    src_usd, out_usd = Path(src_usd), Path(out_usd)
    src = Usd.Stage.Open(str(src_usd))
    assert src, f"원본을 열 수 없다: {src_usd}"
    tex_dir = src_usd.parent / "Textures"
    missing = [t for t, _ in BELT_TEXTURES.values() if not (tex_dir / t).exists()]
    assert not missing, f"벨트 텍스처가 없다: {tex_dir} 에 {missing}"
    frame, belt = _read_mesh(src, SRC_FRAME), _read_mesh(src, SRC_BELT)
    bmin, bmax = belt["p"].min(0), belt["p"].max(0)
    assert np.allclose([bmin[0], bmax[0], bmin[1], bmax[1], bmax[2]], [-SRC_LEN / 2, SRC_LEN / 2, -SRC_WID / 2, SRC_WID / 2, 0.0],
                       atol=2e-3), f"벨트 치수가 예상과 다르다: {bmin} ~ {bmax}"

    # 프레임 메시에서 조각을 고른다: 벨트 길이만큼 긴 조각 = 옆 프레임 2개 + 밑판 (다리·볼트·덮개는 모두 짧다)
    _, weld = np.unique(np.round(frame["p"], 5), axis=0, return_inverse=True)
    weld = weld.ravel()
    part = connected_parts(weld.max() + 1, frame["counts"], weld[frame["idx"]])
    off = np.r_[0, np.cumsum(frame["counts"])]
    keep = {}
    for r in np.unique(part):
        f = np.flatnonzero(part == r)
        v = frame["p"][np.unique(np.concatenate([frame["idx"][off[i]:off[i + 1]] for i in f]))]
        lo, hi = v.min(0), v.max(0)
        if hi[0] - lo[0] < 0.95 * SRC_LEN:
            continue
        name = "Sheet" if lo[1] < 0 < hi[1] else "RailL" if lo[1] > 0 else "RailR"
        assert name not in keep, f"{name} 조각이 둘 이상이다"
        keep[name] = f
    assert sorted(keep) == ["RailL", "RailR", "Sheet"], f"고른 조각이 예상과 다르다: {sorted(keep)}"

    out_usd.parent.mkdir(parents=True, exist_ok=True)
    (out_usd.parent / "textures").mkdir(exist_ok=True)
    for t, _ in BELT_TEXTURES.values():
        shutil.copyfile(tex_dir / t, out_usd.parent / "textures" / t)
    if out_usd.exists():
        out_usd.unlink()
    st = Usd.Stage.CreateNew(str(out_usd))
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    root = UsdGeom.Xform.Define(st, "/DeckBelt")
    st.SetDefaultPrim(root.GetPrim())
    belt_mat, alu = _belt_material(st, "/DeckBelt/Looks/Belt"), _alu_material(st, "/DeckBelt/Looks/Frame")
    faces = {"Belt": _write_mesh(st, "/DeckBelt/Belt", belt, np.arange(len(belt["counts"])), belt_mat)}
    for name, f in keep.items():
        faces[name] = _write_mesh(st, f"/DeckBelt/{name}", frame, f, alu)
    st.GetRootLayer().Save()
    _write_collision_asset({"Belt": (belt, np.arange(len(belt["counts"]))), **{n: (frame, f) for n, f in keep.items()}},
                           out_usd.with_name(ASSET_COL.name))
    return faces


def _write_collision_asset(parts: dict, out: Path):
    """충돌체용 파일: 벨트와 프레임 조각의 모양만 (크기·원점은 겉모습 에셋과 같다)."""
    from pxr import Usd, UsdGeom, Vt

    if out.exists():
        out.unlink()
    st = Usd.Stage.CreateNew(str(out))
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(st, 1.0)
    st.SetDefaultPrim(UsdGeom.Xform.Define(st, "/Collision").GetPrim())
    for name, (src, faces) in parts.items():
        off = np.r_[0, np.cumsum(src["counts"])]
        idx = src["idx"][np.concatenate([np.arange(off[f], off[f + 1]) for f in faces])]
        # 면마다 나뉜 꼭짓점을 합친다: 충돌체는 이어진 면이어야 단순화가 된다
        pts, new_idx = np.unique(np.round(src["p"][idx], 6), axis=0, return_inverse=True)
        m = UsdGeom.Mesh.Define(st, f"/Collision/{name}")
        m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts.astype(np.float32)))
        m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(src["counts"][faces].astype(np.int32)))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(new_idx.ravel().astype(np.int32)))
        m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        m.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.array([pts.min(0), pts.max(0)], np.float32)))
    st.GetRootLayer().Save()


# ---------------------------------------------------------------------------
# 2) 벨트에 붙이기
# ---------------------------------------------------------------------------
def _place(stage, path: str, x: float, length: float, width: float, lane_z: float, layer_dir: str | None):
    """경량 에셋 하나를 벨트 좌표 x 에 length × width 크기로 놓는다 (윗면 = lane_z)."""
    from pxr import Gf, UsdGeom

    if not ASSET.exists():
        raise FileNotFoundError(f"{ASSET} 가 없다. README 의 'NVIDIA 벨트' 절차로 먼저 만든다")
    g = UsdGeom.Xform.Define(stage, path)
    ref = str(ASSET)
    if layer_dir is not None:
        ref = os.path.relpath(ref, layer_dir).replace(os.sep, "/")
        ref = ref if ref.startswith(".") else "./" + ref
    g.GetPrim().GetReferences().SetReferences([])
    g.GetPrim().GetReferences().AddReference(ref)
    g.ClearXformOpOrder()
    g.AddTranslateOp().Set(Gf.Vec3d(float(x), 0.0, float(lane_z)))
    g.AddScaleOp().Set(Gf.Vec3f(*map(float, belt_scale(length, width))))
    g.GetPrim().SetInstanceable(True)  # 여러 번 놓아도 모양은 하나만 올린다


def _place_legs(stage, vis: str, width: float, lane_z: float):
    """기존 다리(Leg_i)를 새 옆 프레임 밑에 맞춘 다리 <vis>/NvidiaLegs. 기존 다리가 없으면(덱, 피벗) 만들지 않는다."""
    from pxr import Gf, UsdGeom, UsdShade

    old = []
    while stage.GetPrimAtPath(f"{vis}/Leg_{len(old)}").IsValid():
        old.append(stage.GetPrimAtPath(f"{vis}/Leg_{len(old)}"))
    if not old:
        return
    UsdGeom.Xform.Define(stage, f"{vis}/{NV_LEGS}").GetPrim().SetActive(True)
    top, y = lane_z - RAIL_DROP * Z_SCALE, RAIL_MID_Y * width / SRC_WID
    for i, p in enumerate(old):
        t, size = p.GetAttribute("xformOp:translate").Get(), p.GetAttribute("xformOp:scale").Get()
        leg = UsdGeom.Cube.Define(stage, f"{vis}/{NV_LEGS}/Leg_{i}")
        leg.CreateSizeAttr(1.0)
        leg.ClearXformOpOrder()
        leg.AddTranslateOp().Set(Gf.Vec3d(t[0], float(np.copysign(y, t[1])), top / 2))
        leg.AddScaleOp().Set(Gf.Vec3f(size[0], size[1], top))
        mat = UsdShade.MaterialBindingAPI(p).GetDirectBinding().GetMaterial()
        if mat:
            UsdShade.MaterialBindingAPI.Apply(leg.GetPrim()).Bind(mat)


def set_belt_style(stage, belt: dict, vis: str, style: str, length: float, width: float, lane_z: float,
                   layer_dir: str | None = None, tiles: int = 1) -> dict:
    """이미 만들어진 벨트 하나의 겉모습을 legacy ↔ nvidia 로 바꾼다. belt(벨트 정보)도 같이 고친다.

    belt: _add_straight_belt 의 반환값 ("prim" 만 있으면 된다). vis: 겉모습 prim. tiles: 길이 방향으로 이어 붙일 개수.
    layer_dir: 파일로 저장할 장면이면 그 폴더 (에셋을 상대경로로 참조). None 이면 절대경로 (실행 중에만 쓰는 장면).
    충돌체·표면 속도·질량·관절은 건드리지 않는다. 물리를 시작하기 전에 부른다.
    """
    from pxr import UsdGeom

    if style not in STYLES:
        raise ValueError(f"벨트 종류는 {STYLES} 중 하나다: {style}")
    surface = stage.GetPrimAtPath(f"{belt['prim']}/Surface")
    assert surface.IsValid() and stage.GetPrimAtPath(vis).IsValid(), f"{belt['prim']} 의 벨트면이나 겉모습({vis})이 없다"
    nvidia = style == "nvidia"
    if nvidia:
        UsdGeom.Xform.Define(stage, f"{vis}/{NV_PRIM}").GetPrim().SetActive(True)
        n = length / tiles
        for i in range(tiles):
            _place(stage, f"{vis}/{NV_PRIM}/Unit_{i}", -length / 2 + (i + 0.5) * n, n, width, lane_z, layer_dir)
        _place_legs(stage, vis, width, lane_z)
    else:
        for name in (NV_PRIM, NV_LEGS):
            if stage.GetPrimAtPath(f"{vis}/{name}").IsValid():
                stage.GetPrimAtPath(f"{vis}/{name}").SetActive(False)
    for p in stage.GetPrimAtPath(vis).GetAllChildren():  # 꺼 둔 것까지
        if p.GetName() in LEGACY_PARTS or p.GetName().startswith("Leg_"):
            p.SetActive(not nvidia)
    img = UsdGeom.Imageable(surface)  # 충돌체는 보이지 않아도 그대로 일한다
    img.MakeInvisible() if nvidia else img.MakeVisible()
    slats = stage.GetPrimAtPath(f"{vis}/Slats")
    belt["slats"] = [] if nvidia or not slats.IsValid() else [str(c.GetPath()) for c in slats.GetChildren()]
    belt["style"] = style
    return belt


def set_deck_style(stage, deck: dict, style: str, length: float, width: float, lane_z: float, layer_dir: str | None = None) -> dict:
    """로봇 덱 벨트 (겉모습이 벨트 강체의 자식이라 로봇과 같이 움직인다). deck = info["robot"]["deck"]."""
    return set_belt_style(stage, deck, f"{deck['prim']}/Visual", style, length, width, lane_z, layer_dir)


def set_station_style(stage, station: dict, layout, style: str, layer_dir: str | None = None) -> dict:
    """Y 교환대 벨트 5개. station = info["station"] ("deck" 은 로봇 것이므로 건드리지 않는다).

    피벗은 겉모습(Visual/pivot) 아래에 붙으므로 set_pivot 이 주는 rotateZ 로 같이 돈다.
    """
    for name in [n for n in station["belts"] if n != "deck"]:
        b = layout.belts[name]
        set_belt_style(stage, station["belts"][name], f"{station['root']}/Visual/{name}", style, b.length, b.width,
                       layout.cfg.lane_z, layer_dir, tiles=tiles_for(b.length))
    return station


# ---------------------------------------------------------------------------
# 3) 벨트 물리 (--belt-physics)
# ---------------------------------------------------------------------------
def _nvidia_belt_material(stage):
    """원본 A06 벨트의 물리 재질과 같은 값."""
    from pxr import Sdf, UsdPhysics, UsdShade

    m = UsdShade.Material.Define(stage, NV_MAT)
    api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
    api.CreateStaticFrictionAttr(NV_FRICTION)
    api.CreateDynamicFrictionAttr(NV_FRICTION)
    api.CreateRestitutionAttr(0.0)
    m.GetPrim().AddAppliedSchema("PhysxMaterialAPI")
    m.GetPrim().CreateAttribute("physxMaterial:frictionCombineMode", Sdf.ValueTypeNames.Token, False, Sdf.VariabilityUniform).Set(NV_COMBINE)
    return m


def _collider(stage, path: str, part: str, x: float, length: float, width: float, lane_z: float, approx: str, layer_dir, phys=None):
    """에셋 조각 하나의 충돌체 (보이지 않는다). 놓는 자리와 배율은 _place 와 같다."""
    from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

    if not ASSET_COL.exists():
        raise FileNotFoundError(f"{ASSET_COL} 가 없다. README 의 'NVIDIA 벨트' 절차로 먼저 만든다")
    m = UsdGeom.Mesh.Define(stage, path)
    p = m.GetPrim()
    ref = str(ASSET_COL)
    if layer_dir is not None:
        ref = os.path.relpath(ref, layer_dir).replace(os.sep, "/")
        ref = ref if ref.startswith(".") else "./" + ref
    p.GetReferences().SetReferences([])
    p.GetReferences().AddReference(ref, f"/Collision/{part}")
    m.ClearXformOpOrder()
    m.AddTranslateOp().Set(Gf.Vec3d(float(x), 0.0, float(lane_z)))
    m.AddScaleOp().Set(Gf.Vec3f(*map(float, belt_scale(length, width))))
    m.CreatePurposeAttr(UsdGeom.Tokens.guide)
    UsdPhysics.CollisionAPI.Apply(p)
    UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr(approx)
    if approx == "meshSimplification":
        p.AddAppliedSchema("PhysxTriangleMeshSimplificationCollisionAPI")
        p.CreateAttribute("physxTriangleMeshSimplificationCollision:metric", Sdf.ValueTypeNames.Float).Set(NV_FRAME_METRIC)
    if phys is not None:
        UsdShade.MaterialBindingAPI.Apply(p).Bind(phys, UsdShade.Tokens.weakerThanDescendants, "physics")


def _units(length: float):
    """벨트를 덮는 에셋들의 (가운데 x, 길이). 겉모습과 같은 개수로 나눈다."""
    n = tiles_for(length)
    return [(-length / 2 + (i + 0.5) * length / n, length / n) for i in range(n)]


def _swap_belt_collider(stage, belt: dict, kind: str, b, lane_z: float, layer_dir):
    """벨트면 충돌체를 기존 상자(Surface) ↔ 에셋마다 하나씩인 볼록 충돌체로 바꾼다. 강체·표면 속도는 같은 것을 쓴다."""
    from pxr import UsdGeom, UsdPhysics

    if kind not in STYLES:
        raise ValueError(f"벨트 물리는 {STYLES} 중 하나다: {kind}")
    surface, col = stage.GetPrimAtPath(f"{belt['prim']}/Surface"), f"{belt['prim']}/{NV_COL}"
    assert surface.IsValid(), f"{belt['prim']} 에 벨트면(Surface)이 없다"
    if kind == "nvidia":
        mat = _nvidia_belt_material(stage)
        UsdGeom.Xform.Define(stage, col).GetPrim().SetActive(True)
        for i, (x, n) in enumerate(_units(b.length)):  # 합치지 않는다: 이음매의 실제 충돌을 본다
            _collider(stage, f"{col}/Belt_{i}", "Belt", x, n, b.width, lane_z, "convexHull", layer_dir, mat)
    elif stage.GetPrimAtPath(col).IsValid():
        stage.GetPrimAtPath(col).SetActive(False)
    UsdPhysics.CollisionAPI(surface).CreateCollisionEnabledAttr(kind != "nvidia")  # 둘이 겹치면 원인을 가릴 수 없다
    belt["physics"] = kind


def _frame_colliders(stage, root: str, kind: str, b, lane_z: float, approx: str, layer_dir, xy=None, yaw_deg=0.0):
    """옆 프레임·밑판 충돌체를 root 아래에 만든다. 벨트 강체에 넣으면 프레임 면에도 벨트 속도가 걸리므로 따로 둔다."""
    from pxr import Gf, UsdGeom

    if kind != "nvidia":
        if stage.GetPrimAtPath(root).IsValid():
            stage.GetPrimAtPath(root).SetActive(False)
        return
    g = UsdGeom.Xform.Define(stage, root)
    g.GetPrim().SetActive(True)
    g.ClearXformOpOrder()
    x, y = xy if xy is not None else b.center
    g.AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), 0.0))
    g.AddRotateZOp().Set(float(yaw_deg))
    for i, (ux, n) in enumerate(_units(b.length)):
        for part in FRAME_PARTS:
            _collider(stage, f"{root}/{part}_{i}", part, ux, n, b.width, lane_z, approx, layer_dir)


def set_deck_physics(stage, robot: dict, layout, kind: str, layer_dir: str | None = None) -> dict:
    """로봇 덱: 벨트 충돌체·마찰을 NVIDIA 것으로. 강체(동적)와 MiR250 고정 관절은 그대로다.

    프레임 충돌체는 모듈 강체(가이드·스토퍼와 같은 강체) 아래에 둔다. 움직이는 강체라 조각마다 볼록 충돌체다.
    """
    b, z = layout.belts["deck"], layout.cfg.lane_z
    _swap_belt_collider(stage, robot["deck"], kind, b, z, layer_dir)
    _frame_colliders(stage, f"{robot['module_prim']}/{NV_FRAME}", kind, b, z, "convexHull", layer_dir)
    return robot


def set_station_physics(stage, station: dict, layout, kind: str, layer_dir: str | None = None) -> dict:
    """교환대 벨트 5개. 벨트는 원본처럼 키네마틱, 고정 프레임은 원본처럼 정적 meshSimplification.

    피벗 프레임은 같이 돌아야 하므로 키네마틱 강체 + 볼록 충돌체다. 피벗을 돌리는 쪽(데모, integration_v2)이 이미 벨트와
    같은 rotateZ 를 넣고 있는 겉모습 prim(Visual/pivot)을 그 강체로 쓴다 → 부르는 쪽은 고칠 것이 없다.
    """
    from pxr import UsdPhysics

    z = layout.cfg.lane_z
    for name in [n for n in station["belts"] if n != "deck"]:
        b, info = layout.belts[name], station["belts"][name]
        _swap_belt_collider(stage, info, kind, b, z, layer_dir)
        if name == "pivot":
            vis = stage.GetPrimAtPath(info["visual"])
            if kind == "nvidia":
                UsdPhysics.RigidBodyAPI.Apply(vis).CreateKinematicEnabledAttr(True)
            elif vis.HasAPI(UsdPhysics.RigidBodyAPI):
                vis.RemoveProperty("physics:kinematicEnabled")
                vis.RemoveAPI(UsdPhysics.RigidBodyAPI)
            _frame_colliders(stage, f"{info['visual']}/{NV_FRAME}", kind, b, z, "convexHull", layer_dir, xy=(0.0, 0.0))
        else:
            _frame_colliders(stage, f"{station['root']}/{NV_FRAME}/{name}", kind, b, z, "meshSimplification", layer_dir, yaw_deg=b.yaw_deg)
    return station


def main(argv=None):
    ap = argparse.ArgumentParser(description="NVIDIA ConveyorBelt_A06 → 경량 에셋")
    ap.add_argument("--src", required=True, help="받은 ConveyorBelt_A06.usd (옆에 Textures/ 폴더)")
    ap.add_argument("--out", default=str(ASSET))
    a = ap.parse_args(argv)
    faces = extract(a.src, a.out)
    print(f"[nvidia_conveyor] 충돌체용 {ASSET_COL.name} 도 만들었다")
    print(f"[nvidia_conveyor] {a.out}: 면 {sum(faces.values())}개 {faces}")


if __name__ == "__main__":
    main()
