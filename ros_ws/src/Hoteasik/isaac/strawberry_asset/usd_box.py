"""수확상자·딸기 뭉치·채운 상자 USD 작성 (pxr 필요: ./isaac_py.sh 로 실행).

빈 상자
    /HarvestBox (Xform, defaultPrim, kind=component)
      Body, FloorHoles, Handle_Left, Handle_Right (Mesh)
      Looks/Plastic (OmniPBR.mdl + textures/harvest_box_vents.png — 통기구멍은 칠해진 무늬), Looks/Hole
      Collision/Floor, Wall_* (Cube, 보이지 않음, UsdPhysics.CollisionAPI — 정적 충돌체)
뭉치
    /Clump (Xform) / Berry_i (저해상도 딸기 참조, instanceable)
채운 상자
    /HarvestBox (Xform, kind=assembly)
      Box (빈 상자 참조)
      Fill/Clump_k (뭉치 참조, instanceable — 지오메트리는 뭉치 파일에 한 번만)
      Fill/Berry_k (개별 딸기: 저해상도 딸기 참조, instanceable — 림 위에서 옮긴 딸기·풀린 뭉치의 딸기)
      FillCollision (Mesh, 보이지 않음, CollisionAPI + MeshCollisionAPI approximation=none)
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

from PIL import Image

from box_math import BoxDims, MeshData, box_body_mesh, collision_slabs, floor_hole_discs, handle_mesh, vent_texture
from usd_berry import _rel

PLASTIC_ROUGH = 0.35
VENT_TEX = "textures/harvest_box_vents.png"
HOLE_COLOR = (0.005, 0.03, 0.008)


def _new_stage(path: Path) -> Usd.Stage:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(path)) if not path.exists() else Usd.Stage.Open(str(path))
    stage.GetRootLayer().Clear()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    return stage


def _mesh(stage, path: str, m: MeshData) -> UsdGeom.Mesh:
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(m.points, np.float32)))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.ascontiguousarray(m.counts, np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.ascontiguousarray(m.indices, np.int32)))
    mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(m.normals, np.float32)))
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    lo, hi = m.points.min(axis=0), m.points.max(axis=0)
    mesh.CreateExtentAttr([Gf.Vec3f(*map(float, lo)), Gf.Vec3f(*map(float, hi))])
    if getattr(m, "st", None) is not None:
        st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
        st.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(m.st, np.float32)))
    return mesh


def _omnipbr(stage, path: str, color, rough: float, texture: str | None = None) -> UsdShade.Material:
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Shader")
    shader.SetSourceAsset(Sdf.AssetPath("OmniPBR.mdl"), "mdl")
    shader.SetSourceAssetSubIdentifier("OmniPBR", "mdl")
    if texture:
        inp = shader.CreateInput("diffuse_texture", Sdf.ValueTypeNames.Asset)
        inp.Set(Sdf.AssetPath(texture))
        inp.GetAttr().SetColorSpace("sRGB")
    else:
        shader.CreateInput("diffuse_color_constant", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(float(rough))
    shader.CreateInput("metallic_constant", Sdf.ValueTypeNames.Float).Set(0.0)
    out = shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput("mdl").ConnectToSource(out)
    mat.CreateDisplacementOutput("mdl").ConnectToSource(out)
    mat.CreateVolumeOutput("mdl").ConnectToSource(out)
    return mat


def _bind(prim, mat):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def _matrix(R: np.ndarray, t) -> Gf.Matrix4d:
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = t
    return Gf.Matrix4d(M.T.tolist())  # 열벡터 → USD 행벡터 규약


def write_empty_box(path: Path, d: BoxDims = BoxDims()) -> None:
    path = Path(path)
    tex = path.parent / VENT_TEX
    tex.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(vent_texture(d), "RGB").save(tex)
    stage = _new_stage(path)
    root = UsdGeom.Xform.Define(stage, "/HarvestBox")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind(Kind.Tokens.component)
    plastic = _omnipbr(stage, "/HarvestBox/Looks/Plastic", None, PLASTIC_ROUGH, texture="./" + VENT_TEX)
    hole = _omnipbr(stage, "/HarvestBox/Looks/Hole", HOLE_COLOR, 0.8)
    for name, m, mat in (("Body", box_body_mesh(d), plastic), ("FloorHoles", floor_hole_discs(d), hole),
                         ("Handle_Left", handle_mesh(d, -1), plastic), ("Handle_Right", handle_mesh(d, +1), plastic)):
        _bind(_mesh(stage, f"/HarvestBox/{name}", m).GetPrim(), mat)
    UsdGeom.Scope.Define(stage, "/HarvestBox/Collision")
    for name, c, size, rot in collision_slabs(d):
        cube = UsdGeom.Cube.Define(stage, f"/HarvestBox/Collision/{name}")
        cube.CreateSizeAttr(1.0)
        xf = UsdGeom.Xformable(cube)
        xf.AddTranslateOp().Set(Gf.Vec3d(*map(float, c)))
        xf.AddRotateXYZOp().Set(Gf.Vec3f(*map(float, rot)))
        xf.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
        cube.CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdGeom.Imageable(cube).MakeInvisible()
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    stage.GetRootLayer().Save()


def write_clump(path: Path, clump, berry_files: list) -> None:
    """berry_files[spec_i] = 저해상도 딸기 USD 경로."""
    path = Path(path)
    stage = _new_stage(path)
    root = UsdGeom.Xform.Define(stage, "/Clump")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind(Kind.Tokens.component)
    for i, p in enumerate(clump.placed):
        x = UsdGeom.Xform.Define(stage, f"/Clump/Berry_{i:02d}")
        x.GetPrim().GetReferences().AddReference(_rel(berry_files[p.spec_i], path.parent))
        x.GetPrim().SetInstanceable(True)
        x.AddTransformOp().Set(_matrix(p.rot, p.origin))
    stage.GetRootLayer().Save()


def write_filled_box(path: Path, empty_path: Path, clump_paths: list, fill, coll: MeshData,
                     berry_files: list | None = None) -> None:
    """berry_files[spec_i] = 저해상도 딸기 USD (fill.berries 개별 딸기용)."""
    path = Path(path)
    stage = _new_stage(path)
    root = UsdGeom.Xform.Define(stage, "/HarvestBox")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind(Kind.Tokens.assembly)
    box = UsdGeom.Xform.Define(stage, "/HarvestBox/Box")
    box.GetPrim().GetReferences().AddReference(_rel(empty_path, path.parent))
    UsdGeom.Xform.Define(stage, "/HarvestBox/Fill")
    for k, (ci, x, y, z, yaw) in enumerate(fill.items):
        c = UsdGeom.Xform.Define(stage, f"/HarvestBox/Fill/Clump_{k:02d}")
        c.GetPrim().GetReferences().AddReference(_rel(clump_paths[ci], path.parent))
        c.GetPrim().SetInstanceable(True)
        c.AddTranslateOp().Set(Gf.Vec3d(float(x), float(y), float(z)))
        c.AddRotateZOp().Set(float(yaw))
    for k, p in enumerate(getattr(fill, "berries", [])):
        x = UsdGeom.Xform.Define(stage, f"/HarvestBox/Fill/Berry_{k:03d}")
        x.GetPrim().GetReferences().AddReference(_rel(berry_files[p.spec_i], path.parent))
        x.GetPrim().SetInstanceable(True)
        x.AddTransformOp().Set(_matrix(p.rot, p.origin))
    fc = _mesh(stage, "/HarvestBox/FillCollision", coll)
    fc.CreatePurposeAttr(UsdGeom.Tokens.guide)
    UsdGeom.Imageable(fc).MakeInvisible()
    UsdPhysics.CollisionAPI.Apply(fc.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(fc.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.none)
    stage.GetRootLayer().Save()
