"""딸기 과육 1개를 USD 로 저장 (pxr 필요: ./isaac_py.sh 로 실행).

구조
    /Berry (Xform, defaultPrim, kind=component)
      Body (Mesh: points, normals, primvars:st)
      Looks/BerryMat (Material) / Shader (OmniPBR_ClearCoat.mdl)

재질 근거: NVIDIA OmniPBR 문서, ~/isaacsim/kit/mdl/core/Base/OmniPBR_ClearCoat.mdl 파라미터 이름.
MATERIAL_DEFAULTS 의 수치는 문헌 값이 없어 s1/s2 사진과 비교해 맞출 시각 보정 대상이다.
"""

from __future__ import annotations

import os
from pathlib import Path

from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdShade, Vt

MATERIAL_DEFAULTS = dict(
    reflection_roughness_texture_influence=1.0,
    enable_clearcoat=True,
    clearcoat_weight=0.5,
    clearcoat_reflection_roughness=0.08,
    clearcoat_flatten=0.0,
    bump_factor=1.0,
    clearcoat_bump_factor=1.0,
)

_TEX_INPUTS = {
    "albedo": [("diffuse_texture", "sRGB")],
    "normal": [("normalmap_texture", "raw"), ("clearcoat_normalmap_texture", "raw")],
    "rough": [("reflectionroughness_texture", "raw")],
}


def _rel(target: Path, base_dir: Path) -> str:
    r = os.path.relpath(Path(target).resolve(), Path(base_dir).resolve())
    return r if r.startswith("../") else "./" + r


def _value_type(v):
    if isinstance(v, bool):
        return Sdf.ValueTypeNames.Bool
    return Sdf.ValueTypeNames.Float


def write_berry_usd(path: Path, mesh, tex: dict, material: dict = MATERIAL_DEFAULTS) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(path)) if not path.exists() else Usd.Stage.Open(str(path))
    stage.GetRootLayer().Clear()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)

    root = UsdGeom.Xform.Define(stage, "/Berry")
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind(Kind.Tokens.component)

    body = UsdGeom.Mesh.Define(stage, "/Berry/Body")
    body.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(mesh.points))
    body.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(mesh.face_vertex_counts))
    body.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(mesh.face_vertex_indices))
    body.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(mesh.normals))
    body.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    body.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    lo, hi = mesh.points.min(axis=0), mesh.points.max(axis=0)
    body.CreateExtentAttr([Gf.Vec3f(*map(float, lo)), Gf.Vec3f(*map(float, hi))])
    st = UsdGeom.PrimvarsAPI(body).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set(Vt.Vec2fArray.FromNumpy(mesh.st))

    mat = UsdShade.Material.Define(stage, "/Berry/Looks/BerryMat")
    shader = UsdShade.Shader.Define(stage, "/Berry/Looks/BerryMat/Shader")
    shader.SetSourceAsset(Sdf.AssetPath("OmniPBR_ClearCoat.mdl"), "mdl")
    shader.SetSourceAssetSubIdentifier("OmniPBR_ClearCoat", "mdl")
    for key, inputs in _TEX_INPUTS.items():
        if key not in tex:  # 없으면 그 텍스처 입력을 두지 않는다 (예: 거칠기를 상수로)
            continue
        rel = _rel(tex[key], path.parent)
        for name, cs in inputs:
            inp = shader.CreateInput(name, Sdf.ValueTypeNames.Asset)
            inp.Set(Sdf.AssetPath(rel))
            inp.GetAttr().SetColorSpace(cs)
    for name, value in material.items():
        shader.CreateInput(name, _value_type(value)).Set(value)
    out = shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput("mdl").ConnectToSource(out)
    mat.CreateDisplacementOutput("mdl").ConnectToSource(out)
    mat.CreateVolumeOutput("mdl").ConnectToSource(out)
    UsdShade.MaterialBindingAPI.Apply(body.GetPrim()).Bind(mat)

    stage.GetRootLayer().Save()
