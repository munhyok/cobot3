"""멍 재질(world/materials/berry_damage.mdl) 만들기·바인딩, primvars:damage 쓰기 (pxr 필요, Isaac 안에서 사용).

spike_damage_mdl.py 와 damage_probe.py 가 같이 쓴다.
"""
from __future__ import annotations

from pathlib import Path
from typing import Optional

import numpy as np

REPO_DIR = Path(__file__).resolve().parents[4]
MDL_PATH = REPO_DIR / 'world' / 'materials' / 'berry_damage.mdl'
MDL_NAME = 'BerryDamage'
PRIMVAR = 'damage'

# 원래 열매 셰이더(OmniPBR_ClearCoat)에서 그대로 넘기는 입력 (berry_damage.mdl 매개변수와 같은 이름)
COPIED_INPUTS = (
    'diffuse_texture', 'reflectionroughness_texture', 'reflection_roughness_texture_influence',
    'normalmap_texture', 'bump_factor', 'enable_clearcoat', 'clearcoat_weight',
    'clearcoat_reflection_roughness', 'clearcoat_bump_factor', 'clearcoat_normalmap_texture', 'clearcoat_flatten',
)


def source_shader(mesh_prim):
    """메시에 바인딩된 재질의 MDL surface 셰이더. 없으면 None."""
    from pxr import UsdShade
    mat, _ = UsdShade.MaterialBindingAPI(mesh_prim).ComputeBoundMaterial()
    if not mat:
        return None
    src = mat.ComputeSurfaceSource('mdl')[0] or mat.ComputeSurfaceSource()[0]
    return src if src else None


def create_damage_material(stage, mat_path: str, src_shader, bruise_tint=None):
    """src_shader 의 입력을 복사한 BerryDamage 재질을 mat_path 에 만든다. 상대 텍스처 경로는 절대 경로로 바꾼다."""
    from pxr import Gf, Sdf, UsdShade
    mat = UsdShade.Material.Define(stage, mat_path)
    sh = UsdShade.Shader.Define(stage, f'{mat_path}/Shader')
    sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    sh.SetSourceAsset(Sdf.AssetPath(str(MDL_PATH)), 'mdl')
    sh.SetSourceAssetSubIdentifier(MDL_NAME, 'mdl')
    out = sh.CreateOutput('out', Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput('mdl').ConnectToSource(out)
    if src_shader is not None:
        for name in COPIED_INPUTS:
            inp = src_shader.GetInput(name)
            if not inp:
                continue
            val = inp.Get()
            if val is None:
                continue
            if isinstance(val, Sdf.AssetPath):
                val = Sdf.AssetPath(val.resolvedPath or val.path)
            sh.CreateInput(name, inp.GetTypeName()).Set(val)
    if bruise_tint is not None:
        sh.CreateInput('bruise_tint', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*bruise_tint))
    return mat


def bind(mesh_prim, material) -> None:
    from pxr import UsdShade
    UsdShade.MaterialBindingAPI.Apply(mesh_prim).Bind(material, UsdShade.Tokens.strongerThanDescendants)


def set_override(material, d: float) -> None:
    """열매 전체 표시(대체안): d >= 0 이면 primvar 대신 d. -1 이면 primvar 사용."""
    from pxr import Sdf, UsdShade
    sh = UsdShade.Shader(material.GetPrim().GetChild('Shader'))
    sh.CreateInput('damage_override', Sdf.ValueTypeNames.Float).Set(float(d))


def write_vertex_damage(mesh_prim, values: np.ndarray) -> None:
    """primvars:damage (float[], vertex, timeSamples 없이 default 값)."""
    from pxr import Sdf, UsdGeom, Vt
    pv = UsdGeom.PrimvarsAPI(mesh_prim).CreatePrimvar(PRIMVAR, Sdf.ValueTypeNames.FloatArray, UsdGeom.Tokens.vertex)
    pv.Set(Vt.FloatArray.FromNumpy(np.ascontiguousarray(values, dtype=np.float32)))


def write_constant_damage(mesh_prim, d: float) -> None:
    from pxr import Sdf, UsdGeom, Vt
    pv = UsdGeom.PrimvarsAPI(mesh_prim).CreatePrimvar(PRIMVAR, Sdf.ValueTypeNames.FloatArray, UsdGeom.Tokens.constant)
    pv.Set(Vt.FloatArray([float(d)]))


def mesh_points(mesh_prim) -> Optional[np.ndarray]:
    from pxr import UsdGeom
    pts = UsdGeom.Mesh(mesh_prim).GetPointsAttr().Get()
    return None if pts is None else np.array(pts, dtype=float)
