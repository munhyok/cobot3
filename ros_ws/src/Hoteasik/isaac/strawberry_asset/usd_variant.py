"""배치 계획(VariantPlan) → 모종 변형 USD 1개.

원본 모종은 참조(reference)만 하고 덮어쓰기(over)로 숨김만 바꾼다 — 원본 파일은 수정하지 않는다.
근거: Learn OpenUSD "References and Payloads" (비파괴 조합).
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

from pedicel import pedicel_mesh
from placement_math import VariantPlan
from plant_slots import BERRIES, _to_root, read_source_parts, stub_far_end

PLANT = "/Strawberry/Plant"
VARIANT = "/Strawberry/Plant/Variant"


def _gf(M: np.ndarray) -> Gf.Matrix4d:
    return Gf.Matrix4d(np.asarray(M, float).T.tolist())  # 열벡터 → USD 행벡터 규약


def _set_matrix(prim, M):
    xf = UsdGeom.Xformable(prim)
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(_gf(M))


def _hide(stage, path: str):
    UsdGeom.Imageable(stage.OverridePrim(path)).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)


def _bind(stage, prim, material_path: str):
    mat = UsdShade.Material(stage.GetPrimAtPath(material_path))
    if mat:
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(mat)


def _apply(M, pts):
    pts = np.asarray(pts, float).reshape(-1, 3)
    return pts @ M[:3, :3].T + M[:3, 3]


def write_variant_usd(plan: VariantPlan, stage_plant, slots_by_name: dict, plant_rel: str, berries_dir_rel: str,
                      out_path: Path) -> None:
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = stage.DefinePrim("/Strawberry", "Xform")
    root.GetReferences().AddReference(plant_rel)
    stage.SetDefaultPrim(root)

    for name in plan.hidden_slots:
        _hide(stage, f"{BERRIES}/{name}/Fruit")
    for name in plan.hidden_bodies:
        _hide(stage, f"{BERRIES}/{name}/Fruit/Body")

    inv_plant = np.linalg.inv(_to_root(stage_plant, stage_plant.GetPrimAtPath(PLANT)))
    UsdGeom.Scope.Define(stage, VARIANT)
    for p in plan.placed:
        xf = UsdGeom.Xform.Define(stage, f"{VARIANT}/{p.slot_name}")
        _set_matrix(xf.GetPrim(), inv_plant @ p.frame)
        berry = UsdGeom.Xform.Define(stage, f"{VARIANT}/{p.slot_name}/Berry")
        berry.GetPrim().GetReferences().AddReference(f"{berries_dir_rel}/{p.berry}")
        berry.AddScaleOp().Set(Gf.Vec3f(float(p.scale)))
        if not p.new_slot:
            continue

        src = slots_by_name[p.source_slot]
        parts = read_source_parts(stage_plant, src)
        calyx = UsdGeom.Mesh.Define(stage, f"{VARIANT}/{p.slot_name}/Calyx")
        calyx.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(parts["calyx_points"].astype(np.float32)))
        calyx.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(parts["calyx_counts"]))
        calyx.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(parts["calyx_indices"]))
        calyx.CreateSubdivisionSchemeAttr(parts["calyx_subdiv"])
        if parts["calyx_color"] is not None:
            calyx.CreateDisplayColorPrimvar(parts["calyx_color_interp"]).Set(
                Vt.Vec3fArray.FromNumpy(parts["calyx_color"].reshape(-1, 3)))
        _bind(stage, calyx.GetPrim(), parts["calyx_material"])

        stub = UsdGeom.Capsule.Define(stage, f"{VARIANT}/{p.slot_name}/Stub")
        stub.CreateRadiusAttr(parts["stub_radius"])
        stub.CreateHeightAttr(parts["stub_height"])
        stub.CreateAxisAttr(parts["stub_axis"])
        _set_matrix(stub.GetPrim(), parts["stub_matrix"])
        _bind(stage, stub.GetPrim(), parts["stub_material"])

        # 과경: 줄기 끝 → 새 꼭지의 먼 끝 (/Strawberry 좌표에서 계산 후 Plant 좌표로)
        end = _apply(p.frame @ np.linalg.inv(src.frame), stub_far_end(stage_plant, src))[0]
        pts, counts, idx, nrm = pedicel_mesh(p.pedicel_start, end, p.frame[:3, 2], radius=parts["stub_radius"])
        ped = UsdGeom.Mesh.Define(stage, f"{VARIANT}/{p.slot_name}_Pedicel")
        ped.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(_apply(inv_plant, pts).astype(np.float32)))
        ped.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(counts))
        ped.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(idx))
        ped.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy((np.asarray(nrm, float) @ inv_plant[:3, :3].T).astype(np.float32)))
        ped.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        ped.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        _bind(stage, ped.GetPrim(), parts["stub_material"])

    stage.GetRootLayer().Save()
