"""화방 계획(TrussPlan) → 모종 변형 USD 1개.

원본 모종은 참조만 하고, 원본 줄기(Stems)와 원래 딸기 자리(Berries/*/Fruit)는 모두 숨긴다 (잎만 남김).
화방마다 /Strawberry/Plant/Variant/Truss_{t}/Stalk (화방대·분지·과경 관 메시 1개) 와
/Strawberry/Plant/Variant/Truss_{t}/Fruit_{j}/{Berry, Calyx, Stub} 를 쓴다. 원본 파일은 수정하지 않는다.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from pxr import Gf, Usd, UsdGeom, Vt

from pedicel import tube_mesh
from plant_slots import BERRIES, STEMS, _to_root, read_source_parts
from truss_math import TrussPlan
from usd_variant import PLANT, VARIANT, _apply, _bind, _hide, _set_matrix

STEM_MATERIAL = "/Strawberry/Looks/Stem"


def _stalk_mesh(segments, inv_plant):
    """세그먼트별 관을 이어 붙인 메시 (Plant 좌표). 분지·과경은 시작을 부모 반지름만큼 부모 안쪽으로 늘려 틈을 가린다."""
    P, C, I, N = [], [], [], []
    base = 0
    for s in segments:
        pts = np.asarray(s.points, float)
        if s.order > 0:
            d = pts[1] - pts[0]
            pts = np.vstack([pts[0] - d / np.linalg.norm(d) * 0.002, pts])
        p, c, i, n = tube_mesh(pts, s.radius)
        P.append(p)
        C.append(c)
        I.append(i + base)
        N.append(n)
        base += len(p)
    P, N = np.vstack(P).astype(float), np.vstack(N).astype(float)
    return (_apply(inv_plant, P).astype(np.float32), np.concatenate(C), np.concatenate(I).astype(np.int32),
            (N @ inv_plant[:3, :3].T).astype(np.float32))


def write_truss_usd(plan: TrussPlan, stage_plant, slots_by_name: dict, plant_rel: str, berries_rel: str,
                    out_path: Path) -> None:
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(out_path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = stage.DefinePrim("/Strawberry", "Xform")
    root.GetReferences().AddReference(plant_rel)
    stage.SetDefaultPrim(root)

    _hide(stage, STEMS)
    for name in slots_by_name:
        _hide(stage, f"{BERRIES}/{name}/Fruit")

    inv_plant = np.linalg.inv(_to_root(stage_plant, stage_plant.GetPrimAtPath(PLANT)))
    UsdGeom.Scope.Define(stage, VARIANT)
    parts_cache = {}
    for t in plan.trusses:
        tpath = f"{VARIANT}/Truss_{t.index}"
        UsdGeom.Scope.Define(stage, tpath)
        pts, counts, idx, nrm = _stalk_mesh(t.segments, inv_plant)
        stalk = UsdGeom.Mesh.Define(stage, f"{tpath}/Stalk")
        stalk.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts))
        stalk.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(counts))
        stalk.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(idx))
        stalk.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(nrm))
        stalk.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        stalk.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        _bind(stage, stalk.GetPrim(), STEM_MATERIAL)

        for j, f in enumerate(t.fruits):
            fpath = f"{tpath}/Fruit_{j}"
            xf = UsdGeom.Xform.Define(stage, fpath)
            _set_matrix(xf.GetPrim(), inv_plant @ f.frame)
            berry = UsdGeom.Xform.Define(stage, f"{fpath}/Berry")
            berry.GetPrim().GetReferences().AddReference(f"{berries_rel}/{f.berry}")
            berry.AddScaleOp().Set(Gf.Vec3f(1.0))

            if f.source_slot not in parts_cache:
                parts_cache[f.source_slot] = read_source_parts(stage_plant, slots_by_name[f.source_slot])
            parts = parts_cache[f.source_slot]
            calyx = UsdGeom.Mesh.Define(stage, f"{fpath}/Calyx")
            calyx.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(parts["calyx_points"].astype(np.float32)))
            calyx.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(parts["calyx_counts"]))
            calyx.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(parts["calyx_indices"]))
            calyx.CreateSubdivisionSchemeAttr(parts["calyx_subdiv"])
            if parts["calyx_color"] is not None:
                calyx.CreateDisplayColorPrimvar(parts["calyx_color_interp"]).Set(
                    Vt.Vec3fArray.FromNumpy(parts["calyx_color"].reshape(-1, 3)))
            _bind(stage, calyx.GetPrim(), parts["calyx_material"])

            stub = UsdGeom.Capsule.Define(stage, f"{fpath}/Stub")
            stub.CreateRadiusAttr(parts["stub_radius"])
            stub.CreateHeightAttr(parts["stub_height"])
            stub.CreateAxisAttr(parts["stub_axis"])
            _set_matrix(stub.GetPrim(), parts["stub_matrix"])
            _bind(stage, stub.GetPrim(), parts["stub_material"])

    stage.GetRootLayer().Save()


def stub_offsets(stage_plant, slots) -> dict:
    """자리별 꼭지 먼 끝을 그 자리 frame 기준 좌표로 (truss_math.plan_trusses 의 stub_offset)."""
    from plant_slots import stub_far_end

    out = {}
    for s in slots:
        fe = stub_far_end(stage_plant, s)
        out[s.name] = (np.linalg.inv(s.frame) @ np.append(fe, 1.0))[:3]
    return out
