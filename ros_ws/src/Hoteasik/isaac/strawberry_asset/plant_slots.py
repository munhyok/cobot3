"""원본 모종 strawberry_plant.usd 에서 딸기 자리(Slot)를 읽는다 (읽기만, 수정 안 함).

좌표는 /Strawberry 기준 (m, Z 위; 이 파일의 메타데이터 Y-up·cm 는 월드에서 참조될 때 무시되므로 값 그대로 m 로 쓴다).
USD 행렬은 행벡터 규약이라 여기서는 전치해 열벡터 4×4 로 다룬다.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
from pxr import Usd, UsdGeom, UsdShade

from placement_math import Slot, slot_frame

PLANT_DEFAULT = Path(__file__).resolve().parents[1] / "world" / "strawberry_plant.usd"
ROOT = "/Strawberry"
BERRIES = "/Strawberry/Plant/Berries"
STEMS = "/Strawberry/Plant/Stems"


def _to_root(stage, prim) -> np.ndarray:
    """prim 로컬 → /Strawberry 좌표 (열벡터 4×4)."""
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    m = np.array(cache.GetLocalToWorldTransform(prim)).T
    r = np.array(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(ROOT))).T
    return np.linalg.inv(r) @ m


def _apply(M: np.ndarray, pts) -> np.ndarray:
    pts = np.asarray(pts, float).reshape(-1, 3)
    return pts @ M[:3, :3].T + M[:3, 3]


def _mesh_points(stage, path: str) -> np.ndarray:
    prim = stage.GetPrimAtPath(path)
    return _apply(_to_root(stage, prim), UsdGeom.Mesh(prim).GetPointsAttr().Get())


def body_points(stage, slot_name: str) -> np.ndarray:
    return _mesh_points(stage, f"{BERRIES}/{slot_name}/Fruit/Body")


def stems_points(stage) -> np.ndarray:
    return _mesh_points(stage, STEMS)


def read_slots(stage) -> list[Slot]:
    stems = stems_points(stage)
    slots = []
    for berry in sorted(stage.GetPrimAtPath(BERRIES).GetChildren(), key=lambda p: p.GetName()):
        name = berry.GetName()
        if not stage.GetPrimAtPath(f"{BERRIES}/{name}/Fruit/Body"):
            continue
        body = body_points(stage, name)
        calyx_c = _mesh_points(stage, f"{BERRIES}/{name}/Fruit/Calyx").mean(0)
        c = body.mean(0)
        # 축 = 꼭지(Stub 캡슐) 축. Body PCA 는 납작한 딸기에서 폭 방향을 잡아 쓰지 않는다.
        sprim = stage.GetPrimAtPath(f"{BERRIES}/{name}/Fruit/Stub")
        k = "XYZ".index(str(UsdGeom.Capsule(sprim).GetAxisAttr().Get()))
        sM = _to_root(stage, sprim)
        axis = sM[:3, k] / np.linalg.norm(sM[:3, k])
        if (c - sM[:3, 3]) @ axis < 0:  # 꼭지 → 과육(끝) 방향
            axis = -axis
        proj = (body - c) @ axis
        top = c + axis * proj.min()
        truss = stems[np.argmin(np.linalg.norm(stems - calyx_c, axis=1))]
        slots.append(Slot(name=name, top=top, axis=axis, length=float(np.ptp(proj)), calyx_center=calyx_c,
                          truss_end=truss.copy(), frame=slot_frame(top, axis, 0.0)))
    return slots


def measure_calyx_to_top(slots: list[Slot]) -> float:
    return float(np.mean([np.linalg.norm(s.calyx_center - s.top) for s in slots]))


def _stub(stage, slot: Slot):
    prim = stage.GetPrimAtPath(f"{BERRIES}/{slot.name}/Fruit/Stub")
    cap = UsdGeom.Capsule(prim)
    return prim, cap, _to_root(stage, prim)


def read_source_parts(stage, slot: Slot) -> dict:
    """자리의 꽃받침(Mesh)·꼭지(Capsule)를 **그 자리 frame 기준**으로. 새 자리에선 새 frame 만 곱하면 된다."""
    inv = np.linalg.inv(slot.frame)
    cprim = stage.GetPrimAtPath(f"{BERRIES}/{slot.name}/Fruit/Calyx")
    mesh = UsdGeom.Mesh(cprim)
    pv = UsdGeom.PrimvarsAPI(cprim).GetPrimvar("displayColor")
    sprim, cap, sM = _stub(stage, slot)

    def bind(prim):
        return str(UsdShade.MaterialBindingAPI(prim).GetDirectBinding().GetMaterialPath())

    return dict(
        calyx_points=_apply(inv @ _to_root(stage, cprim), mesh.GetPointsAttr().Get()),
        calyx_counts=np.asarray(mesh.GetFaceVertexCountsAttr().Get(), np.int32),
        calyx_indices=np.asarray(mesh.GetFaceVertexIndicesAttr().Get(), np.int32),
        calyx_color=np.asarray(pv.Get(), np.float32) if pv and pv.Get() is not None else None,
        calyx_color_interp=pv.GetInterpolation() if pv else None,
        calyx_material=bind(cprim),
        calyx_subdiv=str(mesh.GetSubdivisionSchemeAttr().Get()),
        stub_matrix=inv @ sM,
        stub_radius=float(cap.GetRadiusAttr().Get()),
        stub_height=float(cap.GetHeightAttr().Get()),
        stub_axis=str(cap.GetAxisAttr().Get()),
        stub_material=bind(sprim),
    )


def stub_far_end(stage, slot: Slot) -> np.ndarray:
    """꼭지 캡슐의 과육 반대쪽 끝 (/Strawberry 좌표) — 새 과경이 닿는 점."""
    _, cap, M = _stub(stage, slot)
    k = "XYZ".index(str(cap.GetAxisAttr().Get()))
    half = float(cap.GetHeightAttr().Get()) / 2 + float(cap.GetRadiusAttr().Get())
    e = np.zeros(3)
    e[k] = half
    ends = _apply(M, np.stack([e, -e]))
    return ends[np.argmin((ends - slot.calyx_center) @ slot.axis)]
