"""팀 수확상자(world/box, 호태식 님 모델)를 교환대에서 움직이는 강체로 쓰기 위한 감싸기.

팀 상자 USD 는 모양 + 정적 충돌체뿐이다 (강체·질량 없음, 테두리·손잡이는 충돌 없음, 채운 상자의 딸기 윗면은
삼각형 메시 정적 충돌). 벨트 위에서 움직이려면 강체여야 하므로 여기서

    1. 팀 USD 는 **모양만** 참조하고 (원본은 고치지 않는다) 그 안의 충돌체는 끈다.
    2. 같은 치수로 단순 충돌체(상자 조각)를 다시 만든다: 바닥 + 기운 벽 4 + 테두리 4 + 손잡이 막대 2 + 경첩 클립 4.
       가이드는 클립(폭 330)과 테두리를, 스토퍼는 손잡이 막대 끝(길이 525)을 받는다.
    3. 강체와 질량을 준다. 찬 상자의 딸기는 모양뿐이다 (교환 중에는 상자 안에 닿는 것이 없다).

치수 계산은 numpy 만 쓴다 (pxr 불필요). USD 를 쓰는 add_crate 만 pxr 를 쓴다.
좌표: 상자 로컬, 원점 = 바닥 아랫면 중심, +X = 긴 변, +Z = 위 (팀 상자 USD 와 같다).
"""

from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
# cobot3/ : 이 폴더가 어디로 옮겨져도 world/box 가 있는 상위 폴더를 찾는다
REPO_ROOT = next((p for p in HERE.parents if (p / "world" / "box").is_dir()), HERE.parents[1])
DEFAULT_BOX_DIR = REPO_ROOT / "world" / "box"
EMPTY_USD = "harvest_box_empty.usd"
FULL_USD = "harvest_box_050_00.usd"  # 찬 상자 모양 (림 안으로 정리된 50 % 상자, 딸기 89개)
SLAB_T = 0.006  # 충돌 조각 두께 (팀 상자의 정적 충돌체와 같다)


@dataclass(frozen=True)
class CrateDims:
    """팀 상자 치수 [m]. 기본값 = ros_ws/src/Hoteasik/isaac/strawberry_asset/box_math.BoxDims (2026-12-12)."""

    length: float = 0.525  # 손잡이 막대 끝 ~ 끝
    width: float = 0.330  # 경첩 클립 끝 ~ 끝
    height: float = 0.080
    floor_x: float = 0.455
    floor_y: float = 0.280
    top_x: float = 0.492  # 벽 윗단 바깥
    top_y: float = 0.302
    wall_t: float = 0.0025
    floor_t: float = 0.003
    rim_w: float = 0.011
    rim_h: float = 0.008
    # 아래 셋은 box.json 에 없다. box_math.BoxDims / handle_mesh 의 값을 옮긴 것 ⚠ 모델이 바뀌면 같이 고친다
    handle_len: float = 0.24
    handle_w: float = 0.018
    handle_h: float = 0.013

    @property
    def wall_h(self) -> float:
        return self.height - self.rim_h

    @property
    def rim_outer(self) -> tuple[float, float]:
        """윗테두리 바깥 치수 (긴 변, 짧은 변) = 벽 윗단 + 테두리 폭 × 2."""
        return self.top_x + 2 * self.rim_w, self.top_y + 2 * self.rim_w

    def outer_halfsize(self, z: float) -> tuple[float, float]:
        """높이 z 에서 벽 바깥면까지의 반폭 (x, y)."""
        f = float(np.clip(z / self.wall_h, 0.0, 1.0))
        return self.floor_x / 2 + (self.top_x - self.floor_x) / 2 * f, self.floor_y / 2 + (self.top_y - self.floor_y) / 2 * f


def load_dims(box_dir: Path | str | None = None) -> CrateDims:
    """box.json 의 dims_mm 을 읽는다. 파일이 없으면 기본값."""
    path = Path(box_dir or DEFAULT_BOX_DIR) / "box.json"
    if not path.exists():
        return CrateDims()
    d = json.loads(path.read_text(encoding="utf-8"))["dims_mm"]
    mm = 0.001
    return CrateDims(
        length=d["length"] * mm, width=d["width"] * mm, height=d["height"] * mm,
        floor_x=d["floor"][0] * mm, floor_y=d["floor"][1] * mm, top_x=d["wall_top"][0] * mm, top_y=d["wall_top"][1] * mm,
        wall_t=d["wall_t"] * mm, floor_t=d["floor_t"] * mm, rim_w=d["rim"][0] * mm, rim_h=d["rim"][1] * mm)


def find_box_usd(full: bool, box_dir: Path | str | None = None) -> Path | None:
    """팀 상자 USD 경로. 없으면 None (호출 쪽이 단순 상자로 대신한다)."""
    p = Path(box_dir or DEFAULT_BOX_DIR) / (FULL_USD if full else EMPTY_USD)
    return p if p.exists() else None


@dataclass(frozen=True)
class Slab:
    """충돌 조각: 중심, 크기(로컬 x, y, z), 오일러 XYZ [deg]."""

    name: str
    center: tuple
    size: tuple
    rot_deg: tuple = (0.0, 0.0, 0.0)


def collision_slabs(d: CrateDims = CrateDims(), t: float = SLAB_T) -> list[Slab]:
    """상자 충돌 조각 15개. 바닥·벽은 팀 상자의 정적 충돌체(box_math.collision_slabs)와 같은 자리다."""
    out = [Slab("Floor", (0.0, 0.0, d.floor_t / 2), (d.floor_x, d.floor_y, d.floor_t))]
    zc = d.wall_h / 2
    hxm, hym = d.outer_halfsize(zc)
    run_y, run_x = (d.top_y - d.floor_y) / 2, (d.top_x - d.floor_x) / 2
    for sg in (1, -1):
        name = "Pos" if sg > 0 else "Neg"
        ang = float(np.degrees(np.arctan2(run_y, d.wall_h)))  # 위로 갈수록 바깥으로
        out.append(Slab(f"Wall_{name}Y", (0.0, sg * (hym - d.wall_t + t / 2), zc),
                        (2 * hxm, t, float(np.hypot(run_y, d.wall_h))), (-sg * ang, 0.0, 0.0)))
        ang = float(np.degrees(np.arctan2(run_x, d.wall_h)))
        out.append(Slab(f"Wall_{name}X", (sg * (hxm - d.wall_t + t / 2), 0.0, zc),
                        (t, 2 * hym, float(np.hypot(run_x, d.wall_h))), (0.0, sg * ang, 0.0)))
    # 윗테두리: 벽 윗단에서 바깥으로 rim_w, 높이 wall_h ~ height
    rx, ry = d.rim_outer
    zr = d.wall_h + d.rim_h / 2
    for sg in (1, -1):
        name = "Pos" if sg > 0 else "Neg"
        out.append(Slab(f"Rim_{name}Y", (0.0, sg * (ry / 2 - d.rim_w / 2), zr), (rx, d.rim_w, d.rim_h)))
        out.append(Slab(f"Rim_{name}X", (sg * (rx / 2 - d.rim_w / 2), 0.0, zr), (d.rim_w, d.top_y, d.rim_h)))
    # 손잡이 막대 (짧은 변 바깥, 전체 길이 525 의 끝) 와 경첩 클립 (긴 변 바깥으로 튀어나옴, 전체 폭 330 의 끝)
    x_out, x_in = d.length / 2, d.length / 2 - d.handle_w
    for sx in (1, -1):
        nx = "Pos" if sx > 0 else "Neg"
        out.append(Slab(f"Handle_{nx}X", (sx * (x_in + x_out) / 2, 0.0, d.height - d.handle_h / 2),
                        (d.handle_w, d.handle_len, d.handle_h)))
        for sy in (1, -1):
            ny = "Pos" if sy > 0 else "Neg"
            out.append(Slab(f"Clip_{nx}X_{ny}Y", (sx * x_in, sy * (d.width / 2 - 0.005), d.height - 0.008),
                            (0.016, 0.010, 0.012)))
    return out


def contact_extent(d: CrateDims = CrateDims(), z0: float = 0.0, z1: float | None = None, t: float = SLAB_T) -> tuple[float, float]:
    """높이 z0 ~ z1 (상자 바닥 기준) 의 수직 벽이 닿는 상자의 가장 바깥 치수 (긴 변, 짧은 변).

    가이드·스토퍼 높이를 정할 때 쓴다. 기운 벽은 그 높이까지의 가장 넓은 곳으로 본다.
    """
    z1 = d.height if z1 is None else z1
    x = y = 0.0
    for s in collision_slabs(d, t):
        if s.rot_deg != (0.0, 0.0, 0.0):  # 기운 벽: 가이드 윗끝 높이의 바깥면
            hx, hy = d.outer_halfsize(min(z1, d.wall_h))
            x, y = max(x, 2 * hx), max(y, 2 * hy)
            continue
        lo, hi = s.center[2] - s.size[2] / 2, s.center[2] + s.size[2] / 2
        if hi <= z0 or lo >= z1:
            continue
        x = max(x, 2 * (abs(s.center[0]) + s.size[0] / 2))
        y = max(y, 2 * (abs(s.center[1]) + s.size[1] / 2))
    return x, y


def add_crate(stage, path: str, pos_xyz, yaw_deg: float, mass: float, full: bool, layer_dir: str,
              box_dir: Path | str | None = None, phys=None, fallback_color=(0.5, 0.5, 0.5)) -> dict:
    """동적 강체 상자를 만든다. pos = 바닥 아랫면 중심 (월드), 긴 변 = 로컬 X.

    반환: {"path", "model": 참조한 팀 USD 의 상대경로 또는 None, "disabled": 끈 원본 충돌체 수}.
    팀 USD 가 없으면 충돌 조각을 보이게 해서 단순 상자로 대신한다.
    """
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade

    d = load_dims(box_dir)
    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos_xyz)))
    root.AddRotateZOp().Set(float(yaw_deg))
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim()).CreateKinematicEnabledAttr(False)
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(float(mass))

    usd = find_box_usd(full, box_dir)
    rel, disabled = None, 0
    if usd is not None:
        rel = os.path.relpath(str(usd), layer_dir).replace(os.sep, "/")
        if not rel.startswith("."):
            rel = "./" + rel
        model = UsdGeom.Xform.Define(stage, f"{path}/Model")
        model.GetPrim().GetReferences().AddReference(rel)
        for prim in Usd.PrimRange(model.GetPrim()):  # 원본의 정적 충돌체(벽·바닥·딸기 윗면)는 끈다
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
                if prim.IsA(UsdGeom.Mesh):  # 꺼 둔 삼각형 메시(찬 상자의 딸기 윗면)도 동적 강체 아래에서는 PhysX 가 오류를 낸다
                    UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
                disabled += 1

    UsdGeom.Scope.Define(stage, f"{path}/Collision")
    for s in collision_slabs(d):
        cube = UsdGeom.Cube.Define(stage, f"{path}/Collision/{s.name}")
        cube.CreateSizeAttr(1.0)
        cube.AddTranslateOp().Set(Gf.Vec3d(*map(float, s.center)))
        cube.AddRotateXYZOp().Set(Gf.Vec3f(*map(float, s.rot_deg)))
        cube.AddScaleOp().Set(Gf.Vec3f(*map(float, s.size)))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        if phys is not None:
            UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(phys, UsdShade.Tokens.weakerThanDescendants, "physics")
        if usd is not None:  # 모양은 팀 USD 가 보여 준다
            cube.CreatePurposeAttr(UsdGeom.Tokens.guide)
            UsdGeom.Imageable(cube).MakeInvisible()
        else:
            cube.CreateDisplayColorAttr([Gf.Vec3f(*fallback_color)])
    return {"path": path, "model": rel, "disabled": disabled}
