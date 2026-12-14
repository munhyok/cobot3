"""MiR250 위에 올리는 덱 컨베이어 모듈 (적재 로봇 쪽 인계 장치).

    MiR250 차체 (0.80 × 0.58, 윗면 0.30 m)
      └ 모듈 프레임 (차체 윗면 ~ 벨트 프레임 아래)
          └ 덱 벨트 1개: 차체 길이 방향 0.80 m, 윗면 = 교환대 벨트 높이(lane_z), 폭 = 교환대 레인 폭
          └ 가이드 2줄 + 교환대 쪽 깔때기 + 스토퍼 (높이 = 상자 윗테두리까지)
          └ 잠금: 덱 벨트 ↔ 상자 FixedJoint (주행·적재 중 잠금, 교환 때 해제)

좌표는 교환대와 같다 (y_station_layout): 원점 = 도킹 지점, 로봇은 x < 0, +X = 교환대 안쪽.
상자는 덱 가운데(rest_x)에 세운다. 벨트·가이드·스토퍼 위치는 YStationLayout 이 갖고 있고, 여기서는
차체·프레임 치수와 USD 만들기만 한다. 치수 계산은 numpy 만 쓴다 (pxr 불필요).

⚠ 교환 장면에서는 로봇이 도킹한 채 서 있다. 덱 벨트·가이드는 도킹 자세에 고정된 키네마틱 강체이고
   MiR250 차체(URDF 로 만든 articulation)의 자식이 아니다. 주행 장면에 쓸 때는 base_link 아래로 옮겨야 한다.
"""

from __future__ import annotations

import os
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
# mir250_asset.py (팀 MiR250 URDF → USD). 이 폴더가 옮겨져도 상위에서 찾는다
_SIM_REL = Path("ws") / "src" / "djshs2017" / "strawberry_sim"
SIM_DIR = next((p / _SIM_REL for p in HERE.parents if (p / _SIM_REL).is_dir()), HERE.parent / "strawberry_sim")


@dataclass(frozen=True)
class DeckModuleSpec:
    """MiR250 치수는 strawberry_sim/mir250_asset.MiR250Spec 과 같다 (test 가 대조한다)."""

    body_len: float = 0.800
    body_wid: float = 0.580
    top_z: float = 0.300  # 차체 윗면 (모듈 장착면)
    body_center_x: float = -0.004485  # base_link 원점(구동 바퀴 축) → 차체 중심
    belt_frame_drop: float = 0.09  # 벨트 윗면 ~ 벨트 프레임 아래 (드럼 지름 + 옆 프레임)
    post: float = 0.04  # 모듈 기둥 굵기


@dataclass(frozen=True)
class Part:
    """모양 조각 (교환대 좌표, 바닥 기준 z). 충돌체가 아니다."""

    name: str
    center: tuple
    size: tuple


def module_height(layout, spec: DeckModuleSpec = DeckModuleSpec()) -> float:
    """모듈 높이 = 벨트 윗면 − 차체 윗면."""
    return layout.cfg.lane_z - spec.top_z


def check_fit(layout, spec: DeckModuleSpec = DeckModuleSpec()) -> dict:
    """모듈이 차체 위에 들어가는지 확인한다. 맞지 않으면 AssertionError.

    반환: 모듈 높이, 가이드 바깥 폭, 차체 폭 대비 한쪽 여유, 스토퍼 뒤 남는 길이, 상자 앞 남는 길이.
    """
    c = layout.cfg
    h = module_height(layout, spec)
    assert h >= spec.belt_frame_drop + 0.02, f"모듈 높이 {h:.3f} m 가 벨트 프레임({spec.belt_frame_drop} m)보다 낮다"
    assert abs(c.robot_len - spec.body_len) < 1e-9 and abs(c.robot_wid - spec.body_wid) < 1e-9, "로봇 치수가 MiR250 과 다르다"
    guide_outer = c.lane_width + 2 * c.wall_t + 2 * c.flare  # 깔때기 입구가 가장 넓다
    side = (spec.body_wid - guide_outer) / 2
    assert side >= 0.0, f"가이드(바깥 폭 {guide_outer:.3f} m)가 차체 폭 {spec.body_wid} m 를 넘는다"
    behind = layout.stopper_x - c.wall_t - (-spec.body_len)  # 스토퍼 뒤 ~ 차체 뒤 끝
    front = -c.dock_gap - (layout.rest_x + c.crate[0] / 2)  # 상자 앞 ~ 덱 앞 끝
    assert behind >= 0.0 and front >= 0.0, "상자·스토퍼가 덱 밖으로 나간다"
    return {"module_h": h, "guide_outer": guide_outer, "side_margin": side, "behind_stopper": behind, "front_of_crate": front}


def frame_parts(layout, spec: DeckModuleSpec = DeckModuleSpec()) -> list[Part]:
    """모듈 프레임 (모양만): 장착판 + 기둥 4 + 벨트 받침판."""
    c = layout.cfg
    xc = -spec.body_len / 2
    z_top = c.lane_z - spec.belt_frame_drop  # 벨트 프레임 아래
    plate = 0.012
    parts = [
        Part("MountPlate", (xc, 0.0, spec.top_z + plate / 2), (spec.body_len - 0.02, spec.body_wid - 0.02, plate)),
        Part("BeltBed", (xc, 0.0, z_top - plate / 2), (spec.body_len - 0.02, c.lane_width + 0.10, plate)),
    ]
    px, py = spec.body_len / 2 - 0.06, (c.lane_width + 0.10) / 2 - spec.post / 2
    post_h = z_top - spec.top_z - 2 * plate
    for i, (sx, sy) in enumerate((a, b) for a in (-1, 1) for b in (-1, 1)):
        parts.append(Part(f"Post_{i}", (xc + sx * px, sy * py, spec.top_z + plate + post_h / 2), (spec.post, spec.post, post_h)))
    return parts


def mir_base_xy(spec: DeckModuleSpec = DeckModuleSpec()) -> tuple[float, float]:
    """MiR250 base_link 원점의 위치 (교환대 좌표). 차체 중심이 덱 가운데에 오게 한다. 앞(+X)이 교환대를 본다."""
    return (-spec.body_len / 2 - spec.body_center_x, 0.0)


def ensure_mir_usd(out_dir: Path | str) -> Path | None:
    """팀 MiR250 USD (strawberry_sim/mir250_asset). 만들 수 없으면 None."""
    if str(SIM_DIR) not in sys.path:
        sys.path.insert(0, str(SIM_DIR))
    try:
        import mir250_asset
        return Path(mir250_asset.ensure_usd(Path(out_dir) / "mir250.usd"))
    except Exception as e:  # noqa: BLE001  (모듈 없음, URDF·메시 없음 등 → 상자로 대신)
        print(f"[mir_deck_conveyor] MiR250 USD 를 만들지 못했다 ({e!r}) → 상자로 대신한다")
        return None


def build_robot(stage, root: str, layout, dock_pos=(0, 0, 0), dock_yaw_deg=0.0, mats=None, mir: str = "auto",
                layer_dir: str | None = None, spec: DeckModuleSpec = DeckModuleSpec(), asset_dir: str | None = None) -> dict:
    """도킹한 적재 로봇: MiR250 차체 + 덱 컨베이어 모듈.

    mir = "urdf" (팀 MiR250 USD 참조) / "box" (차체 치수의 상자) / "auto" (USD 를 만들 수 있으면 urdf).
    prim: <root>/MiR250, Module/<조각>, Belts/deck, Visual/deck, Walls/<deck_guide_*, deck_flare_*, stopper>
    MiR250 USD 는 asset_dir (없으면 layer_dir) 에 만들고, layer_dir 기준 상대경로로 참조한다.
    """
    from pxr import Gf, UsdGeom

    import y_station_usd as yu  # 벨트·벽 만들기는 교환대와 같은 함수를 쓴다

    cfg = layout.cfg
    fit = check_fit(layout, spec)
    x = UsdGeom.Xform.Define(stage, root)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, dock_pos)))
    x.AddRotateZOp().Set(float(dock_yaw_deg))

    mir_usd = None
    if mir in ("auto", "urdf") and layer_dir is not None:
        mir_usd = ensure_mir_usd(Path(asset_dir or layer_dir))
    if mir == "urdf" and mir_usd is None:
        raise RuntimeError("--mir urdf: MiR250 USD 를 만들 수 없다")
    mir_path = f"{root}/MiR250"
    bx, by = mir_base_xy(spec)
    if mir_usd is not None:
        m = UsdGeom.Xform.Define(stage, mir_path)
        rel = os.path.relpath(str(mir_usd), layer_dir).replace(os.sep, "/")
        m.GetPrim().GetReferences().AddReference(rel if rel.startswith(".") else "./" + rel)
        m.ClearXformOpOrder()
        m.AddTranslateOp().Set(Gf.Vec3d(bx, by, 0.0))
    else:  # 차체 치수의 상자 (모양만)
        yu._box(stage, mir_path, (-spec.body_len / 2, 0.0, spec.top_z / 2), (spec.body_len, spec.body_wid, spec.top_z),
                "robot", collider=False)

    for p in frame_parts(layout, spec):
        yu._box(stage, f"{root}/Module/{p.name}", p.center, p.size, "alu", collider=False)
    deck = yu._add_straight_belt(stage, root, layout.belts["deck"], cfg, mats, legs=False)
    for w in layout.walls:
        if w["name"].startswith("deck_"):
            yu._wall(stage, f"{root}/Walls/{w['name']}", w["p0"], w["p1"], cfg.lane_z, cfg.wall_h, cfg.wall_t, "steel", mats["wall"])
    s = layout.stopper
    yu._wall(stage, f"{root}/Walls/stopper", s["p0"], s["p1"], cfg.lane_z, cfg.wall_h, cfg.wall_t, "stop", mats["wall"])
    return {"root": root, "deck": deck, "mir": "urdf" if mir_usd is not None else "box", "mir_prim": mir_path,
            "module": {k: float(v) for k, v in fit.items()}}


# 잠긴 상자 바닥이 벨트 윗면에서 뜨는 높이. 0.003 이면 잠글 때 상자가 2 ~ 3 mm 들리고 PhysX 가
# "disjointed body transforms" 경고를 낸다 (Isaac 5.1, 12-13 실측: 풀린 상자는 벨트 위 0 ~ 0.75 mm 에 앉는다).
# ⚠ 0.003 보다 낮게 쓰려면 잠금 관절의 충돌이 켜져 있어야 한다 (LOCK_COLLISION_ENABLED).
LOCK_Z_OFFSET = 0.001
# 잠금 관절(덱 벨트 ↔ 상자)에 묶인 두 강체 사이의 충돌을 켜 둔다. USD 기본값(False)이면 관절이 그 쌍의 충돌을 끄는데,
# 상자가 벨트에 1 ~ 2 mm 로 붙은 채 잠겨 있으면 관절을 꺼도 충돌이 되살아나지 않아 상자가 덱 벨트를 뚫고
# MiR 윗면까지 떨어진다 (12-13 실측, CONVEYOR_JAM @ OUT_TO_PIVOT).
LOCK_COLLISION_ENABLED = True


def lock_local_pos(layout, z_offset: float = LOCK_Z_OFFSET) -> np.ndarray:
    """잠금 관절의 덱 벨트 쪽 기준점 (덱 벨트 강체 로컬). 상자 원점(바닥 아랫면 중심)이 여기에 묶인다."""
    cx, cy = layout.belts["deck"].center
    return np.array([layout.rest_x - cx, 0.0 - cy, layout.cfg.lane_z + z_offset])
