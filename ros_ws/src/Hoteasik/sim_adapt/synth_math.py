"""합성 데이터용 순수 함수 (numpy 만, Isaac Python 3.11 / ml .venv 양쪽).

- 카메라: USD 카메라 축 (−Z 전방, +Y 위, +X 오른쪽), 정사각 픽셀, 주점 = 화면 중앙.
- 키포인트 순서 [줄기 점, 꼭지, 끝점], 보임 플래그 0 없음(화면 밖·카메라 뒤) / 1 가려짐 / 2 보임 (imanlab 규칙).
- 딸기 prim 좌표: 윗면(꼭지 쪽) z = 0, 축 +z = 아래쪽(끝점), 꼭지 = 윗면 − calyx_to_top (placement_math.slot_frame).
- Randomizer: 무작위 범위. 숫자는 실사 통계(real_stats.json)를 덮도록 정한 값 — 바꾸면 stats_compare 로 다시 확인.
"""
from __future__ import annotations

import numpy as np

STEM_OFFSET_M = 0.01           # 줄기 점 = 꼭지에서 축 반대로 1 cm (imanlab "꼭지 위 줄기 점" 근사)
DEPTH_TOL_M = 0.01             # 키포인트 깊이와 깊이 영상 차이가 이 안이면 보임
POS_JITTER_M = 0.05
ANG_JITTER_DEG = 10.0
# 다가가 찍기: 딸기까지 거리. 실사 box_side640 p5 17 · p50 79 · p95 152 px (real_stats.json) 를 덮도록
# (3.5 cm 딸기, fx 317 px 기준 0.65 · 0.14 · 0.073 m). 운용 시점만으로는 20~30 px 에 몰린다.
APPROACH_RANGE_M = (0.07, 0.60)
APPROACH_PROB = 0.7            # 1차 점검: 0.5 로는 박스 중앙값 21 px (실사 79 px)
APPROACH_AIM_JITTER_M = 0.03   # 바라보는 점을 딸기에서 이만큼 흔들어 딸기가 늘 화면 정중앙에 있지 않게
# 딸기 틴트 (텍스처에 곱함). 2026-12-14 실측 분포 딸기(isaac/strawberry_asset --real-dist)는 색이 이미 imanlab 에 맞춰져 있어
# 예전처럼 색을 옮기지 않고 1 을 중심으로 채널별 ±TINT_SPREAD 만 흔든다 (도메인 무작위화).
# TINT_SPREAD·CLEARCOAT_MAX 는 초기값: 최종 딸기 렌더의 클래스별 색 IQR 이 실측 IQR 을 넘지 않는 가장 큰 값으로 다시 정한다 (README 2단계).
TINT_SPREAD = 0.10
CLEARCOAT_MAX = 0.3


def intrinsics(focal: float, h_aperture: float, W: int, H: int) -> tuple[float, float, float, float]:
    """USD 카메라 (focalLength, horizontalAperture 같은 단위) → (fx, fy, cx, cy) px. 정사각 픽셀."""
    fx = focal / h_aperture * W
    return fx, fx, W / 2.0, H / 2.0


def project(T_world_cam: np.ndarray, K, pts_world: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """월드 점 (N,3) → (픽셀 uv (N,2), 깊이 (N,) = 카메라 앞 거리, 뒤면 음수)."""
    fx, fy, cx, cy = K
    P = np.c_[np.asarray(pts_world, float), np.ones(len(pts_world))] @ np.linalg.inv(T_world_cam).T
    depth = -P[:, 2]
    safe = np.where(np.abs(depth) < 1e-9, 1e-9, depth)
    uv = np.c_[cx + fx * P[:, 0] / safe, cy - fy * P[:, 1] / safe]
    return uv, depth


def kpt_flags(uv: np.ndarray, depth: np.ndarray, depth_img: np.ndarray, W: int, H: int,
              tol: float = DEPTH_TOL_M) -> list[int]:
    """화면 밖·카메라 뒤 0, 깊이 영상보다 tol 넘게 뒤 1 (가려짐), 아니면 2."""
    out = []
    for (u, v), d in zip(uv, depth):
        if d <= 0 or not (0 <= u < W and 0 <= v < H):
            out.append(0)
            continue
        seen = float(depth_img[int(v), int(u)])
        out.append(1 if np.isfinite(seen) and seen < d - tol else 2)
    return out


def pose_row(box_row, kpts_uv: np.ndarray, flags: list[int], W: int, H: int) -> tuple:
    """(cls, cx, cy, w, h) + 키포인트 → YOLO pose 행. 보임 0 인 점은 좌표 0."""
    out = list(box_row)
    for (u, v), f in zip(kpts_uv, flags):
        out += [0.0, 0.0, 0] if f == 0 else [float(u) / W, float(v) / H, int(f)]
    return tuple(out)


def berry_keypoints_local(calyx_to_top: float, tip_z: float, stem_offset: float = STEM_OFFSET_M) -> np.ndarray:
    """딸기 prim 좌표의 [줄기 점, 꼭지, 끝점] (3,3)."""
    calyx = -calyx_to_top
    return np.array([[0, 0, calyx - stem_offset], [0, 0, calyx], [0, 0, tip_z]], float)


DARK_LEVEL = 15                # 회색조 이 값 미만이면 "검정"
MAX_DARK_FRACTION = 0.3        # 다가간 시점에서 화면이 이만큼 넘게 검으면 버린다 (카메라가 거터 등 구조물 안쪽에 들어감)


def dark_fraction(bgr: np.ndarray, level: int = DARK_LEVEL) -> float:
    """BGR 영상에서 거의 검은 화소 비율 (채널 최댓값 < level)."""
    return float((np.asarray(bgr).max(axis=2) < level).mean())


def look_at(eye: np.ndarray, target: np.ndarray, world_up=(0.0, 0.0, 1.0)) -> np.ndarray:
    """eye 에서 target 을 보는 USD 카메라 자세 (4×4, −Z 전방, +Y 는 월드 위쪽에 가깝게). 수직으로 보면 +X 를 위로 쓴다."""
    eye, target = np.asarray(eye, float), np.asarray(target, float)
    fwd = target - eye
    fwd /= np.linalg.norm(fwd)
    up = np.asarray(world_up, float)
    if abs(fwd @ up) > 0.999:
        up = np.array([1.0, 0.0, 0.0])
    x = np.cross(fwd, up)
    x /= np.linalg.norm(x)
    y = np.cross(x, fwd)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, -fwd, eye
    return T


def _axis_angle(axis: np.ndarray, ang: float) -> np.ndarray:
    k = axis / np.linalg.norm(axis)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K


class Randomizer:
    """장면·시점 무작위 파라미터 (seed 고정)."""

    def __init__(self, seed: int):
        self.rng = np.random.default_rng(seed)

    def light(self) -> dict:
        r = self.rng
        # 1차 점검에서 합성 딸기 명도(207)가 실사(152)보다 높았다 → 어두운 쪽으로 넓힘
        return {"sun_scale": float(r.uniform(0.3, 1.3)), "sky_scale": float(r.uniform(0.35, 1.2)),
                "led_scale": float(r.uniform(0.35, 1.2)), "sun_yaw_deg": float(r.uniform(0, 360)),
                "sun_elev_deg": float(r.uniform(25, 75)), "color_temp": float(r.uniform(4000, 7000))}

    def berry_tint(self, ripe: bool) -> dict:
        """딸기 재질: diffuse 틴트 (텍스처에 곱함), 클리어코트 세기."""
        r = self.rng
        tint = r.uniform(1.0 - TINT_SPREAD, 1.0 + TINT_SPREAD, 3)  # ripe·unripe 같은 규칙 (색은 딸기 텍스처가 맡음)
        return {"tint": tuple(float(v) for v in tint), "clearcoat": float(r.uniform(0.0, CLEARCOAT_MAX))}

    def leaf_tint(self) -> tuple[float, float, float]:
        s = self.rng.uniform(0.7, 1.2)
        return (float(s * self.rng.uniform(0.85, 1.1)), float(s), float(s * self.rng.uniform(0.8, 1.1)))

    def camera_jitter(self, T: np.ndarray) -> np.ndarray:
        """위치 각 축 ±5 cm, 카메라 자기 좌표계에서 임의 축 0~10° 회전."""
        r = self.rng
        P = np.asarray(T, float).copy()
        P[:3, 3] += r.uniform(-POS_JITTER_M, POS_JITTER_M, 3)
        P[:3, :3] = P[:3, :3] @ _axis_angle(r.normal(size=3), np.radians(r.uniform(0, ANG_JITTER_DEG)))
        return P

    def approach_distance(self) -> float:
        lo, hi = APPROACH_RANGE_M
        return float(np.exp(self.rng.uniform(np.log(lo), np.log(hi))))  # 로그 균등: 가까운 쪽(큰 박스)도 충분히

    def plant_assignment(self, n_slots: int, variants: list) -> list:
        return [variants[i] for i in self.rng.integers(0, len(variants), n_slots)]

    def uniform(self, lo: float, hi: float) -> float:
        return float(self.rng.uniform(lo, hi))

    def choice(self, items: list):
        return items[int(self.rng.integers(len(items)))]


def class_names_by_file(berries: list[dict], bounds: dict | None) -> dict[str, str]:
    """berries.json 의 berries → {파일: 클래스 이름}. bounds None = 학습 v1 (ripe/unripe),
    아니면 학습 v2 착색 7단계 (ripeness_v2/stages.py: c90 · c80 · … · c40 · u40, bounds = {r40 … r90})."""
    if bounds is None:
        return {b["file"]: "ripe" if b["ripe"] else "unripe" for b in berries}
    import sys
    from pathlib import Path
    v2 = Path(__file__).resolve().parents[1] / "ripeness_v2"
    if str(v2) not in sys.path:
        sys.path.insert(0, str(v2))
    from stages import CLASS_NAMES, stage_of_ripeness
    return {b["file"]: CLASS_NAMES[stage_of_ripeness(b["ripeness"], bounds)] for b in berries}


def fixed_variant_files(slot_refs: list[list[str]], variants_dir) -> list:
    """test 모드: 모종 자리마다 원래 참조한 변형 파일 이름을 그대로 variants_dir 에서 고른다 (월드 배치 유지).
    slot_refs = 자리별 참조 assetPath 목록. 자리에 strawberry_plant_*.usd 참조가 없으면 ValueError."""
    from pathlib import Path
    out = []
    for i, refs in enumerate(slot_refs):
        names = [Path(r).name for r in refs if Path(r).name.startswith("strawberry_plant_")]
        if not names:
            raise ValueError(f"모종 자리 {i} 에 변형 참조가 없다: {refs}")
        out.append(Path(variants_dir) / names[0])
    return out
