"""딸기 색 보정 계산 (numpy 만).

색 특징은 ml/data/stats.color_feats 와 같은 정의: 붉은 비율, 색상 원형 평균(°), 채도·명도 중앙값 (OpenCV 0~255).
색상은 빨강이 0/360 경계에 걸리므로 비교 전에 signed_hue 로 (−180, 180] 로 바꾼다.
"""
from __future__ import annotations

import colorsys

import numpy as np

N_SAMPLES = 1000  # fit_mixture 가 설정마다 뽑는 표본 수
# W/IQR 의 분모 하한 (측정 잡음 수준). 실사 ripe 붉은 비율처럼 거의 한 값이면 IQR 이 0 이라 작은 차이도 크게 부풀기 때문.
MIN_SCALE = {"red": 0.1, "hue": 5.0, "sat": 10.0, "val": 10.0}


def signed_hue(h_deg) -> np.ndarray:
    h = np.mod(np.asarray(h_deg, float), 360.0)
    return np.where(h > 180.0, h - 360.0, h)


def srgb_to_linear(x):
    x = np.asarray(x, float)
    return np.where(x <= 0.04045, x / 12.92, ((x + 0.055) / 1.055) ** 2.4)


def linear_to_srgb(x):
    x = np.clip(np.asarray(x, float), 0, 1)
    return np.where(x <= 0.0031308, x * 12.92, 1.055 * x ** (1 / 2.4) - 0.055)


def w_over_iqr(real, synth, min_scale: float = 0.0) -> float:
    """Wasserstein-1 / max(실사 IQR, min_scale) (IQR 0 이면 표준편차, 그것도 0 이면 1). 0.25 미만이면 '가깝다'."""
    r = np.sort(np.asarray(real, float))
    s = np.sort(np.asarray(synth, float))
    if len(r) == 0 or len(s) == 0:
        return float("nan")
    q = (np.arange(2000) + 0.5) / 2000  # 분위 함수 차이의 적분 = 1차원 Wasserstein
    w = float(np.mean(np.abs(np.quantile(r, q) - np.quantile(s, q))))
    scale = float(np.subtract(*np.percentile(r, [75, 25]))) or float(np.std(r)) or 1.0
    return w / max(scale, min_scale)


def fit_gain(rendered_lin, albedo_lin) -> np.ndarray:
    """채널별 렌더 이득 = 중앙값(렌더 linear / 텍스처 linear)."""
    r = np.asarray(rendered_lin, float)
    a = np.maximum(np.asarray(albedo_lin, float), 1e-6)
    return np.median(r / a, axis=0)


def solve_albedo(target_lin, gain) -> tuple[np.ndarray, bool]:
    """렌더가 target 이 되게 하는 텍스처 색 = target / gain, [0, 1] 로 자른다 (잘렸으면 True)."""
    a = np.asarray(target_lin, float) / np.maximum(np.asarray(gain, float), 1e-6)
    clipped = bool(np.any(a > 1.0) or np.any(a < 0.0))
    return np.clip(a, 0.0, 1.0), clipped


def hsv_median_to_linear(h_deg: float, s: float, v: float) -> np.ndarray:
    """색상(°, signed 가능)·채도·명도(0~255) → linear RGB."""
    rgb = colorsys.hsv_to_rgb((float(h_deg) % 360.0) / 360.0, s / 255.0, v / 255.0)
    return srgb_to_linear(np.array(rgb))


def _interp_feats(cand_r, cand_feats: dict, r: np.ndarray) -> dict:
    order = np.argsort(cand_r)
    cr = np.asarray(cand_r, float)[order]
    return {k: np.interp(r, cr, np.asarray(v, float)[order]) for k, v in cand_feats.items()}


def _score(cand_r, cand_feats, target, r) -> tuple[float, dict]:
    f = _interp_feats(cand_r, cand_feats, r)
    per = {k: w_over_iqr(target[k], f[k], MIN_SCALE.get(k, 0.0)) for k in cand_feats if k in target}
    return float(np.nansum(list(per.values()))), per


def fit_range(cand_r, cand_feats: dict, target: dict, ranges: list) -> dict:
    """한 구간 균등 분포 중 목표에 가장 가까운 것 (ripe 용)."""
    rng = np.random.default_rng(0)
    best = None
    for lo, hi in ranges:
        sc, per = _score(cand_r, cand_feats, target, rng.uniform(lo, hi, N_SAMPLES))
        if best is None or sc < best["score"]:
            best = {"range": [lo, hi], "score": sc, "w_over_iqr": per}
    return best


def wilson_ci(k: int, n: int, z: float = 1.96) -> tuple[float, float]:
    """이항 비율 k/n 의 Wilson 95 % 신뢰구간."""
    p = k / n
    c = (p + z * z / (2 * n)) / (1 + z * z / n)
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return float(c - h), float(c + h)


def fit_mixture(cand_r, cand_feats: dict, target: dict, grid: dict) -> dict:
    """unripe = 노랑(pale) 구간과 착색(turning) 구간의 혼합. 격자마다 N_SAMPLES 개를 뽑아 특징별 W/IQR 합이 최소인 설정.

    cand_r: 후보 숙도, cand_feats: {특징: 후보별 렌더 측정값(중앙값)} — 숙도로 선형 보간한다.
    grid: {"pale": [[lo, hi], …], "turning": [[lo, hi], …], "fraction": [f, …]}
    착색 비율 (붉은 비율 > 0.5 인 unripe 비율): 목표에 red 가 있으면, 예측 비율이 실측 비율의 Wilson 95 % 구간 안인 설정을
    먼저 고르고 (없으면 실측 비율에 가장 가까운 것) 그 안에서 W/IQR 합 최소. 중앙값만 맞추면 비율이 어긋난다 (실측 0.41 · 렌더 0.24).
    """
    use_frac = "red" in target and "red" in cand_feats
    if use_frac:
        tr = np.asarray(target["red"], float)
        real_frac = float((tr > 0.5).mean())
        lo, hi = wilson_ci(int((tr > 0.5).sum()), len(tr))
        sim = 1.96 * np.sqrt(real_frac * (1 - real_frac) / N_SAMPLES)  # 예측 비율도 N_SAMPLES 표본이라 흔들린다
        lo, hi = lo - sim, hi + sim
    best, best_key = None, None
    for pale in grid["pale"]:
        for turn in grid["turning"]:
            for frac in grid["fraction"]:
                rng = np.random.default_rng(0)
                is_turn = rng.uniform(size=N_SAMPLES) < frac
                r = np.where(is_turn, rng.uniform(*turn, N_SAMPLES), rng.uniform(*pale, N_SAMPLES))
                sc, per = _score(cand_r, cand_feats, target, r)
                pred = float((_interp_feats(cand_r, {"red": cand_feats["red"]}, r)["red"] > 0.5).mean()) if use_frac else None
                outside = 0.0 if not use_frac or lo <= pred <= hi else abs(pred - real_frac)
                key = (outside > 0, outside, sc)
                if best is None or key < best_key:
                    best_key = key
                    best = {"unripe_pale": list(pale), "unripe_turning": list(turn), "turning_fraction": frac,
                            "score": sc, "w_over_iqr": per}
                    if use_frac:
                        best.update(colored_fraction=round(pred, 4), colored_fraction_real=round(real_frac, 4),
                                    colored_fraction_ci=[round(lo, 4), round(hi, 4)])
    return best


def zoom_for(render_axis_px, real_axis_px) -> float:
    """렌더 딸기 축(꼭지–끝) 픽셀 중앙값을 실사 중앙값에 맞추는 초점거리 배율 (0.1 단위).
    색 보정 렌더는 운용 시점이라 딸기가 작고(ripe ≈ 23 px), 실사 목표는 근접 촬영(ripe ≈ 123 px)이라
    가장자리 픽셀 비중이 달라 색 비교가 치우친다 → 시점·조명은 그대로 두고 초점거리만 늘린다."""
    r = np.asarray(render_axis_px, float)
    q = np.asarray(real_axis_px, float)
    return round(float(np.nanmedian(q) / np.nanmedian(r)), 1)


def aim_pose(T_world_cam: np.ndarray, target, up=(0.0, 0.0, 1.0)) -> np.ndarray:
    """카메라 위치는 그대로, 광축(-Z)이 target 을 향하도록 돌린 자세 (USD 카메라: -Z 앞, +Y 위).
    화면 가로축은 수평(월드 up 에 수직)으로 두어 기울지 않게 한다. 광축이 up 과 거의 평행하면 원래 가로축을 쓴다."""
    T = np.asarray(T_world_cam, float)
    c = T[:3, 3]
    f = np.asarray(target, float) - c
    f /= np.linalg.norm(f)
    x = np.cross(f, np.asarray(up, float))
    if np.linalg.norm(x) < 1e-6:
        x = T[:3, 0] - f * float(T[:3, 0] @ f)
    x /= np.linalg.norm(x)
    y = np.cross(x, f)
    A = np.eye(4)
    A[:3, 0], A[:3, 1], A[:3, 2], A[:3, 3] = x, y, -f, c
    return A


def pick_visible(box_rows, path_to_idx: dict, W: int, H: int, n: int, rng: np.random.Generator,
                 max_occ: float = 0.3) -> list[int]:
    """줌 전 렌더의 박스 [(prim 경로, 가림, x1, y1, x2, y2)] 에서 실제로 보이는 딸기 번호 n 개 (적으면 전부, 번호 순).
    가림 ≤ max_occ, 화면 가장자리에 안 닿음. 화면 범위만 보면 베드 뒤에 숨은 딸기를 겨누게 된다 (aim_check 12장 중 12장)."""
    ok = sorted({path_to_idx[p] for p, occ, x1, y1, x2, y2 in box_rows
                 if p in path_to_idx and occ <= max_occ and x1 > 0 and y1 > 0 and x2 < W and y2 < H})
    if len(ok) <= n:
        return ok
    return sorted(rng.choice(ok, size=n, replace=False).tolist())


def focal_scale(depth: float, fx0: float, length_m: float, target_px: float) -> float:
    """깊이 depth(m) 의 길이 length_m 딸기 축이 target_px 로 찍히는 초점거리 배율 (줌 전 fx0 기준)."""
    return float(target_px * depth / (fx0 * length_m))
