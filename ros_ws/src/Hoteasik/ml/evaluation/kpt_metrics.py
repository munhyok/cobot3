"""키포인트 지표 (설계 docs/superpowers/specs/2026-12-11-strawberry-pose-keypoint-design.md 5.4).

키포인트 배열 k: 모양 (3, 3) = [x, y, v] × [줄기 점, 꼭지, 끝점], 원본 픽셀. v = 0이면 없음.
열매 길이 L = 정답 꼭지↔끝점 거리. 오차는 L로 나눈 값(정규화)으로 본다.
  PCK@0.1 = 오차 ≤ 0.1·L 비율, NME = 오차/L 평균
  2D 파지점 = 꼭지 + 0.3 × (꼭지 − 끝점)  (열매 3~4 cm에서 1 cm에 해당하는 비율, 깊이 없이 근사)
"""
from __future__ import annotations

import math

import numpy as np

CALYX, TIP = 1, 2
GRASP_K = 0.3
PCK_ALPHA = 0.1
NAN = float("nan")


def _vis(k: np.ndarray, i: int) -> bool:
    return bool(k[i, 2] > 0)


def fruit_len(k: np.ndarray) -> float:
    """꼭지↔끝점 거리. 둘 중 하나라도 보임 0이면 nan."""
    if not (_vis(k, CALYX) and _vis(k, TIP)):
        return NAN
    return float(np.hypot(*(k[CALYX, :2] - k[TIP, :2])))


def grasp2d(k: np.ndarray) -> np.ndarray:
    return k[CALYX, :2] + GRASP_K * (k[CALYX, :2] - k[TIP, :2])


def axis_angle_deg(gt: np.ndarray, pr: np.ndarray) -> float:
    """(끝점→꼭지) 두 방향 사이 각도. 어느 한쪽 길이가 0이면 nan."""
    a, b = gt[CALYX, :2] - gt[TIP, :2], pr[CALYX, :2] - pr[TIP, :2]
    na, nb = np.hypot(*a), np.hypot(*b)
    if na == 0 or nb == 0:
        return NAN
    return math.degrees(math.acos(float(np.clip(np.dot(a, b) / (na * nb), -1.0, 1.0))))


def pair_errors(gt: np.ndarray, pr: np.ndarray, box_center: np.ndarray) -> dict:
    """매칭된 딸기 하나의 정규화 오차. 정답 점이 보임 0이면 그 키는 nan, L이 nan이거나 0이면 전부 nan.
    grasp_boxcenter = 예측 박스 중심을 파지점으로 쓸 때의 오차 (박스 중심 방식과 같은 정답으로 비교)."""
    keys = ("calyx", "tip", "axis_deg", "grasp", "grasp_boxcenter")
    L = fruit_len(gt)
    if not (L > 0):
        return dict.fromkeys(keys, NAN)
    d = lambda p, q: float(np.hypot(*(np.asarray(p, float) - np.asarray(q, float)))) / L
    g = grasp2d(gt)
    return {
        "calyx": d(pr[CALYX, :2], gt[CALYX, :2]),
        "tip": d(pr[TIP, :2], gt[TIP, :2]),
        "axis_deg": axis_angle_deg(gt, pr),
        "grasp": d(grasp2d(pr), g),
        "grasp_boxcenter": d(box_center, g),
    }


def summarize(errs: list[dict]) -> dict:
    """nan은 빼고 집계. 유효 값이 없으면 nan. n_kpt = calyx가 nan이 아닌 쌍 수."""
    col = lambda k: np.array([e[k] for e in errs if not math.isnan(e[k])], float)
    frac = lambda x: float((x <= PCK_ALPHA).mean()) if len(x) else NAN
    mean = lambda x: float(x.mean()) if len(x) else NAN
    med = lambda x: float(np.median(x)) if len(x) else NAN
    c, t = col("calyx"), col("tip")
    return {
        "pck01_calyx": frac(c), "pck01_tip": frac(t),
        "nme_calyx": mean(c), "nme_tip": mean(t),
        "axis_err_deg": med(col("axis_deg")),
        "grasp2d_nerr": med(col("grasp")), "grasp2d_boxcenter_nerr": med(col("grasp_boxcenter")),
        "n_kpt": int(len(c)),
    }
