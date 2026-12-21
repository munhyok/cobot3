"""실사↔시뮬 차이 통계 (순수 numpy).

혼동 행렬은 ml/evaluation/evaluate.py 와 같은 3×3: 행 = 정답 [ripe, unripe, 배경], 열 = 예측 [ripe, unripe, 배경].
  누락률   = (b + c) / (a + b + c)
  오수확률 = d / (a + d + g)

판정은 효과 크기 Δ(= 시뮬 − 실사)와 묶음(클러스터) 부트스트랩 95% CI로 하고, 순열검정 p 는 보조로만 쓴다.
같은 모종을 여러 시점에서 찍은 이미지는 독립이 아니므로 모종(묶음) 단위로 뽑는다.
"""
from __future__ import annotations

import re

import numpy as np

MARGIN = 0.10                                  # 실용상 의미 있는 차이 (설계 3장)
METRICS = ("miss_rate", "false_harvest_rate")
_SIM_STEM = re.compile(r"^(sim_.+)_v\d+$")


def rates(cm: np.ndarray) -> dict[str, float]:
    """3×3 혼동 행렬 → 누락률·오수확률. 분모가 0이면 nan."""
    cm = np.asarray(cm)
    a, b, c = cm[0]
    d = cm[1, 0]
    g = cm[2, 0]
    gt_ripe, pred_ripe = a + b + c, a + d + g
    return {"miss_rate": (b + c) / gt_ripe if gt_ripe else float("nan"),
            "false_harvest_rate": d / pred_ripe if pred_ripe else float("nan")}


def cluster_of(stem: str) -> str:
    """시뮬 이미지 sim_<변형>_v<k> → sim_<변형> (같은 모종). 실사 이미지는 자기 자신이 묶음."""
    m = _SIM_STEM.match(stem)
    return m.group(1) if m else stem


def group(per_image: dict[str, np.ndarray]) -> dict[str, np.ndarray]:
    """이미지 stem → 3×3 를 묶음별로 합친다."""
    out: dict[str, np.ndarray] = {}
    for stem, cm in per_image.items():
        k = cluster_of(stem)
        out[k] = out.get(k, np.zeros((3, 3), dtype=int)) + np.asarray(cm)
    return out


def _stack(d: dict[str, np.ndarray]) -> np.ndarray:
    return np.stack([np.asarray(v) for v in d.values()]) if d else np.zeros((0, 3, 3), dtype=int)


def _delta(sim_cm: np.ndarray, real_cm: np.ndarray, metric: str) -> float:
    return rates(sim_cm)[metric] - rates(real_cm)[metric]


def bootstrap_delta(sim: dict[str, np.ndarray], real: dict[str, np.ndarray],
                    n_boot: int = 2000, seed: int = 0) -> dict[str, dict]:
    """묶음 단위 복원추출로 Δ(시뮬 − 실사)의 백분위 95% CI. nan 회차는 빼고 그 수를 n_nan 에 적는다."""
    rng = np.random.default_rng(seed)
    S, R = _stack(sim), _stack(real)
    boots = {m: [] for m in METRICS}
    for _ in range(n_boot):
        s = S[rng.integers(0, len(S), len(S))].sum(0)
        r = R[rng.integers(0, len(R), len(R))].sum(0)
        for m in METRICS:
            boots[m].append(_delta(s, r, m))
    out = {}
    for m in METRICS:
        v = np.array(boots[m], dtype=float)
        ok = v[~np.isnan(v)]
        lo, hi = (np.percentile(ok, [2.5, 97.5]) if len(ok) else (float("nan"), float("nan")))
        out[m] = {"delta": _delta(S.sum(0), R.sum(0), m), "lo": float(lo), "hi": float(hi),
                  "n_nan": int(np.isnan(v).sum())}
    return out


def permutation_p(sim: dict[str, np.ndarray], real: dict[str, np.ndarray], metric: str,
                  n_perm: int = 2000, seed: int = 0) -> float:
    """묶음 단위로 도메인 라벨을 섞는 양측 순열검정. p = (|Δ섞음| ≥ |Δ관측| 횟수 + 1) / (n_perm + 1)."""
    rng = np.random.default_rng(seed)
    S, R = _stack(sim), _stack(real)
    pool = np.concatenate([S, R])
    obs = abs(_delta(S.sum(0), R.sum(0), metric))
    count = 0
    for _ in range(n_perm):
        idx = rng.permutation(len(pool))
        d = _delta(pool[idx[:len(S)]].sum(0), pool[idx[len(S):]].sum(0), metric)
        if not np.isnan(d) and abs(d) >= obs:
            count += 1
    return (count + 1) / (n_perm + 1)


def verdict(ci: dict[str, dict], ap50_drop: float, margin: float = MARGIN) -> str:
    """different: 어느 지표든 CI 하한 > margin, 또는 ripe AP50 이 margin 넘게 떨어짐.
    practically_same: 모든 지표 CI 상한 < margin 이고 AP50 하락 ≤ margin. 그 밖은 inconclusive."""
    if ap50_drop > margin or any(ci[m]["lo"] > margin for m in METRICS):
        return "different"
    if all(ci[m]["hi"] < margin for m in METRICS):
        return "practically_same"
    return "inconclusive"


def _iou(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    if len(a) == 0 or len(b) == 0:
        return np.zeros((len(a), len(b)))
    lt = np.maximum(a[:, None, :2], b[None, :, :2])
    rb = np.minimum(a[:, None, 2:], b[None, :, 2:])
    inter = np.clip(rb - lt, 0, None).prod(2)
    area = lambda x: (x[:, 2] - x[:, 0]) * (x[:, 3] - x[:, 1])  # noqa: E731
    return inter / (area(a)[:, None] + area(b)[None, :] - inter + 1e-9)


def tp_flags(gt_xyxy: np.ndarray, pr_xyxy: np.ndarray, pr_conf: np.ndarray, iou_thr: float = 0.5) -> np.ndarray:
    """한 이미지·한 클래스: conf 높은 순으로 아직 안 쓴 정답 중 IoU 가장 큰 것(≥ iou_thr)에 짝지어 TP 표시."""
    flags = np.zeros(len(pr_xyxy), dtype=bool)
    iou = _iou(np.asarray(gt_xyxy, float), np.asarray(pr_xyxy, float))
    used = np.zeros(len(gt_xyxy), dtype=bool)
    for j in np.argsort(-np.asarray(pr_conf)):
        if len(gt_xyxy) == 0:
            break
        cand = np.where(~used, iou[:, j], -1.0)
        i = int(np.argmax(cand))
        if cand[i] >= iou_thr:
            used[i] = True
            flags[j] = True
    return flags


def ap50(dets: list[tuple[float, bool]], n_gt: int) -> float:
    """(conf, TP 여부) 목록 + 정답 수 → AP (정밀도 포락선 아래 면적, 전체 점 보간). 정답 0 이면 nan.
    Ultralytics(101점 보간)와 소수점 셋째 자리 정도 다를 수 있어, 실사·시뮬 모두 이 함수로 잰다."""
    if n_gt == 0:
        return float("nan")
    if not dets:
        return 0.0
    tp = np.array([t for _, t in sorted(dets, key=lambda d: -d[0])], dtype=float)
    ctp, cfp = np.cumsum(tp), np.cumsum(1 - tp)
    recall = np.concatenate([[0.0], ctp / n_gt])
    precision = np.concatenate([[1.0], ctp / (ctp + cfp)])
    precision = np.maximum.accumulate(precision[::-1])[::-1]
    return float(np.sum((recall[1:] - recall[:-1]) * precision[1:]))
