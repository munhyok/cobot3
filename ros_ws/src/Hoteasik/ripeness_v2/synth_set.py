"""합성 학습용 딸기 숙도 목록: 착색 7단계를 n_per 개씩 고르게 (numpy 만).

c90 [r90, 1.0] · c80 [r80, r90) · … · c40 [r40, r50) 각 n_per 개 균등,
u40 = 노랑 · 백색 [0.30, 0.45] n_per//2 개 + [0.45, r40) 나머지. 구간 안쪽 ±0.001 에서 뽑아 반올림해도 단계가 안 바뀐다.

사용: ./isaac_py.sh make_berries.py … --ripeness-list $(python synth_set.py --stages stages_v2.json)
"""
from __future__ import annotations

import argparse

import numpy as np

from stages import BOUND_KEYS, load_bounds

PALE = (0.30, 0.45)
EPS = 0.001
N_PER = 15  # 7단계 × 15 = 105개


def _draw(rng, lo, hi, n) -> list[float]:
    return [round(float(x), 3) for x in rng.uniform(lo + EPS, hi - EPS, n)]


def stratified_ripeness(bounds: dict, n_per: int = N_PER, seed: int = 0) -> list[float]:
    rng = np.random.default_rng(seed)
    edges = [bounds[k] for k in BOUND_KEYS] + [1.0]  # r40 … r90, 1.0
    out = []
    for lo, hi in reversed(list(zip(edges[:-1], edges[1:]))):  # c90 → c40
        out += _draw(rng, lo, hi, n_per)
    n_pale = n_per // 2
    out += [round(float(x), 3) for x in rng.uniform(PALE[0], PALE[1], n_pale)]
    out += _draw(rng, PALE[1], bounds[BOUND_KEYS[0]], n_per - n_pale)
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--stages", required=True)
    ap.add_argument("--n-per", type=int, default=N_PER)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    print(" ".join(f"{x:.3f}" for x in stratified_ripeness(load_bounds(a.stages), a.n_per, a.seed)))
