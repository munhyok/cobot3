"""2차 보정: 숙도 분포 (numpy 만). 후보 숙도별 렌더 특징 중앙값을 숙도로 보간해 격자 탐색 (calib_math.fit_range / fit_mixture).

ripe  : 구간 [lo, hi] 하나, 목표 = imanlab ripe
unripe: 노랑(pale) 구간 + 착색(turning) 구간 혼합, 목표 = imanlab unripe 전체
특징  : red, hue(signed), sat, val. 결과 ripeness.json 에 W/IQR 표를 함께 적는다.

사용: python3 color_calib/fit_ripeness.py --measurements M.csv --target target.json --out ripeness.json
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from calib_math import fit_mixture, fit_range  # noqa: E402

RIPE_RANGES = [[lo, hi] for lo in (0.9, 0.92, 0.95, 0.97) for hi in (0.98, 1.0)]  # 하한 ≥ RIPE_MIN (imanlab 기준)
# 착색 비율을 맞출 수 있게 넓힘 (2026-12-14: 실측 unripe 착색 0.41 인데 격자 최대 0.4 · 착색 구간 0.45~ 라 렌더 0.24)
GRID = {"pale": [[0.30, 0.40], [0.35, 0.45], [0.38, 0.45]],
        "turning": [[0.45, 0.70], [0.50, 0.85], [0.55, 0.89], [0.60, 0.89], [0.65, 0.89], [0.70, 0.89]],
        "fraction": [0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5, 0.55, 0.6, 0.65, 0.7]}
FEATS = {"red": "red", "hue": "hue_signed", "sat": "sat", "val": "val"}  # 목표 키 → 측정 열
RIPE_MIN = 0.9


def per_candidate(meas) -> tuple[np.ndarray, dict]:
    by = {}
    for r in meas:
        by.setdefault(float(r["ripeness"]), []).append(r)
    rs = np.array(sorted(by))
    feats = {k: np.array([np.median([float(x[col]) for x in by[r]]) for r in rs]) for k, col in FEATS.items()}
    return rs, feats


def main(a) -> None:
    meas = list(csv.DictReader(open(a.measurements)))
    target = {c: {k: np.array(v) for k, v in d.items()} for c, d in json.loads(Path(a.target).read_text())["classes"].items()}
    rs, feats = per_candidate(meas)
    ripe = fit_range(rs, feats, target["ripe"], RIPE_RANGES)
    un = fit_mixture(rs, feats, target["unripe"], GRID)
    out = {"ripe_min": RIPE_MIN, "ripe": ripe["range"], "unripe_pale": un["unripe_pale"],
           "unripe_turning": un["unripe_turning"], "turning_fraction": un["turning_fraction"],
           "_evidence": {"measurements": str(a.measurements), "ripe_w_over_iqr": ripe["w_over_iqr"],
                         "colored_fraction": {k: un.get(k) for k in ("colored_fraction", "colored_fraction_real", "colored_fraction_ci")},
                         "unripe_w_over_iqr": un["w_over_iqr"], "n_candidates": int(len(rs))}}
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps({k: v for k, v in out.items() if k != "_evidence"}, ensure_ascii=False))
    for cls, per in (("ripe", ripe["w_over_iqr"]), ("unripe", un["w_over_iqr"])):
        print(f"{cls:7s} W/IQR " + " ".join(f"{k} {v:.2f}" for k, v in per.items()))
    if "colored_fraction" in un:
        print(f"unripe 착색 비율 예측 {un['colored_fraction']:.2f} · 실측 {un['colored_fraction_real']:.2f} "
              f"(95 % 구간 {un['colored_fraction_ci'][0]:.2f}~{un['colored_fraction_ci'][1]:.2f})")
    print(f"저장: {a.out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--measurements", required=True)
    ap.add_argument("--target", required=True)
    ap.add_argument("--out", required=True)
    main(ap.parse_args())
