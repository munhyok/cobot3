"""합성 vs 실사 분포 비교: 특징마다 2표본 KS 검정 + Wasserstein 거리 (real_stats.py 출력 두 개를 비교).

여기서는 H₀ 검정이 맞는 도구다 — H₀: "합성과 실사의 특징 분포가 같다".
다만 표본이 수천 개라 작은 차이도 p 가 아주 작아진다. 그래서 판단은 크기로 한다:
  w_over_iqr = Wasserstein 거리 / 실사 사분위 범위 (단위 없는 차이 크기). 0.25 미만이면 "가깝다", 1 넘으면 "크게 다르다".
무작위 범위가 실사를 '덮는지'는 cover_p5_p95 (합성 5~95 % 구간이 실사 5~95 % 구간을 포함하는지) 로 본다 —
도메인 무작위화는 실사보다 넓게 퍼지는 것이 목적이라 분포가 똑같을 필요는 없다.

사용 (ml .venv):
  python stats_compare.py --real $D/metrics/sim_adapt/real_stats.json --synth $D/metrics/sim_adapt/synth_stats.json
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

CLOSE, FAR = 0.25, 1.0


def compare_features(real: dict, synth: dict, features=None) -> list[dict]:
    from scipy.stats import ks_2samp, wasserstein_distance
    from real_stats import FEATURES

    rows = []
    for k in features or FEATURES:
        r = np.asarray(real.get(k, []), float)
        s = np.asarray(synth.get(k, []), float)
        row = {"feature": k, "n_real": int(len(r)), "n_synth": int(len(s))}
        if len(r) < 2 or len(s) < 2:
            row.update(ks=math.nan, p=math.nan, wasserstein=math.nan, w_over_iqr=math.nan,
                       med_real=float(np.median(r)) if len(r) else math.nan,
                       med_synth=float(np.median(s)) if len(s) else math.nan, cover_p5_p95=False)
            rows.append(row)
            continue
        ks = ks_2samp(r, s)
        w = float(wasserstein_distance(r, s))
        iqr = float(np.subtract(*np.percentile(r, [75, 25]))) or float(np.std(r)) or 1.0
        rp5, rp95 = np.percentile(r, [5, 95])
        sp5, sp95 = np.percentile(s, [5, 95])
        row.update(ks=float(ks.statistic), p=float(ks.pvalue), wasserstein=w, w_over_iqr=w / iqr,
                   med_real=float(np.median(r)), med_synth=float(np.median(s)),
                   cover_p5_p95=bool(sp5 <= rp5 and sp95 >= rp95))
        rows.append(row)
    return rows


def _verdict(row) -> str:
    v = row["w_over_iqr"]
    if math.isnan(v):
        return "자료 없음"
    return "가깝다" if v < CLOSE else ("크게 다르다" if v > FAR else "차이 있음")


def report(rows) -> str:
    lines = ["| 특징 | n 실사 | n 합성 | 중앙값 실사 → 합성 | KS | p | W/IQR | 판단 | 실사 5~95% 덮음 |",
             "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f"| {r['feature']} | {r['n_real']} | {r['n_synth']} | {r['med_real']:.3g} → {r['med_synth']:.3g} | "
                     f"{r['ks']:.3f} | {r['p']:.2g} | {r['w_over_iqr']:.2f} | {_verdict(r)} | "
                     f"{'예' if r['cover_p5_p95'] else '아니오'} |")
    return "\n".join(lines)


def main(a) -> None:
    real = json.loads(Path(a.real).read_text())["values"]
    synth = json.loads(Path(a.synth).read_text())["values"]
    rows = compare_features(real, synth)
    text = report(rows)
    print(text)
    out = Path(a.out or Path(a.synth).with_name("stats_compare.md"))
    out.write_text(f"# 합성 vs 실사 분포\n\n실사: {a.real}\n합성: {a.synth}\n\n{text}\n")
    print(f"저장: {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--real", required=True)
    ap.add_argument("--synth", required=True)
    ap.add_argument("--out")
    main(ap.parse_args())
