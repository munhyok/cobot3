"""1차 보정: 렌더 이득으로 팔레트 역산 (numpy 만).

- 조명 1.0 측정만 쓴다. 채널별 이득 = 중앙값(렌더 linear / 후보 텍스처 linear)  (calib_math.fit_gain)
- deep_red : 숙도 0.92~0.95 후보 (착색 끝, 과숙 섞이기 전) 의 이득으로, 목표 = imanlab ripe 의 (색상, 채도, 명도) 중앙값
- white    : 숙도 0.40~0.45 후보 (바탕이 거의 white, 착색 전) 의 이득으로, 목표 = imanlab unripe_pale 중앙값
- light_red·overripe 는 deep_red 와 같은 비율, 씨 색은 각 바탕 비율만큼 옮긴다. green 은 그대로.
- 텍스처 채널이 ~0 (MIN_ALBEDO 미만) 이면 그 그룹에선 이득을 잴 수 없어 다른 그룹의 같은 채널 이득을 빌리고,
  비율(0 × 비율 = 0)이 아니라 목표에서 푼 값을 그대로 쓴다 (2026-12-14 1회차: deep_red G·B 가 0 에 갇혀 ripe 색상 5.5 → 0.3).
- --render-measurements 가 있으면 익은 딸기 꼭지→끝 10구간 색(ripe_profile)을 실측 color_position 구간 중앙값에 맞춘다
  (실측 ripe 는 꼭지 색상 17.7° → 끝 3.2°, 한 색으로는 위치별 색과 전체 색상을 못 맞춘다).
- 모든 갱신은 로그 공간에서 --step (기본 0.5) 만큼만 옮긴다 (2회차가 넘쳐 W/IQR 합 3.43 → 4.82).

사용: python3 color_calib/fit_palette.py --measurements M.csv --meta render/meta.json --target target.json \\
        [--base palette.json] --out palette.json
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from berry_shape import load_palette  # noqa: E402
from calib_math import fit_gain, hsv_median_to_linear, solve_albedo  # noqa: E402

# deep_red 는 과숙(OVERRIPE, 숙도 > 0.95) 이 섞이지 않고 착색이 끝난(≥ 0.92) 후보로만 맞춘다.
# (처음엔 0.97~1.0 을 써서 과숙 섞인 색으로 deep_red 를 맞추는 바람에 deep_red 만 계속 어두워지고 과숙은 밝게 남았다)
DEFAULTS = load_palette(None)
MIN_ALBEDO = 1e-3  # 이보다 작은 텍스처 채널은 이득을 잴 수 없다 (렌더/텍스처 가 반사광 때문에 수천으로 터짐)
GROUPS = {"deep_red": ((0.92, 0.95), "ripe"), "white": ((0.40, 0.45), "unripe_pale")}


def damp(old, solved, step: float) -> np.ndarray:
    """로그 공간에서 기존 → 풀린 값으로 step 만큼 (1 = 바로 풀린 값). 기존이 ~0 인 채널은 로그를 못 쓰므로 풀린 값."""
    old, solved = np.asarray(old, float), np.asarray(solved, float)
    ok = (old >= MIN_ALBEDO) & (solved > 0)
    out = solved.copy()
    out[ok] = np.exp((1 - step) * np.log(old[ok]) + step * np.log(solved[ok]))
    return out


def fit_profile(a, cands, base, gain_deep, step) -> tuple[np.ndarray, dict]:
    """익은 딸기 꼭지→끝 10구간 색 (ripe_profile). 구간 b: 이득 = 렌더 구간 색 / 현재 구간 색 (0 채널은 deep_red 이득),
    새 색 = 실측 구간 중앙값(색상·채도·명도 → linear) / 이득, damp 로 step 만큼."""
    lo, hi = GROUPS["deep_red"][0]
    pos = json.loads(Path(a.target).read_text())["position"]["ripe"]["median"]
    rows = [r for r in csv.DictReader(open(a.render_measurements))
            if abs(float(r["light"]) - 1.0) < 1e-6 and lo - 1e-9 <= cands[int(r["cand"])]["ripeness"] <= hi + 1e-9]
    if not rows:
        raise SystemExit(f"ripe_profile: 숙도 {lo}~{hi} 후보의 render_measurements 행이 없다")
    n = len(pos)
    cur = np.asarray(base["ripe_profile"], float) if "ripe_profile" in base else np.tile(base["deep_red"], (n, 1))
    new, gains = np.zeros((n, 3)), []
    for b in range(n):
        with np.errstate(all="ignore"):
            h, s_, v = (np.nanmedian([float(r[f"pos_{b}_{f}"]) for r in rows]) for f in ("hue", "sat", "val"))
        meas = hsv_median_to_linear(h, s_, v) if np.isfinite([h, s_, v]).all() else None
        g = np.array(gain_deep, float)
        if meas is not None:
            live = cur[b] >= MIN_ALBEDO
            g[live] = meas[live] / cur[b][live]
        want = hsv_median_to_linear(*pos[b][1:4]) / np.maximum(g, 1e-6)
        new[b] = np.clip(damp(cur[b], want, step), 0, 1)
        gains.append(g.round(4).tolist())
    return new, {"n": len(rows), "gain": gains}


def main(a) -> None:
    meas = [r for r in csv.DictReader(open(a.measurements)) if abs(float(r["light"]) - 1.0) < 1e-6]
    cands = json.loads(Path(a.meta).read_text())["candidates"]
    target = json.loads(Path(a.target).read_text())["classes"]
    base = load_palette(a.base)
    new = {k: v.copy() for k, v in base.items()}
    evidence = {}
    data = {}
    for key, ((lo, hi), tcls) in GROUPS.items():
        sel = [r for r in meas if lo - 1e-9 <= cands[int(r["cand"])]["ripeness"] <= hi + 1e-9]
        if not sel:
            raise SystemExit(f"{key}: 숙도 {lo}~{hi} 후보 측정이 없다")
        rend = np.array([[float(r["lin_r"]), float(r["lin_g"]), float(r["lin_b"])] for r in sel])
        alb = np.array([cands[int(r["cand"])]["albedo_lin"] for r in sel])
        data[key] = (sel, rend, alb, fit_gain(rend, alb), np.median(alb, axis=0) < MIN_ALBEDO)
    for key, ((lo, hi), tcls) in GROUPS.items():
        sel, rend, alb, gain, dead = data[key]
        gain = gain.copy()
        for c in np.flatnonzero(dead):  # 텍스처 채널 ~0: 이 그룹에선 이득을 알 수 없다 → 다른 그룹의 같은 채널 이득
            other = [g[3][c] for k, g in data.items() if k != key and not g[4][c]]
            if not other:
                raise SystemExit(f"{key}: 채널 {c} 이득을 정할 그룹이 없다 (모든 그룹 텍스처가 0)")
            gain[c] = float(np.median(other))
        t = target[tcls]
        tgt = hsv_median_to_linear(np.median(t["hue"]), np.median(t["sat"]), np.median(t["val"]))
        # 후보 텍스처 중앙값 → 팔레트 값: 후보 텍스처는 팔레트 색에 씨가 섞인 것이라 비율로 옮긴다
        want, clipped = solve_albedo(tgt, gain)
        ratio = want / np.maximum(np.median(alb, axis=0), 1e-6)
        solved = base[key] * ratio
        solved[dead] = want[dead]  # 0 인 채널은 비율로 못 옮긴다 (0 × 비율 = 0) → 목표에서 푼 값 그대로
        new[key] = np.clip(damp(base[key], solved, a.step), 0, 1)
        ratio = np.where(base[key] >= MIN_ALBEDO, new[key] / np.maximum(base[key], 1e-6), ratio)  # 딸린 항목도 같은 걸음
        if clipped or np.any(base[key] * ratio > 1):
            print(f"경고: {key} 가 [0, 1] 밖이라 잘렸다 — 조명이 너무 어둡거나 밝을 수 있음")
        evidence[key] = {"n": len(sel), "gain": gain.round(4).tolist(), "target_lin": tgt.round(4).tolist(),
                         "ratio": ratio.round(4).tolist(), "gain_borrowed": [bool(x) for x in dead]}
        def follow(item: str) -> np.ndarray:
            """딸린 항목: 비율로 옮기되, 0 채널(비율이 의미 없음)은 기본 팔레트의 (항목 / key) 관계를 유지."""
            v = base[item] * ratio
            v[dead] = DEFAULTS[item][dead] * new[key][dead] / np.maximum(DEFAULTS[key][dead], 1e-6)
            return np.clip(v, 0, 1)

        if key == "deep_red":
            new["light_red"] = follow("light_red")
            # 과숙은 기본 팔레트의 (과숙 / 짙은 빨강) 관계를 유지 — base 의 과숙이 예전 보정에서 안 옮겨졌을 수 있어 기본값 기준
            new["overripe"] = np.clip(DEFAULTS["overripe"] * new[key] / DEFAULTS["deep_red"], 0, 1)
            new["achene_ripe"] = follow("achene_ripe")
        else:
            new["achene_unripe"] = follow("achene_unripe")
        print(f"{key}: 측정 {len(sel)} 이득 {gain.round(3)} → {base[key].round(3)} ⇒ {new[key].round(3)}")
        if key == "deep_red":
            gain_deep = gain
    if a.render_measurements:
        new["ripe_profile"], evidence["ripe_profile"] = fit_profile(a, cands, base, gain_deep, a.step)
        print("ripe_profile (꼭지→끝): " + " ".join(str(c.round(3).tolist()) for c in new["ripe_profile"][[0, 4, 9]]) + " (구간 0·4·9)")
    out = {k: np.round(v, 4).tolist() for k, v in new.items()}
    out["_evidence"] = {"measurements": str(a.measurements), "target": str(a.target), **evidence}
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(f"저장: {a.out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--measurements", required=True)
    ap.add_argument("--meta", required=True)
    ap.add_argument("--target", required=True)
    ap.add_argument("--base", default=None)
    ap.add_argument("--out", required=True)
    ap.add_argument("--render-measurements", default=None,
                    help="berry_real.render_measure 의 render_measurements.csv → 익은 딸기 꼭지→끝 10구간 색(ripe_profile)도 맞춘다")
    ap.add_argument("--step", type=float, default=0.5,
                    help="로그 공간 걸음 (1 = 바로 목표, 0.5 = 절반). 2026-12-14 2회차가 넘쳐 나빠져 기본 0.5")
    main(ap.parse_args())
