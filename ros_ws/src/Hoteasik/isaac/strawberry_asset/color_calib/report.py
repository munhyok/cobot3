"""렌더 딸기 색 vs imanlab 실사 보고서: report.md (표) + spread_render_<class>.jpg (붉은 비율 순 시트).

판단: W / max(IQR, 특징별 최소 척도 calib_math.MIN_SCALE) < 0.25 가깝다, 그 밖은 다르다 (stats_compare 와 같은 척도). unripe 착색 비율(붉은 비율 > 0.5)도 비교.

사용: python3 color_calib/report.py --render <렌더 폴더> --target target.json [--out <렌더 폴더>/report]
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from calib_math import MIN_SCALE, w_over_iqr  # noqa: E402

CLOSE = 0.25
FEATS = {"red": "red", "hue": "hue_signed", "sat": "sat", "val": "val"}
SHEET_N = 60


def table_rows(meas: list[dict], target: dict) -> list[dict]:
    rows = []
    for cls, flag in (("ripe", "1"), ("unripe", "0")):
        sel = [m for m in meas if m["ripe"] == flag]
        for k, col in FEATS.items():
            synth = np.array([float(m[col]) for m in sel])
            real = np.asarray(target[cls][k], float)
            w = w_over_iqr(real, synth, MIN_SCALE[k])
            rows.append({"class": cls, "feature": k, "n_real": len(real), "n_render": len(synth),
                         "med_real": float(np.median(real)) if len(real) else float("nan"),
                         "med_render": float(np.median(synth)) if len(synth) else float("nan"),
                         "w_over_iqr": w, "verdict": "가깝다" if w < CLOSE else "다르다"})
    return rows


def position_rows(meas: list[dict], position: dict) -> list[dict]:
    """위치별 색 (꼭지→끝 10구간): 렌더 구간 중앙값 vs 실측 구간 중앙값, |차| / max(실측 IQR, MIN_SCALE) 의 구간 최댓값.
    meas = berry_real.render_measure 의 render_measurements.csv 행, position = real_dist color_position."""
    rows = []
    for cls in position:
        sel = [m for m in meas if (m["ripe"] in ("True", "1")) == (cls == "ripe")]
        if not sel:
            continue
        med, q1, q3 = (np.asarray(position[cls][k], float) for k in ("median", "q1", "q3"))
        for fi, f in enumerate(FEATS):
            vals = np.array([[float(m[f"pos_{b}_{f}"]) for b in range(10)] for m in sel])
            with np.errstate(all="ignore"):
                sm = np.nanmedian(vals, axis=0)
            d = np.abs(sm - med[:, fi]) / np.maximum(q3[:, fi] - q1[:, fi], MIN_SCALE[f])
            b = int(np.nanargmax(d)) if np.isfinite(d).any() else -1
            st = float(d[b]) if b >= 0 else float("nan")
            rows.append({"class": cls, "feature": f, "worst_bin": b, "stat": st, "n_render": len(sel),
                         "verdict": "가깝다" if st < CLOSE else "다르다"})
    return rows


def sheet(render: Path, meas: list[dict], flag: str, out: Path) -> None:
    import cv2
    sel = sorted([m for m in meas if m["ripe"] == flag], key=lambda m: float(m["red"]))
    if not sel:
        return
    pick = [sel[int(i)] for i in np.linspace(0, len(sel) - 1, min(SHEET_N, len(sel)))]
    tiles = []
    for m in pick:
        info = json.loads((render / "boxes" / f"{m['stem']}.json").read_text())
        img = cv2.imread(str(render / "images" / f"{m['stem']}.png"))
        b = next(bb for bb in info["boxes"] if bb[0] == int(m["cand"]))
        x1, y1, x2, y2 = b[1:5]
        t = cv2.resize(img[y1:y2, x1:x2], (96, 96))
        t = cv2.copyMakeBorder(t, 0, 16, 0, 0, cv2.BORDER_CONSTANT, value=(40, 40, 40))
        cv2.putText(t, f"{float(m['red']):.2f} {float(m['hue_signed']):.0f}d", (2, 108), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                    (255, 255, 255), 1)
        tiles.append(t)
    while len(tiles) % 10:
        tiles.append(np.full_like(tiles[0], 40))
    grid = np.vstack([np.hstack(tiles[i:i + 10]) for i in range(0, len(tiles), 10)])
    cv2.imwrite(str(out), grid)


def main(a) -> None:
    render = Path(a.render)
    out = Path(a.out or render / "report")
    out.mkdir(parents=True, exist_ok=True)
    meas = list(csv.DictReader(open(render / "measurements.csv")))
    target = json.loads(Path(a.target).read_text())["classes"]
    rows = table_rows(meas, target)
    lines = ["| 클래스 | 특징 | 중앙값 실사 → 렌더 | W/IQR | 판단 |", "|---|---|---|---|---|"]
    lines += [f"| {r['class']} | {r['feature']} | {r['med_real']:.3g} → {r['med_render']:.3g} | {r['w_over_iqr']:.2f} | {r['verdict']} |"
              for r in rows]
    un_real = np.asarray(target["unripe"]["red"], float)
    un_rend = np.array([float(m["red"]) for m in meas if m["ripe"] == "0"])
    turning = (f"unripe 착색 비율 (붉은 비율 > 0.5): 실사 {(un_real > 0.5).mean():.2f} · 렌더 "
               f"{(un_rend > 0.5).mean() if len(un_rend) else float('nan'):.2f}")
    text = "\n".join(lines) + "\n\n" + turning
    tj = json.loads(Path(a.target).read_text())
    rm = render / "render_measurements.csv"
    if "position" in tj and rm.exists():
        pr = position_rows(list(csv.DictReader(open(rm))), tj["position"])
        text += ("\n\n위치별 색 (꼭지→끝 10구간, |렌더 중앙값 − 실측 중앙값| / 실측 IQR 의 최댓값)\n\n"
                 "| 클래스 | 특징 | 가장 다른 구간 | 값 | 판단 |\n|---|---|---|---|---|\n"
                 + "\n".join(f"| {r['class']} | {r['feature']} | {r['worst_bin']} | {r['stat']:.2f} | {r['verdict']} |" for r in pr))
    (out / "report.md").write_text(f"# 렌더 딸기 색 vs imanlab\n\n렌더: {render}\n목표: {a.target}\n\n{text}\n")
    for cls, flag in (("ripe", "1"), ("unripe", "0")):
        sheet(render, meas, flag, out / f"spread_render_{cls}.jpg")
    print(text)
    print(f"저장: {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--render", required=True)
    ap.add_argument("--target", required=True)
    ap.add_argument("--out")
    main(ap.parse_args())
