"""imanlab 실사 딸기 색 분포 (목표) — metrics/class_check/boxes.csv 에서 (numpy 만).

boxes.csv 열: dataset,id,cls,red,hue,sat,val,side640 (ml/data/class_check.py, stats.color_feats 계산).
클래스: ripe, unripe, unripe_pale (붉은 비율 < 0.1), unripe_turning (≥ 0.1, 끝부터 물드는 딸기 — imanlab 은 unripe).
hue 는 signed (−180, 180].

사용: python3 color_calib/target_stats.py [--boxes …/boxes.csv] [--out ~/strawberry_ml/metrics/berry_color/target.json]
      python3 color_calib/target_stats.py --real-dist ~/strawberry_ml/metrics/berry_real/real_dist.json --out …/target_real.json
  --real-dist: 목표를 박스 가운데 50 % 대신 실측 윤곽 전체 색(berry_real, s2 train)으로. 렌더도 윤곽으로 재야 같은 비교가 된다
  (render_berry_colors.py --save-seg → measure_colors.py --region outline). 위치별 색(position)도 같이 저장한다.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from calib_math import signed_hue

TURNING_RED_MIN = 0.1
FEATS = ("red", "hue", "sat", "val")
DEFAULT_BOXES = Path.home() / "strawberry_ml" / "metrics" / "class_check" / "boxes.csv"
DEFAULT_OUT = Path.home() / "strawberry_ml" / "metrics" / "berry_color" / "target.json"


def load_target(csv_path, dataset: str = "imanlab") -> dict:
    rows = [r for r in csv.DictReader(open(csv_path)) if r["dataset"] == dataset]
    out = {}

    def pack(sel):
        d = {k: np.array([float(r[k]) for r in sel]) for k in FEATS}
        d["hue"] = signed_hue(d["hue"])
        return d

    out["ripe"] = pack([r for r in rows if r["cls"] == "ripe"])
    un = [r for r in rows if r["cls"] == "unripe"]
    out["unripe"] = pack(un)
    out["unripe_pale"] = pack([r for r in un if float(r["red"]) < TURNING_RED_MIN])
    out["unripe_turning"] = pack([r for r in un if float(r["red"]) >= TURNING_RED_MIN])
    return out


def _split(cls_feats: dict) -> dict:
    d = {k: np.asarray(cls_feats[k], float) for k in FEATS}
    d["hue"] = signed_hue(d["hue"])
    return d


def load_target_real(real_dist_path) -> dict:
    """real_dist.json 의 color_whole (실측 윤곽 전체 색) → load_target 과 같은 모양."""
    cw = json.loads(Path(real_dist_path).read_text())["color_whole"]
    out = {"ripe": _split(cw["ripe"]), "unripe": _split(cw["unripe"])}
    un = out["unripe"]
    ok = np.isfinite(un["red"])
    pale, turn = ok & (un["red"] < TURNING_RED_MIN), ok & (un["red"] >= TURNING_RED_MIN)
    out["unripe_pale"] = {k: v[pale] for k, v in un.items()}
    out["unripe_turning"] = {k: v[turn] for k, v in un.items()}
    for c in out:
        keep = np.isfinite(out[c]["red"])
        out[c] = {k: v[keep] for k, v in out[c].items()}
    return out


def main(a) -> None:
    if a.real_dist:
        t = load_target_real(a.real_dist)
        head = {"real_dist": str(a.real_dist), "dataset": "imanlab (s2 train, 윤곽 전체)",
                "position": json.loads(Path(a.real_dist).read_text())["color_position"]}
    else:
        t = load_target(a.boxes, a.dataset)
        head = {"boxes": str(a.boxes), "dataset": a.dataset}
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps({**head, "classes": {c: {k: v.tolist() for k, v in d.items()} for c, d in t.items()}}))
    for c, d in t.items():
        n = len(d["red"])
        meds = " ".join(f"{k} {np.median(d[k]):.3g}" for k in FEATS) if n else ""
        print(f"{c:15s} n {n:5d}  중앙값 {meds}")
    n_un = len(t["unripe"]["red"])
    if n_un:
        print(f"unripe 중 붉은 비율 > 0.5: {(t['unripe']['red'] > 0.5).mean():.2f}")
    print(f"저장: {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--boxes", default=str(DEFAULT_BOXES))
    ap.add_argument("--dataset", default="imanlab")
    ap.add_argument("--out", default=str(DEFAULT_OUT))
    ap.add_argument("--real-dist", default=None, help="berry_real real_dist.json (윤곽 전체 색을 목표로)")
    main(ap.parse_args())
