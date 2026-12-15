"""후보 모델 고르기: 각 가중치를 실사 s2 test 와 운용 시뮬 시험셋(288장, 키포인트 포함)에서 재고,
**두 시험 중 나쁜 쪽 누락률**이 가장 낮은 모델을 고른다 (같으면 두 시험 중 나쁜 쪽 포즈 mAP50 이 높은 쪽).

지표
  miss_rate, false_harvest_rate, ripe_ap50 : domain_gap/compare.py 와 같은 기준 (conf 0.5, IoU 0.5)
  pose_map50 : Ultralytics val 의 키포인트 mAP50 (꼭지·줄기 점 위치 정확도 → 파지점).
               실사는 <data>_kpt.yaml (키포인트 정답 있는 imanlab 만, evaluate.py 와 같은 기준), 시뮬은 전부.
출력: <out>/select.json, select.md

사용 (ml .venv):
  python select_model.py --weights A=$HOTEASIK/models/best.pt B=runs/.../B/weights/best.pt C1=... C2=...
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
for p in (HERE.parent / "domain_gap", HERE.parent / "ml"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))


def _key(r: dict) -> tuple:
    worst_miss = max(r["real"]["miss_rate"], r["sim"]["miss_rate"])
    worst_pose = min(r["real"]["pose_map50"], r["sim"]["pose_map50"])
    nan = math.isnan(worst_miss) or math.isnan(worst_pose)
    return (nan, worst_miss if not nan else 0.0, -worst_pose if not nan else 0.0)


def rank(results: list[dict]) -> list[dict]:
    out = []
    for r in sorted(results, key=_key):
        out.append({**r, "worst_miss_rate": max(r["real"]["miss_rate"], r["sim"]["miss_rate"]),
                    "worst_pose_map50": min(r["real"]["pose_map50"], r["sim"]["pose_map50"])})
    return out


def evaluate(weights: Path, data_yaml: Path, split: str, a) -> dict:
    from compare import domain_summary, per_image
    from ultralytics import YOLO
    model = YOLO(str(weights))
    s = domain_summary(per_image(model, data_yaml, split, a.imgsz, a.device, a.batch))
    from evaluate import pose_eval_data
    kpt_yaml = pose_eval_data(data_yaml) or data_yaml  # 실사는 키포인트 정답 있는 imanlab 만 (evaluate.py 와 같은 기준)
    v = model.val(data=str(kpt_yaml), split=split, imgsz=a.imgsz, device=a.device, batch=a.batch,
                  conf=0.001, iou=0.7, plots=False, verbose=False)
    s["pose_map50"] = float(v.pose.map50)
    return s


def report(ranked: list[dict]) -> str:
    lines = ["| 순위 | 모델 | 나쁜 쪽 누락률 | 누락률 실사 / 시뮬 | 오수확률 실사 / 시뮬 | ripe AP50 실사 / 시뮬 | 포즈 mAP50 실사 / 시뮬 |",
             "|---|---|---|---|---|---|---|"]
    for i, r in enumerate(ranked, 1):
        R, S = r["real"], r["sim"]
        lines.append(f"| {i} | {r['name']} | {r['worst_miss_rate']:.3f} | {R['miss_rate']:.3f} / {S['miss_rate']:.3f} | "
                     f"{R['false_harvest_rate']:.3f} / {S['false_harvest_rate']:.3f} | {R['ripe_ap50']:.3f} / {S['ripe_ap50']:.3f} | "
                     f"{R['pose_map50']:.3f} / {S['pose_map50']:.3f} |")
    return "\n".join(lines)


def main(a) -> None:
    from strawberry_common import DATASETS, METRICS
    real = Path(a.real_data or DATASETS / "s2.yaml")
    sim = Path(a.sim_data or DATASETS / "sim_greenhouse_kpt" / "sim_greenhouse_kpt.yaml")
    if not sim.exists():
        raise SystemExit(f"운용 시뮬 시험셋(키포인트 포함)이 없다: {sim} — ./run_generate.sh --mode test 먼저")
    results = []
    for item in a.weights:
        name, w = item.split("=", 1)
        print(f"평가 | {name} ({w})")
        results.append({"name": name, "weights": w, "real": evaluate(Path(w), real, "test", a),
                        "sim": evaluate(Path(w), sim, "test", a)})
    ranked = rank(results)
    out = Path(a.out or METRICS / "sim_adapt" / f"select_{datetime.now():%Y%m%d_%H%M}")
    out.mkdir(parents=True, exist_ok=True)
    (out / "select.json").write_text(json.dumps(ranked, ensure_ascii=False, indent=2, default=float))
    text = report(ranked)
    (out / "select.md").write_text(f"# 후보 모델 비교\n\n실사: {real} (test)\n시뮬: {sim} (test)\n\n{text}\n\n"
                                   f"선택: **{ranked[0]['name']}** ({ranked[0]['weights']})\n")
    print(text)
    print(f"선택: {ranked[0]['name']} | 저장: {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", nargs="+", required=True, help="이름=가중치경로 여러 개")
    ap.add_argument("--real-data", help="기본 $D/datasets/s2.yaml")
    ap.add_argument("--sim-data", help="기본 $D/datasets/sim_greenhouse_kpt/sim_greenhouse_kpt.yaml")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default="0")
    ap.add_argument("--out", help="기본 $D/metrics/sim_adapt/select_<시각>")
    main(ap.parse_args())
