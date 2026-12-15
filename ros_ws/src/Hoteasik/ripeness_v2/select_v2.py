"""학습 v2 후보 고르기: 수확 모드(내수 · 수출)별 누락률 · 오절단률을 실사 s2_v2 test 와 운용 시뮬 v2 시험에서 잰다 (ml .venv).

- 모드마다 정답 · 예측 클래스를 "대상 0 / 비대상 1" 로 바꾼 뒤, v1 과 같은 매칭(conf 0.5, IoU 0.5, evaluate.match)과
  같은 식(gap_stats.rates)으로 잰다.
    누락률   = 대상 딸기 중 대상으로 못 잡은 비율
    오절단률 = 대상으로 잡은 것 중 비대상 딸기인 비율 (v1 의 오수확률과 같은 식)
- 순위: 4개(모드 2 × 시험 2) 중 최악 누락률 → 최악 오절단률 → 최악 포즈 mAP50(높을수록).
- 함께: 시험별 7×7 단계 혼동 행렬 (+ 배경 · 놓침), 단계별 재현율. 실사 정답에는 c80 이 없다 (c90 으로 합침).
- --v1: v1 모델(ripe/unripe)을 {ripe → 두 모드 대상} 으로 같은 표에 "참고" 로 (순위 밖).

사용:
  python select_v2.py --weights R=… B=… C1=… C2=… --v1 ../models/best.pt
출력: ~/strawberry_ml/metrics/train_v2/select_<시각>/select.md, select.json
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
for p in (HERE, HERE.parent / "domain_gap", HERE.parent / "ml", HERE.parent / "ml" / "evaluation"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from stages import CLASS_NAMES, MODES, to_mode  # noqa: E402

CONF = 0.5
IOU = 0.5
V1_MAP = {0: 0, 1: 1}  # v1: ripe → 대상, unripe → 비대상 (두 모드 모두)


def _arrays(v: dict):
    gt = np.array(v["gt"], float).reshape(-1, 5)
    pr = np.array(v["pred"], float).reshape(-1, 6)
    return gt[:, 0].astype(int), gt[:, 1:], pr[:, 0].astype(int), pr[:, 1], pr[:, 2:]


def mode_rates(per: dict, mode: str, pred_map: dict[int, int] | None = None) -> dict:
    from evaluate import CP3, match, size_bin
    from gap_stats import rates
    cm = np.zeros((3, 3), int)
    for v in per.values():
        gc, gb, pc, pf, pb = _arrays(v)
        g2 = to_mode(gc, mode)
        p2 = np.array([pred_map[int(c)] for c in pc], int) if pred_map is not None else to_mode(pc, mode)
        res = match(gb, g2, pb, p2, pf, CP3, size_bin(gb, v["W"], v["H"]), size_bin(pb, v["W"], v["H"]))
        cm += sum(x[0] for x in res.values())
    return {k: float(x) for k, x in rates(cm).items()}


def _iou(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    from evaluate import box_iou
    return box_iou(a, b)


def stage_confusion(per: dict) -> np.ndarray:
    """행 = 정답 0~6 + 배경(7), 열 = 예측 0~6 + 놓침(7). conf ≥ 0.5, IoU ≥ 0.5, conf 내림차순 탐욕 (클래스 무관)."""
    n = len(CLASS_NAMES)
    cm = np.zeros((n + 1, n + 1), int)
    for v in per.values():
        gc, gb, pc, pf, pb = _arrays(v)
        keep = pf >= CONF
        pc, pf, pb = pc[keep], pf[keep], pb[keep]
        iou = _iou(gb, pb)
        used_g, used_p = set(), set()
        for j in np.argsort(-pf):
            cand = [(iou[i, j], i) for i in range(len(gb)) if i not in used_g and iou[i, j] >= IOU]
            if not cand:
                continue
            _, i = max(cand)
            used_g.add(i); used_p.add(int(j))
            cm[gc[i], pc[j]] += 1
        for i in range(len(gb)):
            if i not in used_g:
                cm[gc[i], n] += 1
        for j in range(len(pb)):
            if j not in used_p:
                cm[n, pc[j]] += 1
    return cm


def _worst(r: dict, key: str) -> float:
    vals = [r[t][m][key] for t in ("real", "sim") for m in MODES]
    return float("nan") if any(math.isnan(x) for x in vals) else max(vals)


def rank_v2(results: list[dict]) -> list[dict]:
    def k(r):
        wm, wf = _worst(r, "miss_rate"), _worst(r, "false_harvest_rate")
        wp = min(r["pose"]["real"], r["pose"]["sim"])
        nan = math.isnan(wm) or math.isnan(wf)
        return (nan, 0.0 if nan else wm, 0.0 if nan else wf, -wp)
    return [{**r, "worst_miss_rate": _worst(r, "miss_rate"), "worst_false_cut_rate": _worst(r, "false_harvest_rate")}
            for r in sorted(results, key=k)]


PRED_CONF = 0.25  # 모을 때 하한 (매칭은 CONF 0.5)


def collect(model, imgs: list[Path], batch: int, imgsz: int, device: str) -> dict:
    """이미지 → {stem: {W, H, gt [[cls, x1, y1, x2, y2]], pred [[cls, conf, x1, y1, x2, y2]]}}.
    compare.per_image 는 v1 3×3 매칭을 안에서 돌려 v2 정답(클래스 2 이상)에서 IndexError 라 쓰지 않는다."""
    from strawberry_common import image_size, read_yolo
    from ultralytics.data.utils import img2label_paths
    labels = img2label_paths([str(p) for p in imgs])
    out = {}
    for i in range(0, len(imgs), batch):
        chunk = imgs[i:i + batch]
        res = model.predict([str(p) for p in chunk], conf=PRED_CONF, imgsz=imgsz, device=device, verbose=False)
        for img, lab, r in zip(chunk, labels[i:i + batch], res):
            W, H = image_size(img)
            g = np.array(read_yolo(Path(lab)), float).reshape(-1, 5)
            xyxy = np.stack([(g[:, 1] - g[:, 3] / 2) * W, (g[:, 2] - g[:, 4] / 2) * H,
                             (g[:, 1] + g[:, 3] / 2) * W, (g[:, 2] + g[:, 4] / 2) * H], 1) if len(g) else np.zeros((0, 4))
            pb, pc, pf = (r.boxes.xyxy.cpu().numpy(), r.boxes.cls.cpu().numpy().astype(int), r.boxes.conf.cpu().numpy())
            out[img.stem] = {"W": W, "H": H,
                             "gt": [[int(c), *map(float, b)] for c, b in zip(g[:, 0].astype(int), xyxy)],
                             "pred": [[int(c), float(f), *map(float, b)] for c, f, b in zip(pc, pf, pb)]}
    return out


def evaluate_one(weights: Path, tests: dict, a, pred_map=None) -> dict:
    from strawberry_common import list_images
    from ultralytics import YOLO
    from ultralytics.data.utils import check_det_dataset
    model = YOLO(str(weights))
    out = {"weights": str(weights), "pose": {}, "confusion": {}}
    for t, y in tests.items():
        per = collect(model, list_images(Path(check_det_dataset(str(y))["test"])), a.batch, a.imgsz, a.device)
        out[t] = {m: mode_rates(per, m, pred_map) for m in MODES}
        if pred_map is None:
            out["confusion"][t] = stage_confusion(per).tolist()
            v = model.val(data=str(y), split="test", imgsz=a.imgsz, device=a.device, batch=a.batch,
                          conf=0.001, iou=0.7, plots=False, verbose=False)
            out["pose"][t] = float(v.pose.map50)
    return out


def _f(x) -> str:
    return "nan" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.3f}"


def report(ranked: list[dict], ref: dict | None) -> str:
    head = ("| 순위 | 모델 | 최악 누락률 | 최악 오절단률 | 내수 누락 실사/시뮬 | 수출 누락 실사/시뮬 | "
            "내수 오절단 실사/시뮬 | 수출 오절단 실사/시뮬 | 포즈 mAP50 실사/시뮬 |")
    tgt = lambda m: "{" + ", ".join(CLASS_NAMES[k] for k in MODES[m]) + "}"
    lines = ["# 학습 v2 후보 고르기 (착색 7단계)", "",
             f"대상: 내수 = {tgt('domestic')} (80 % 이상), 수출 = {tgt('export')} (70 % 이상). conf 0.5, IoU 0.5. "
             "실사 정답은 c80 을 c90 으로 합쳤다.", "",
             head, "|" + "---|" * 9]

    def row(rank, r):
        g = lambda t, m, k: _f(r[t][m][k])
        pose = f"{_f(r['pose'].get('real'))} / {_f(r['pose'].get('sim'))}" if r.get("pose") else "—"
        return (f"| {rank} | {r['name']} | {_f(r.get('worst_miss_rate'))} | {_f(r.get('worst_false_cut_rate'))} | "
                f"{g('real','domestic','miss_rate')} / {g('sim','domestic','miss_rate')} | "
                f"{g('real','export','miss_rate')} / {g('sim','export','miss_rate')} | "
                f"{g('real','domestic','false_harvest_rate')} / {g('sim','domestic','false_harvest_rate')} | "
                f"{g('real','export','false_harvest_rate')} / {g('sim','export','false_harvest_rate')} | {pose} |")
    lines += [row(i + 1, r) for i, r in enumerate(ranked)]
    if ref:
        lines.append(row("참고", {**ref, "worst_miss_rate": _worst(ref, "miss_rate"),
                                  "worst_false_cut_rate": _worst(ref, "false_harvest_rate"), "pose": None}))
    names = list(CLASS_NAMES) + ["배경/놓침"]
    n = len(CLASS_NAMES)
    for r in ranked:
        for t, cm in r["confusion"].items():
            cm = np.array(cm)
            lines += ["", f"## {r['name']} · {t} 단계 혼동 (행 정답, 열 예측; 마지막 = 배경 · 놓침)", "",
                      "| | " + " | ".join(names) + " | 재현율 |", "|---|" + "---|" * (n + 2)]
            for i in range(n + 1):
                rec = cm[i, i] / cm[i].sum() if i < n and cm[i].sum() else float("nan")
                lines.append(f"| {names[i]} | " + " | ".join(str(x) for x in cm[i]) + f" | {_f(rec) if i < n else ''} |")
    return "\n".join(lines) + "\n"


def main(a) -> None:
    from strawberry_common import DATASETS, METRICS
    tests = {"real": Path(a.real or DATASETS / "s2_v2" / "s2_v2.yaml"),
             "sim": Path(a.sim or DATASETS / "sim_synth_v2" / "sim_greenhouse_kpt.yaml")}
    results = []
    for spec in a.weights:
        name, w = spec.split("=", 1)
        r = evaluate_one(Path(w).expanduser(), tests, a)
        results.append({"name": name, **r})
        print(f"{name}: " + json.dumps({t: r[t] for t in tests}, ensure_ascii=False))
    ref = None
    if a.v1:
        ref = {"name": "v1 (ripe → 두 모드 대상)", **evaluate_one(Path(a.v1).expanduser(), tests, a, V1_MAP)}
    ranked = rank_v2(results)
    out = Path(a.out or METRICS / "train_v2" / f"select_{datetime.now():%Y%m%d_%H%M}")
    out.mkdir(parents=True, exist_ok=True)
    (out / "select.json").write_text(json.dumps({"ranked": ranked, "v1_reference": ref, "tests": {k: str(v) for k, v in tests.items()}},
                                                indent=1, ensure_ascii=False, default=float))
    text = report(ranked, ref)
    (out / "select.md").write_text(text)
    print(text)
    print(f"고른 모델: {ranked[0]['name']} ({ranked[0]['weights']}) | 저장: {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", nargs="+", required=True, help="이름=경로 …")
    ap.add_argument("--v1", help="v1 가중치 (참고 행)")
    ap.add_argument("--real")
    ap.add_argument("--sim")
    ap.add_argument("--out")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--device", default="0")
    ap.add_argument("--batch", type=int, default=16)
    main(ap.parse_args())
