"""실사 vs Isaac 시뮬: 같은 모델·같은 기준으로 평가해 차이 Δ(시뮬 − 실사)와 95% CI 로 판정한다.

평가 기준은 ml/evaluation/evaluate.py 와 같다 (그 파일의 match·size_bin 을 그대로 import):
  예측 conf ≥ 0.5 (CP3), IoU ≥ 0.5, conf 높은 순 1:1 클래스 무관 매칭 → 이미지별 3×3 혼동 행렬.
ripe AP50 은 시뮬 정답에 키포인트가 없어 Ultralytics pose val 을 쓸 수 없으므로, 두 도메인 모두 gap_stats.ap50
  (예측 conf ≥ 0.001, 클래스별 매칭, 전체 점 보간) 으로 잰다. results.csv 의 ripe_AP50 과 소수점 셋째 자리쯤 다를 수 있다.
통계: 묶음(시뮬 = 모종 변형, 실사 = 이미지) 부트스트랩 CI + 묶음 순열검정 p (보조). 판정은 gap_stats.verdict.

사용 (ml .venv: source ../ml/env.sh):
  python compare.py                       # 실사 s2 test vs 시뮬 sim_gap test
  python compare.py --real-split val --n-boot 100 --out /tmp/x   # 짧은 점검
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
HOTEASIK = HERE.parent
for p in (HOTEASIK / "ml", HOTEASIK / "ml" / "evaluation"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gap_stats import METRICS, ap50, bootstrap_delta, cluster_of, group, permutation_p, rates, tp_flags, verdict  # noqa: E402

PRED_CONF = 0.001      # AP 용 (Ultralytics val 과 같음)
HIST_CONF = 0.25       # conf 분포는 런타임 임계값(detect_objects conf_threshold) 이상만
RIPE = 0
VERDICT_KO = {"different": "인식이 다르다", "practically_same": "실용상 같다", "inconclusive": "판단 보류 (샘플 부족)"}
METRIC_KO = {"miss_rate": "누락률", "false_harvest_rate": "오수확률"}


def _yolo_to_xyxy(rows: np.ndarray, W: int, H: int) -> np.ndarray:
    if len(rows) == 0:
        return np.zeros((0, 4))
    return np.stack([(rows[:, 1] - rows[:, 3] / 2) * W, (rows[:, 2] - rows[:, 4] / 2) * H,
                     (rows[:, 1] + rows[:, 3] / 2) * W, (rows[:, 2] + rows[:, 4] / 2) * H], 1)


def per_image(model, data_yaml: Path, split: str, imgsz: int, device: str, batch: int) -> dict[str, dict]:
    """stem → {image, W, H, gt: [[cls, x1, y1, x2, y2]], pred: [[cls, conf, x1, y1, x2, y2]] (conf ≥ 0.25),
    cm: 전체 3×3, cm_focus: 10~70 px 3×3, ripe_dets: [(conf, TP)], n_ripe_gt, confs: [conf ≥ 0.25]}."""
    from evaluate import CP3, FOCUS_BIN, match, size_bin
    from strawberry_common import image_size, list_images, read_yolo
    from ultralytics.data.utils import check_det_dataset, img2label_paths

    d = check_det_dataset(str(data_yaml))
    imgs = list_images(Path(d[split]))
    if not imgs:
        raise SystemExit(f"{data_yaml} {split} 이미지가 없음: {d[split]}")
    labels = img2label_paths([str(p) for p in imgs])
    out = {}
    for i in range(0, len(imgs), batch):
        chunk = imgs[i:i + batch]
        results = model.predict([str(p) for p in chunk], conf=PRED_CONF, imgsz=imgsz, device=device, verbose=False)
        for img, lab, r in zip(chunk, labels[i:i + batch], results):
            W, H = image_size(img)
            gt = np.array(read_yolo(Path(lab)), dtype=float).reshape(-1, 5)
            gt_xyxy, gt_cls = _yolo_to_xyxy(gt, W, H), gt[:, 0].astype(int)
            pr_xyxy = r.boxes.xyxy.cpu().numpy()
            pr_cls = r.boxes.cls.cpu().numpy().astype(int)
            pr_conf = r.boxes.conf.cpu().numpy()
            res = match(gt_xyxy, gt_cls, pr_xyxy, pr_cls, pr_conf, CP3, size_bin(gt_xyxy, W, H), size_bin(pr_xyxy, W, H))
            ripe_p = pr_cls == RIPE
            flags = tp_flags(gt_xyxy[gt_cls == RIPE], pr_xyxy[ripe_p], pr_conf[ripe_p])
            keep = pr_conf >= HIST_CONF
            out[img.stem] = {"image": str(img), "W": W, "H": H,
                             "gt": [[int(c), *map(float, b)] for c, b in zip(gt_cls, gt_xyxy)],
                             "pred": [[int(c), float(f), *map(float, b)]
                                      for c, f, b in zip(pr_cls[keep], pr_conf[keep], pr_xyxy[keep])],
                             "cm": sum(v[0] for v in res.values()), "cm_focus": res[FOCUS_BIN][0],
                             "ripe_dets": list(zip(pr_conf[ripe_p].tolist(), flags.tolist())),
                             "n_ripe_gt": int((gt_cls == RIPE).sum()),
                             "confs": pr_conf[pr_conf >= HIST_CONF].tolist()}
    return out


def domain_summary(per: dict[str, dict]) -> dict:
    cm = sum(v["cm"] for v in per.values())
    dets = [d for v in per.values() for d in v["ripe_dets"]]
    return {**rates(cm), "ripe_ap50": ap50(dets, sum(v["n_ripe_gt"] for v in per.values())),
            "n_images": len(per), "n_clusters": len({cluster_of(s) for s in per})}


def _clean(x):
    """json 용: nan → None, numpy → 파이썬 값."""
    if isinstance(x, dict):
        return {k: _clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_clean(v) for v in x]
    if isinstance(x, np.generic):
        x = x.item()
    if isinstance(x, float) and math.isnan(x):
        return None
    return x


def _f(x, nd=4) -> str:
    return "nan" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{nd}f}"


def report_text(s: dict) -> str:
    lines = [f"# 도메인 차이 검증 결과: **{VERDICT_KO[s['verdict']]}** (`{s['verdict']}`)", "",
             f"- 실사: 이미지 {s['real']['n_images']}장 / 묶음 {s['real']['n_clusters']}",
             f"- 시뮬: 이미지 {s['sim']['n_images']}장 / 모종 {s['sim']['n_clusters']}", "",
             "| 지표 | 실사 | 시뮬 | Δ (시뮬−실사) | 95% CI | 순열 p | nan 회차 |", "|---|---|---|---|---|---|---|"]
    for m in METRICS:
        c = s["ci"][m]
        lines.append(f"| {METRIC_KO[m]} | {_f(s['real'][m])} | {_f(s['sim'][m])} | {_f(c['delta'])} | "
                     f"[{_f(c['lo'])}, {_f(c['hi'])}] | {_f(s['p'][m], 3)} | {c['n_nan']} |")
    lines += [f"| ripe AP50 | {_f(s['real']['ripe_ap50'])} | {_f(s['sim']['ripe_ap50'])} | "
              f"{_f(-s['ap50_drop'])} | - | - | - |", "",
              "판정 규칙 (여유 0.10): 어느 지표든 CI 하한 > 0.10 이거나 ripe AP50 이 0.10 넘게 떨어지면 '다르다', "
              "모든 CI 상한 < 0.10 이고 AP50 하락 ≤ 0.10 이면 '실용상 같다', 그 밖은 '판단 보류'.", "",
              "## 10~70 px 딸기만 (점추정)", "", "| 지표 | 실사 | 시뮬 |", "|---|---|---|"]
    for m in METRICS:
        lines.append(f"| {METRIC_KO[m]} | {_f(s['focus_bin']['real'][m])} | {_f(s['focus_bin']['sim'][m])} |")
    lines += ["", f"설정: `{json.dumps(_clean(s['args']), ensure_ascii=False)}`", ""]
    return "\n".join(lines)


def write_outputs(out_dir: Path, summary: dict, rows: list[dict], conf_real: list, conf_sim: list) -> None:
    """summary.json, per_image.csv (domain, stem, cluster, 3×3 → a..i), report.md, conf_hist.png."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "summary.json").write_text(json.dumps(_clean(summary), ensure_ascii=False, indent=2))
    with open(out_dir / "per_image.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["domain", "stem", "cluster", *"abcdefghi"])
        for r in rows:
            w.writerow([r["domain"], r["stem"], r["cluster"], *np.asarray(r["cm"]).ravel().tolist()])
    (out_dir / "report.md").write_text(report_text(summary))
    fig, ax = plt.subplots(figsize=(6, 4))
    bins = np.linspace(HIST_CONF, 1.0, 31)
    for name, data in (("real", conf_real), ("sim", conf_sim)):
        if data:
            ax.hist(data, bins=bins, density=True, histtype="step", linewidth=1.5, label=f"{name} (n={len(data)})")
    ax.set_xlabel(f"prediction confidence (>= {HIST_CONF})")
    ax.set_ylabel("density")
    if conf_real or conf_sim:
        ax.legend()
    fig.tight_layout()
    fig.savefig(out_dir / "conf_hist.png", dpi=120)
    plt.close(fig)


PRED_KEYS = ("image", "W", "H", "gt", "pred")


def write_predictions(out_dir: Path, per: dict[str, dict[str, dict]]) -> None:
    """뷰어용 predictions.json: stem → {domain, image, W, H, gt, pred} (원본 픽셀 xyxy)."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    data = {stem: {"domain": dom, **{k: v[k] for k in PRED_KEYS}} for dom, p in per.items() for stem, v in p.items()}
    (out_dir / "predictions.json").write_text(json.dumps(_clean(data), ensure_ascii=False))


def main(a) -> None:
    from strawberry_common import DATASETS, METRICS as METRICS_DIR
    from ultralytics import YOLO

    real_data = Path(a.real_data or DATASETS / "s2.yaml")
    sim_data = Path(a.sim_data or DATASETS / "sim_gap" / "sim_gap.yaml")
    out = Path(a.out) if a.out else METRICS_DIR / "domain_gap" / datetime.now().strftime("%Y%m%d_%H%M")
    model = YOLO(str(a.weights))

    per = {"real": per_image(model, real_data, a.real_split, a.imgsz, a.device, a.batch),
           "sim": per_image(model, sim_data, a.sim_split, a.imgsz, a.device, a.batch)}
    grouped = {k: group({s: v["cm"] for s, v in p.items()}) for k, p in per.items()}
    ci = bootstrap_delta(grouped["sim"], grouped["real"], n_boot=a.n_boot, seed=a.seed)
    p = {m: permutation_p(grouped["sim"], grouped["real"], m, n_perm=a.n_boot, seed=a.seed) for m in METRICS}
    real_s, sim_s = domain_summary(per["real"]), domain_summary(per["sim"])
    drop = real_s["ripe_ap50"] - sim_s["ripe_ap50"]
    summary = {"real": real_s, "sim": sim_s, "ci": ci, "p": p, "ap50_drop": drop,
               "verdict": verdict(ci, drop if not math.isnan(drop) else 0.0),
               "focus_bin": {k: rates(sum(v["cm_focus"] for v in per[k].values())) for k in per},
               "args": {**vars(a), "real_data": str(real_data), "sim_data": str(sim_data), "out": str(out)}}
    rows = [{"domain": k, "stem": s, "cluster": cluster_of(s), "cm": v["cm"]} for k in per for s, v in per[k].items()]
    write_outputs(out, summary, rows, [c for v in per["real"].values() for c in v["confs"]],
                  [c for v in per["sim"].values() for c in v["confs"]])
    write_predictions(out, per)
    print(report_text(summary))
    print(f"결과 폴더: {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default=str(HOTEASIK / "models" / "best.pt"))
    ap.add_argument("--real-data", help="기본 $STRAWBERRY_ML_DATA/datasets/s2.yaml")
    ap.add_argument("--real-split", default="test", help="마지막 판정은 test, 점검은 val")
    ap.add_argument("--sim-data", help="기본 $STRAWBERRY_ML_DATA/datasets/sim_gap/sim_gap.yaml")
    ap.add_argument("--sim-split", default="test")
    ap.add_argument("--n-boot", type=int, default=2000, help="부트스트랩·순열 횟수")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default="0")
    ap.add_argument("--out", help="기본 $STRAWBERRY_ML_DATA/metrics/domain_gap/<YYYYMMDD_HHMM>")
    main(ap.parse_args())
