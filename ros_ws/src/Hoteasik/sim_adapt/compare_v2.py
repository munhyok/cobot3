"""학습 v2 도메인 차이: 같은 모델 · 같은 수확 모드로 실사 vs 운용 시뮬을 재고 Δ(시뮬 − 실사)와 95% CI 로 판정한다.

domain_gap/compare.py 의 v2 사본 (v1 파일은 그대로). 차이점:
- 아무 가중치(v1 ripe/unripe · v2 7단계)나 받는다. 종류는 클래스 이름으로 자동 판별 (stages.model_kind).
- --mode domestic|export: 정답 · 예측 클래스를 "대상 0 / 비대상 1" 로 바꾼 뒤 compare.py 와 같은 3×3 매칭
  (evaluate.match, conf 0.5, IoU 0.5) · 묶음 부트스트랩 CI · 순열 p · 판정 (gap_stats, 수정 없이 사용).
  누락률 = 대상 딸기 중 대상으로 못 잡은 비율, 오절단률 = 대상으로 잡은 것 중 비대상 딸기 (= v1 오수확률 식).
- ripe AP50 은 재지 않는다 (판정은 누락률 · 오절단률 CI 로만).
- v2 모델이면 도메인별 7×7 단계 혼동 (+배경 · 놓침) 을 stage_confusion.json 에.

출력 (<out>): summary.json · per_image.csv · predictions.json · report.md · conf_hist.png · stage_confusion.json
  → gap_viewer_v2.py 로 본다.

사용 (ml .venv: source ../ml/env.sh):
  python compare_v2.py --mode domestic        # 기본 가중치 ~/strawberry_ml/models/v2/best.pt (고른 모델을 cp 로 복사)
  python compare_v2.py --weights ~/strawberry_ml/runs/train/v2_C1_seed0/weights/best.pt --mode domestic
  python compare_v2.py --weights … --mode export --n-boot 100 --out /tmp/x     # 짧은 점검
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
HOTEASIK = HERE.parent
for p in (HOTEASIK / "ripeness_v2", HOTEASIK / "domain_gap", HOTEASIK / "ml", HOTEASIK / "ml" / "evaluation"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from gap_stats import METRICS, bootstrap_delta, cluster_of, group, permutation_p, rates, verdict  # noqa: E402
from select_v2 import _arrays, stage_confusion  # noqa: E402
from stages import CLASS_NAMES, MODES, model_kind, target_map  # noqa: E402

DATA_ROOT = Path(os.environ.get("STRAWBERRY_ML_DATA", Path.home() / "strawberry_ml")).expanduser()
DEFAULT_WEIGHTS = DATA_ROOT / "models" / "v2" / "best.pt"  # 고른 v2 모델을 사용자가 복사해 두는 곳
HIST_CONF = 0.25
MODE_KO = {"domestic": "내수", "export": "수출"}
METRIC_KO = {"miss_rate": "누락률", "false_harvest_rate": "오절단률"}
VERDICT_KO = {"different": "인식이 다르다", "practically_same": "실용상 같다", "inconclusive": "판단 보류 (샘플 부족)"}


def image_cm(v: dict, tmap_gt: dict, tmap_pred: dict, focus: bool = False) -> np.ndarray:
    """이미지 1장 → 대상/비대상/배경 3×3 (행 정답, 열 예측). focus 면 10~70 px 구간만."""
    from evaluate import CP3, FOCUS_BIN, match, size_bin
    gc, gb, pc, pf, pb = _arrays(v)
    g2 = np.array([tmap_gt[int(c)] for c in gc], int)
    p2 = np.array([tmap_pred[int(c)] for c in pc], int)
    res = match(gb, g2, pb, p2, pf, CP3, size_bin(gb, v["W"], v["H"]), size_bin(pb, v["W"], v["H"]))
    return np.asarray(res[FOCUS_BIN][0] if focus else sum(x[0] for x in res.values()))


def result_name(weights: Path) -> str:
    """결과 폴더 이름: runs/train/<이름>/weights/best.pt → <이름>, <폴더>/best.pt → <폴더>, 그 밖은 파일 이름."""
    weights = Path(weights)
    if weights.parent.name == "weights":
        return weights.parents[1].name
    return weights.parent.name if weights.stem == "best" else weights.stem


def summarize(per: dict[str, dict], kind: str, mode: str, n_boot: int, seed: int) -> dict:
    """per = {"real": {stem: 이미지}, "sim": {…}} → compare.py 와 같은 summary + per_image cm + stage_confusion.
    정답은 항상 v2 7단계 (시험셋), 예측은 모델 종류에 따라 바꾼다."""
    tg, tp = target_map("v2", mode), target_map(kind, mode)
    cms = {d: {s: image_cm(v, tg, tp) for s, v in p.items()} for d, p in per.items()}
    grouped = {d: group(c) for d, c in cms.items()}
    ci = bootstrap_delta(grouped["sim"], grouped["real"], n_boot=n_boot, seed=seed)
    pv = {m: permutation_p(grouped["sim"], grouped["real"], m, n_perm=n_boot, seed=seed) for m in METRICS}

    def dom(d):
        return {**rates(sum(cms[d].values()) if cms[d] else np.zeros((3, 3), int)), "ripe_ap50": None,
                "n_images": len(per[d]), "n_clusters": len({cluster_of(s) for s in per[d]})}

    focus = {d: rates(sum((image_cm(v, tg, tp, focus=True) for v in p.values()), np.zeros((3, 3), int)))
             for d, p in per.items()}
    return {"real": dom("real"), "sim": dom("sim"), "ci": ci, "p": pv, "ap50_drop": None,
            "verdict": verdict(ci, 0.0), "focus_bin": focus,
            "per_image": cms,
            "stage_confusion": {d: stage_confusion(p).tolist() for d, p in per.items()} if kind == "v2" else {}}


def _clean(x):
    if isinstance(x, dict):
        return {k: _clean(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_clean(v) for v in x]
    if isinstance(x, np.ndarray):
        return _clean(x.tolist())
    if isinstance(x, np.generic):
        x = x.item()
    if isinstance(x, float) and math.isnan(x):
        return None
    return x


def _f(x, nd=4) -> str:
    return "nan" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{nd}f}"


def report_text(s: dict) -> str:
    m = s.get("model", {})
    mode = m.get("mode", "")
    tgt = "{" + ", ".join(CLASS_NAMES[k] for k in MODES[mode]) + "}" if mode in MODES else "?"
    lines = [f"# 도메인 차이 (v2) 결과: **{VERDICT_KO[s['verdict']]}** (`{s['verdict']}`)", "",
             f"- 모델: {m.get('name')} ({m.get('kind')}) `{m.get('weights')}`",
             f"- 수확 모드: {MODE_KO.get(mode, mode)} — 대상 {tgt}" + (" (v1 모델: ripe → 대상)" if m.get("kind") == "v1" else ""),
             f"- 실사: 이미지 {s['real']['n_images']}장 / 묶음 {s['real']['n_clusters']}",
             f"- 시뮬: 이미지 {s['sim']['n_images']}장 / 모종 {s['sim']['n_clusters']}", "",
             "| 지표 | 실사 | 시뮬 | Δ (시뮬−실사) | 95% CI | 순열 p | nan 회차 |", "|---|---|---|---|---|---|---|"]
    for k in METRICS:
        c = s["ci"][k]
        lines.append(f"| {METRIC_KO[k]} | {_f(s['real'][k])} | {_f(s['sim'][k])} | {_f(c['delta'])} | "
                     f"[{_f(c['lo'])}, {_f(c['hi'])}] | {_f(s['p'][k], 3)} | {c['n_nan']} |")
    lines += ["", "판정 규칙 (여유 0.10): 어느 지표든 CI 하한 > 0.10 이면 '다르다', 모든 CI 상한 < 0.10 이면 '실용상 같다', "
              "그 밖은 '판단 보류'. (AP50 은 재지 않음)", "",
              "## 10~70 px 딸기만 (점추정)", "", "| 지표 | 실사 | 시뮬 |", "|---|---|---|"]
    for k in METRICS:
        lines.append(f"| {METRIC_KO[k]} | {_f(s['focus_bin']['real'][k])} | {_f(s['focus_bin']['sim'][k])} |")
    if s.get("args"):
        lines += ["", f"설정: `{json.dumps(_clean(s['args']), ensure_ascii=False)}`"]
    return "\n".join(lines) + "\n"


def write_all(out_dir: Path, s: dict, per: dict[str, dict]) -> None:
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    summary = {k: v for k, v in s.items() if k not in ("per_image", "stage_confusion")}
    (out / "summary.json").write_text(json.dumps(_clean(summary), ensure_ascii=False, indent=2))
    (out / "stage_confusion.json").write_text(json.dumps(_clean(s["stage_confusion"])))
    with open(out / "per_image.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["domain", "stem", "cluster", *"abcdefghi"])
        for d, cms in s["per_image"].items():
            for stem, cm in cms.items():
                w.writerow([d, stem, cluster_of(stem), *np.asarray(cm).ravel().tolist()])
    preds = {stem: {"domain": d, **{k: v[k] for k in ("image", "W", "H", "gt", "pred")}}
             for d, p in per.items() for stem, v in p.items()}
    (out / "predictions.json").write_text(json.dumps(_clean(preds), ensure_ascii=False))
    (out / "report.md").write_text(report_text(s))
    _conf_hist(out / "conf_hist.png", {d: [x[1] for v in p.values() for x in v["pred"] if x[1] >= HIST_CONF]
                                       for d, p in per.items()})


def _conf_hist(path: Path, confs: dict[str, list]) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(6, 4))
    bins = np.linspace(HIST_CONF, 1.0, 31)
    for name, data in confs.items():
        if data:
            ax.hist(data, bins=bins, density=True, histtype="step", linewidth=1.5, label=f"{name} (n={len(data)})")
    ax.set_xlabel(f"prediction confidence (>= {HIST_CONF})")
    ax.set_ylabel("density")
    if any(confs.values()):
        ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=120)
    plt.close(fig)


def main(a) -> None:
    from select_v2 import collect
    from strawberry_common import DATASETS, METRICS as METRICS_DIR, list_images
    from ultralytics import YOLO
    from ultralytics.data.utils import check_det_dataset

    weights = Path(a.weights).expanduser()
    if not weights.exists():
        raise SystemExit(f"가중치 없음: {weights} (고른 모델을 cp 로 복사했는지 확인)")
    model = YOLO(str(weights))
    kind = model_kind(model.names)
    name = a.name or result_name(weights)
    tests = {"real": (Path(a.real_data or DATASETS / "s2_v2" / "s2_v2.yaml"), a.real_split),
             "sim": (Path(a.sim_data or DATASETS / "sim_synth_v2" / "sim_greenhouse_kpt.yaml"), a.sim_split)}
    per = {}
    for d, (y, split) in tests.items():
        imgs = list_images(Path(check_det_dataset(str(y))[split]))
        if not imgs:
            raise SystemExit(f"{y} {split} 이미지가 없음")
        per[d] = collect(model, imgs, a.batch, a.imgsz, a.device)
    out = Path(a.out) if a.out else METRICS_DIR / "domain_gap_v2" / f"{name}_{a.mode}_{datetime.now():%Y%m%d_%H%M}"
    s = summarize(per, kind, a.mode, a.n_boot, a.seed)
    s["model"] = {"name": name, "kind": kind, "mode": a.mode, "weights": str(weights)}
    s["args"] = {**vars(a), "real_data": str(tests["real"][0]), "sim_data": str(tests["sim"][0]), "out": str(out)}
    write_all(out, s, per)
    print(report_text(s))
    print(f"결과 폴더: {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default=str(DEFAULT_WEIGHTS), help=f"v1 · v2 아무 가중치 (기본 {DEFAULT_WEIGHTS})")
    ap.add_argument("--mode", required=True, choices=list(MODES))
    ap.add_argument("--name", help="결과 이름 (기본: runs/train/<이름>/weights/best.pt → <이름>, models/v2/best.pt → v2)")
    ap.add_argument("--real-data", help="기본 datasets/s2_v2/s2_v2.yaml")
    ap.add_argument("--real-split", default="test")
    ap.add_argument("--sim-data", help="기본 datasets/sim_synth_v2/sim_greenhouse_kpt.yaml")
    ap.add_argument("--sim-split", default="test")
    ap.add_argument("--n-boot", type=int, default=2000)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default="0")
    ap.add_argument("--out", help="기본 metrics/domain_gap_v2/<이름>_<모드>_<YYYYMMDD_HHMM>")
    main(ap.parse_args())
