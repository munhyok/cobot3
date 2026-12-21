"""학습된 모델 평가 (계획 6.1, 6.2, 6.4, 6.8).

1) 표준 지표: Ultralytics val (conf 기본 0.001) → mAP@0.5, mAP@0.5:0.95, 클래스별 AP
2) 로봇 기준 지표: 예측(conf ≥ 0.3)을 정답과 IoU ≥ 0.5로 1:1 매칭 (conf 높은 순, 클래스 무관 — Ultralytics
   혼동 행렬과 같은 방식). conf 임계값마다(0.3~0.7) 3×3 혼동 행렬을 다시 계산한다.
     행렬 (6.2.1): 행 = 정답 [ripe, unripe, 배경], 열 = 예측 [ripe, unripe, 배경]
       오수확률   = d / (a + d + g)   (예측 ripe 중 정답 unripe)
       배경→ripe  = g / (a + d + g)   (예측 ripe 중 딸기 아님)
       누락률     = (b + c) / (a + b + c)
     박스 중심 오차: 매칭된 쌍의 중심 거리 (px, 원본 해상도 / 정답 박스 sqrt(w·h)로 나눈 값)
     ※ 기준은 CP3와 같은 conf ≥ 0.5 (Ultralytics는 conf > 0.5)
   크기 구간별 (4.4, 평가를 목적에 맞추기): 박스 크기 = 640 레터박스 기준 sqrt(w·h) (data/stats.py의 side640).
     <10px / 10~70px / >70px. 10~70px = D455(640, 약 90°)로 0.15~1.0 m에서 보이는 딸기 크기.
     매칭된 쌍·놓친 정답은 정답 박스 크기로, 짝 없는 예측(배경 행)은 예측 박스 크기로 구간을 정한다.
3) metrics/results.csv에 6.8 양식으로 한 줄 추가, 상세는 metrics/eval/<이름>/robot_metrics.json

사용:
  python evaluation/evaluate.py --weights runs/train/E0_S2_seed0/weights/best.pt
  python evaluation/evaluate.py --weights ... --data datasets/test_cross.yaml   # 교차 데이터 (6.4)
"""
from __future__ import annotations

import argparse
import csv
import json
import re
from pathlib import Path

import numpy as np
from ultralytics import YOLO
from ultralytics.data.utils import check_det_dataset, img2label_paths

from kpt_metrics import pair_errors, summarize
from strawberry_common import DATASETS, METRICS, NKPT, image_size, list_images, read_yolo

CONFS = [0.3, 0.4, 0.5, 0.6, 0.7]
CP3 = 0.5
IOU = 0.5
RIPE, UNRIPE, BG = 0, 1, 2
SIZE_BINS = [("lt10", 0.0, 10.0), ("10to70", 10.0, 70.0), ("gt70", 70.0, float("inf"))]  # side640 px
FOCUS_BIN = "10to70"
# 데이터셋별로 나눠 볼 것 (results.csv 열이 고정되도록 목록을 고정). 이미지 id 접두어 = 데이터셋 (build_splits.py)
DS_COLS = ("imanlab", "luke")


def size_bin(xyxy: np.ndarray, W: int, H: int) -> list[str]:
    """원본 픽셀 xyxy → 640 레터박스 기준 sqrt(w·h)의 구간 이름."""
    side = np.sqrt(np.clip(xyxy[:, 2] - xyxy[:, 0], 0, None) * np.clip(xyxy[:, 3] - xyxy[:, 1], 0, None)) * 640 / max(W, H)
    return [next(n for n, lo, hi in SIZE_BINS if lo <= s < hi) for s in side]


def predict_chunks(model, paths: list[Path], a):
    """경로 리스트를 통째로 넘기면 Ultralytics가 전체를 한 배치로 돌려 OOM → --batch 개씩 나눠 추론."""
    for i in range(0, len(paths), a.batch):
        yield from model.predict([str(p) for p in paths[i:i + a.batch]], conf=min(CONFS), imgsz=a.imgsz,
                                 device=a.device, verbose=False)


def box_iou(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    if len(a) == 0 or len(b) == 0:
        return np.zeros((len(a), len(b)))
    lt = np.maximum(a[:, None, :2], b[None, :, :2])
    rb = np.minimum(a[:, None, 2:], b[None, :, 2:])
    inter = np.clip(rb - lt, 0, None).prod(2)
    area = lambda x: (x[:, 2] - x[:, 0]) * (x[:, 3] - x[:, 1])
    return inter / (area(a)[:, None] + area(b)[None, :] - inter + 1e-9)


def match(gt_xyxy, gt_cls, pr_xyxy, pr_cls, pr_conf, conf_thr, gt_bin, pr_bin):
    """→ 크기 구간별 {구간: (3×3 행렬, 중심 오차 목록 [(px, 정규화)], 매칭 쌍 [(정답 i, 예측 j)])}
    예측 j는 conf로 거르기 전의 원래 인덱스."""
    out = {n: (np.zeros((3, 3), dtype=int), [], []) for n, _, _ in SIZE_BINS}
    keep = pr_conf >= conf_thr
    orig_idx = np.nonzero(keep)[0]
    pr_xyxy, pr_cls, pr_conf = pr_xyxy[keep], pr_cls[keep], pr_conf[keep]
    pr_bin = [b for b, k in zip(pr_bin, keep) if k]
    order = np.argsort(-pr_conf)
    iou = box_iou(gt_xyxy, pr_xyxy)
    gt_used, pr_used, errs = set(), set(), []
    for j in order:
        if len(gt_xyxy) == 0:
            break
        cand = [(iou[i, j], i) for i in range(len(gt_xyxy)) if i not in gt_used and iou[i, j] >= IOU]
        if not cand:
            continue
        _, i = max(cand)
        gt_used.add(i)
        pr_used.add(j)
        cm, errs, pairs = out[gt_bin[i]]
        pairs.append((int(i), int(orig_idx[j])))
        cm[gt_cls[i], pr_cls[j]] += 1
        g, p = gt_xyxy[i], pr_xyxy[j]
        d = np.hypot((g[0] + g[2] - p[0] - p[2]) / 2, (g[1] + g[3] - p[1] - p[3]) / 2)
        errs.append((d, d / np.sqrt((g[2] - g[0]) * (g[3] - g[1]))))
    for i in range(len(gt_xyxy)):
        if i not in gt_used:
            out[gt_bin[i]][0][gt_cls[i], BG] += 1
    for j in range(len(pr_xyxy)):
        if j not in pr_used:
            out[pr_bin[j]][0][BG, pr_cls[j]] += 1
    return out


def robot_metrics(cm):
    a, b, c = cm[RIPE]
    d, e, f = cm[UNRIPE]
    g, h, _ = cm[BG]
    pred_ripe = a + d + g
    return {
        "false_harvest_rate": d / pred_ripe if pred_ripe else float("nan"),      # 오수확률
        "bg_as_ripe_rate": g / pred_ripe if pred_ripe else float("nan"),
        "miss_rate": (b + c) / (a + b + c) if (a + b + c) else float("nan"),     # 수확 누락률
        "matrix_rows_gt_cols_pred": cm.tolist(),
    }


def dataset_of(img) -> str:
    """이미지 경로 → 데이터셋 이름 (id가 '<데이터셋>_<번호>')."""
    return Path(img).stem.split("_")[0]


def by_dataset_columns(cms: dict) -> dict:
    """{데이터셋: conf 0.5 전체 구간 3×3 행렬} → results.csv 열 (DS_COLS 순서, 없는 데이터셋은 nan)."""
    out = {}
    for d in DS_COLS:
        r = robot_metrics(cms[d]) if d in cms else {}
        out[f"false_harvest_rate_{d}"] = r.get("false_harvest_rate", float("nan"))
        out[f"miss_rate_{d}"] = r.get("miss_rate", float("nan"))
    return out


def pose_eval_data(data: Path) -> Path | None:
    """Pose mAP를 잴 데이터: build_splits.py가 만든 <이름>_kpt.yaml (키포인트 정답 있는 imanlab만). 없으면 None."""
    p = Path(data).with_name(Path(data).stem + "_kpt.yaml")
    return p if p.exists() else None


def main(a):
    weights = Path(a.weights).resolve()
    data = Path(a.data).resolve()
    run = a.name or (weights.parents[1].name if weights.parent.name == "weights" else weights.stem)
    tag = f"{run}__{data.stem}_{a.split}"
    metrics_dir = Path(a.metrics_dir) if a.metrics_dir else METRICS
    out_dir = metrics_dir / "eval" / tag
    out_dir.mkdir(parents=True, exist_ok=True)
    model = YOLO(str(weights))

    # 1) 표준 지표
    m = model.val(data=str(data), split=a.split, imgsz=a.imgsz, batch=a.batch, device=a.device, plots=True,
                  project=str(metrics_dir / "eval"), name=tag, exist_ok=True, verbose=False)
    names = m.names
    ap50 = {names[int(c)]: float(m.box.ap50[i]) for i, c in enumerate(m.ap_class_index)}
    std = {"mAP50": float(m.box.map50), "mAP50_95": float(m.box.map), "ap50_per_class": ap50}
    kpt_data = pose_eval_data(data) if model.task == "pose" else None
    if kpt_data:  # 박스 mAP는 위 전체 데이터, Pose mAP는 키포인트 정답 있는 이미지만 (설계 5.4)
        mk = model.val(data=str(kpt_data), split=a.split, imgsz=a.imgsz, batch=a.batch, device=a.device, plots=False,
                       project=str(metrics_dir / "eval"), name=tag + "_kpt", exist_ok=True, verbose=False)
        std.update(pose_mAP50=float(mk.pose.map50), pose_mAP50_95=float(mk.pose.map), pose_data=str(kpt_data))

    # 2) 로봇 기준 지표 (2클래스 데이터에서만)
    robot = {}
    if set(names.values()) >= {"ripe", "unripe"}:
        d = check_det_dataset(str(data))
        imgs = list_images(Path(d[a.split])) if Path(d[a.split]).is_dir() else []
        if not imgs:
            raise SystemExit(f"{a.split} 이미지 목록을 못 만듦: {d[a.split]}")
        labels = img2label_paths([str(p) for p in imgs])
        bins = ["all"] + [n for n, _, _ in SIZE_BINS]
        per_conf = {t: {b: [np.zeros((3, 3), dtype=int), []] for b in bins} for t in CONFS}
        n_gt_bin = {n: 0 for n, _, _ in SIZE_BINS}
        use_kpt = model.task == "pose" and "kpt_shape" in d
        ds_cm = {}  # 데이터셋별 conf 0.5 혼동 행렬 (전체 크기)
        kpt_errs = []  # conf 0.5(CP3), 전체 구간의 매칭 쌍 키포인트 오차 (설계 5.4)
        for img, lab, r in zip(imgs, labels, predict_chunks(model, imgs, a)):
            W, H = image_size(img)
            gt_full = np.array(read_yolo(Path(lab), with_kpt=use_kpt), dtype=float).reshape(-1, 5 + 3 * NKPT * use_kpt)
            gt = gt_full[:, :5]
            gt_xyxy = np.stack([(gt[:, 1] - gt[:, 3] / 2) * W, (gt[:, 2] - gt[:, 4] / 2) * H,
                                (gt[:, 1] + gt[:, 3] / 2) * W, (gt[:, 2] + gt[:, 4] / 2) * H], 1) if len(gt) else np.zeros((0, 4))
            bx = r.boxes
            pr_xyxy = bx.xyxy.cpu().numpy()
            gt_bin, pr_bin = size_bin(gt_xyxy, W, H), size_bin(pr_xyxy, W, H)
            for b in gt_bin:
                n_gt_bin[b] += 1
            for t in CONFS:
                res_b = match(gt_xyxy, gt[:, 0].astype(int), pr_xyxy, bx.cls.cpu().numpy().astype(int),
                              bx.conf.cpu().numpy(), t, gt_bin, pr_bin)
                for b, (cm, errs, pairs) in res_b.items():
                    for k in (b, "all"):
                        per_conf[t][k][0] += cm
                        per_conf[t][k][1] += errs
                    if t == CP3:
                        ds = dataset_of(img)
                        ds_cm[ds] = ds_cm.get(ds, np.zeros((3, 3), dtype=int)) + cm
                    if use_kpt and t == CP3:
                        pr_k = r.keypoints.data.cpu().numpy()  # (n, 3, 3) x, y, conf — 좌표만 씀
                        for i, j in pairs:
                            gk = gt_full[i, 5:].reshape(NKPT, 3) * [W, H, 1]
                            pk = pr_k[j].copy()
                            pk[:, 2] = 2  # 예측 신뢰도는 쓰지 않음 (설계 결정)
                            bc = np.array([(pr_xyxy[j, 0] + pr_xyxy[j, 2]) / 2, (pr_xyxy[j, 1] + pr_xyxy[j, 3]) / 2])
                            kpt_errs.append(pair_errors(gk, pk, bc))
        for t, by_bin in per_conf.items():
            robot[str(t)] = {}
            for b, (cm, errs) in by_bin.items():
                e = np.array(errs).reshape(-1, 2)
                robot[str(t)][b] = {**robot_metrics(cm), "matched": len(e),
                                    "center_err_px_median": float(np.median(e[:, 0])) if len(e) else float("nan"),
                                    "center_err_norm_median": float(np.median(e[:, 1])) if len(e) else float("nan")}
        robot["gt_boxes_per_size_bin"] = n_gt_bin
        robot["by_dataset_conf0.5"] = {d: robot_metrics(cm) for d, cm in sorted(ds_cm.items())}
        if use_kpt:
            robot["keypoints_conf0.5"] = summarize(kpt_errs)
    (out_dir / "robot_metrics.json").write_text(json.dumps({"weights": str(weights), "data": str(data), "split": a.split,
                                                            "standard": std, "robot_by_conf": robot}, indent=2))

    # 3) 6.8 결과 표
    me, ms = re.match(r"(E\d)", run), re.search(r"seed(\d+)", run)
    exp, seed = (me.group(1) if me else run), (ms.group(1) if ms else "")
    r5 = robot.get(str(CP3), {}).get("all", {})
    f5 = robot.get(str(CP3), {}).get(FOCUS_BIN, {})
    row = {"run": run, "exp": exp, "seed": seed, "data": data.stem, "split": a.split,
           "mAP50": round(std["mAP50"], 4), "mAP50_95": round(std["mAP50_95"], 4),
           "ripe_AP50": round(ap50.get("ripe", float("nan")), 4),
           "false_harvest_rate": round(r5.get("false_harvest_rate", float("nan")), 4),
           "miss_rate": round(r5.get("miss_rate", float("nan")), 4),
           "center_err_px": round(r5.get("center_err_px_median", float("nan")), 2),
           "false_harvest_rate_10to70": round(f5.get("false_harvest_rate", float("nan")), 4),
           "miss_rate_10to70": round(f5.get("miss_rate", float("nan")), 4),
           "center_err_px_10to70": round(f5.get("center_err_px_median", float("nan")), 2),
           "n_gt_10to70": robot.get("gt_boxes_per_size_bin", {}).get(FOCUS_BIN, "")}
    for k, v in by_dataset_columns({d: np.array(r["matrix_rows_gt_cols_pred"])
                                    for d, r in robot.get("by_dataset_conf0.5", {}).items()}).items():
        row[k] = round(v, 4)
    kp = robot.get("keypoints_conf0.5", {})
    row.update({"pose_mAP50": round(std.get("pose_mAP50", float("nan")), 4),
                "pose_mAP50_95": round(std.get("pose_mAP50_95", float("nan")), 4)})
    for k in ("pck01_calyx", "pck01_tip", "nme_calyx", "nme_tip", "axis_err_deg", "grasp2d_nerr", "grasp2d_boxcenter_nerr"):
        row[k] = round(kp.get(k, float("nan")), 4)
    row["n_kpt"] = kp.get("n_kpt", "")
    res = metrics_dir / "results.csv"
    new = not res.exists()
    if not new:
        with open(res, newline="") as f:
            header = next(csv.reader(f), [])
        if header != list(row):
            raise SystemExit(f"{res}의 열이 지금 양식과 다름 (크기 구간·키포인트·데이터셋별 열 추가 전 파일). 옮기거나 지우고 다시 실행")
    with open(res, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)

    print(f"\n[{tag}] mAP@0.5 {std['mAP50']:.4f}  mAP@0.5:0.95 {std['mAP50_95']:.4f}  클래스별 AP50 {ap50}")
    if robot:
        print(f"정답 박스 수 (크기 구간, 640 기준): {robot['gt_boxes_per_size_bin']}")
        for b in ["all"] + [n for n, _, _ in SIZE_BINS]:
            print(f"\n[{b}]\n{'conf':>5}{'오수확률':>10}{'배경→ripe':>11}{'누락률':>9}{'중심오차px':>11}")
            for t in CONFS:
                r = robot[str(t)][b]
                print(f"{t:>5}{r['false_harvest_rate']:>10.3f}{r['bg_as_ripe_rate']:>11.3f}{r['miss_rate']:>9.3f}"
                      f"{r['center_err_px_median']:>11.2f}")
            print(f"혼동 행렬 (conf 0.5, 행=정답 ripe/unripe/배경, 열=예측): {robot[str(CP3)][b]['matrix_rows_gt_cols_pred']}")
    if robot.get("by_dataset_conf0.5"):
        print("\n데이터셋별 (conf 0.5, 전체 크기)")
        for d, r in robot["by_dataset_conf0.5"].items():
            print(f"  {d:<9} 오수확률 {r['false_harvest_rate']:.3f}  배경→ripe {r['bg_as_ripe_rate']:.3f}  "
                  f"누락률 {r['miss_rate']:.3f}  혼동 행렬 {r['matrix_rows_gt_cols_pred']}")
    if "keypoints_conf0.5" in robot:
        kp = robot["keypoints_conf0.5"]
        print(f"\n키포인트 (conf 0.5, 정답 있는 딸기 {kp['n_kpt']}개, 열매 길이로 정규화): "
              f"PCK@0.1 꼭지 {kp['pck01_calyx']:.3f} 끝점 {kp['pck01_tip']:.3f} / NME 꼭지 {kp['nme_calyx']:.3f} "
              f"끝점 {kp['nme_tip']:.3f} / 축 각도 {kp['axis_err_deg']:.2f}° / 2D 파지점 {kp['grasp2d_nerr']:.3f} "
              f"(박스 중심 방식 {kp['grasp2d_boxcenter_nerr']:.3f})")
        if "pose_mAP50" in std:
            print(f"Pose mAP@0.5 {std['pose_mAP50']:.4f}  mAP@0.5:0.95 {std['pose_mAP50_95']:.4f} ({Path(std['pose_data']).name})")
    print(f"→ {res}, {out_dir}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--weights", required=True)
    ap.add_argument("--data", default=str(DATASETS / "s2.yaml"))
    ap.add_argument("--split", default="test", help="test는 마지막 판정에만 (4.3). 튜닝은 val")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default="0")
    ap.add_argument("--name", help="결과 이름 (기본: runs/train/<이름>)")
    ap.add_argument("--metrics-dir", help="결과 폴더 (기본 metrics/)")
    main(ap.parse_args())
