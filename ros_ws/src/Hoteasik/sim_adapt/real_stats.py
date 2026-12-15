"""YOLO pose 라벨 + 이미지 → 분포 특징 (실사 s2 train, 합성 데이터 모두 같은 함수로 잰다).

특징 (박스 1개당, count 만 이미지 1장당):
  box_side640  : sqrt(w·h) 를 640 레터박스 기준 px 로 (evaluate.py size_bin 과 같은 크기 정의)
  ripe         : 1 ripe / 0 unripe
  count        : 이미지당 딸기 수
  axis_deg     : 꼭지→끝점 화면 방향, 아래 = 0°, 오른쪽 = +90° (두 점 모두 보임 플래그 > 0 일 때만)
  hue/sat/val_<ripe|unripe> : 박스 가운데 50 % 영역의 HSV 중앙값.
               hue 는 빨강이 0/180 경계에서 끊기지 않게 (h + 90) % 180 으로 옮긴 값 (빨강 ≈ 90).
이 파일은 집계 통계만 낸다 — 합성 데이터에 실사 픽셀을 넣지 않기 위해서다.

사용 (ml .venv):
  python real_stats.py                                  # s2 train → $D/metrics/sim_adapt/real_stats.json
  python real_stats.py --data <합성 yaml> --split train --out synth_stats.json
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import numpy as np

FEATURES = ("box_side640", "ripe", "count", "axis_deg",
            "hue_ripe", "sat_ripe", "val_ripe", "hue_unripe", "sat_unripe", "val_unripe")
CALYX, TIP = 1, 2


def features_from_labels(rows, W: int, H: int) -> dict[str, list]:
    """한 이미지의 라벨 행들 (cls, cx, cy, w, h[, kx, ky, kv]×3) → 라벨만으로 되는 특징."""
    out = {"box_side640": [], "ripe": [], "count": [len(rows)], "axis_deg": []}
    scale = 640 / max(W, H)
    for r in rows:
        c, _, _, w, h = r[:5]
        out["box_side640"].append(math.sqrt(w * W * h * H) * scale)
        out["ripe"].append(1 if int(c) == 0 else 0)
        if len(r) >= 5 + 9:
            k = np.asarray(r[5:5 + 9], float).reshape(3, 3)
            if k[CALYX, 2] > 0 and k[TIP, 2] > 0:
                dx = (k[TIP, 0] - k[CALYX, 0]) * W
                dy = (k[TIP, 1] - k[CALYX, 1]) * H
                if dx or dy:
                    out["axis_deg"].append(math.degrees(math.atan2(dx, dy)))
    return out


def hsv_of_box(img_bgr: np.ndarray, xyxy) -> tuple[float, float, float]:
    """박스 가운데 50 % 영역의 HSV 중앙값 (OpenCV 범위: H 0~180, S·V 0~255)."""
    import cv2
    x1, y1, x2, y2 = xyxy
    cx, cy, hw, hh = (x1 + x2) / 2, (y1 + y2) / 2, (x2 - x1) / 4, (y2 - y1) / 4
    Hh, Ww = img_bgr.shape[:2]
    a, b = int(max(cx - hw, 0)), int(min(cx + hw, Ww))
    c, d = int(max(cy - hh, 0)), int(min(cy + hh, Hh))
    if b <= a or d <= c:
        return float("nan"), float("nan"), float("nan")
    hsv = cv2.cvtColor(img_bgr[c:d, a:b], cv2.COLOR_BGR2HSV).reshape(-1, 3)
    return tuple(float(v) for v in np.median(hsv, axis=0))


def merge(*dicts: dict) -> dict[str, list]:
    out = {k: [] for k in FEATURES}
    for d in dicts:
        for k in FEATURES:
            out[k] += list(d.get(k, []))
    return out


def collect(data_yaml: Path, split: str, max_images: int | None = None, seed: int = 0, with_color: bool = True) -> dict:
    """데이터 yaml 의 split 이미지·라벨 → 특징 목록 (max_images 면 무작위로 그만큼)."""
    import cv2
    from strawberry_common import image_size, list_images, read_yolo
    import yaml
    from ultralytics.data.utils import img2label_paths

    # check_det_dataset 은 train·val 이 모두 있어야 해서 쓰지 않는다 (합성 train 만 먼저 만든 경우도 재야 함)
    d = yaml.safe_load(Path(data_yaml).read_text())
    root = Path(d.get("path") or Path(data_yaml).parent)
    src = Path(d[split]) if Path(d[split]).is_absolute() else root / d[split]
    imgs = list_images(src) if src.is_dir() else [Path(p.strip()) for p in src.read_text().splitlines() if p.strip()]
    if max_images and len(imgs) > max_images:
        rng = np.random.default_rng(seed)
        imgs = [imgs[i] for i in sorted(rng.choice(len(imgs), max_images, replace=False))]
    acc = []
    for img, lab in zip(imgs, img2label_paths([str(p) for p in imgs])):
        W, H = image_size(img)
        rows = read_yolo(Path(lab), with_kpt=True)
        f = features_from_labels(rows, W, H)
        if with_color and rows:
            bgr = cv2.imread(str(img))
            for r in rows:
                c, cx, cy, w, h = r[:5]
                hh, ss, vv = hsv_of_box(bgr, ((cx - w / 2) * W, (cy - h / 2) * H, (cx + w / 2) * W, (cy + h / 2) * H))
                if math.isnan(hh):
                    continue
                tag = "ripe" if int(c) == 0 else "unripe"
                f.setdefault(f"hue_{tag}", []).append((hh + 90) % 180)
                f.setdefault(f"sat_{tag}", []).append(ss)
                f.setdefault(f"val_{tag}", []).append(vv)
        acc.append(f)
    out = merge(*acc)
    out["_n_images"] = len(imgs)
    return out


def summary(feats: dict) -> dict:
    """특징마다 n, 평균, 표준편차, 5/50/95 백분위."""
    s = {}
    for k in FEATURES:
        v = np.asarray(feats.get(k, []), float)
        s[k] = ({"n": int(len(v)), "mean": float(v.mean()), "std": float(v.std()),
                 "p5": float(np.percentile(v, 5)), "p50": float(np.percentile(v, 50)), "p95": float(np.percentile(v, 95))}
                if len(v) else {"n": 0})
    return s


def main(a) -> None:
    from strawberry_common import DATASETS, METRICS
    data = Path(a.data or DATASETS / "s2.yaml")
    out = Path(a.out or METRICS / "sim_adapt" / "real_stats.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    feats = collect(data, a.split, a.max_images, a.seed)
    out.write_text(json.dumps({"data": str(data), "split": a.split, "n_images": feats.pop("_n_images"),
                               "summary": summary(feats), "values": feats}, ensure_ascii=False))
    for k, v in summary(feats).items():
        print(f"{k:12s} " + (f"n {v['n']:5d}  p5 {v['p5']:7.2f}  p50 {v['p50']:7.2f}  p95 {v['p95']:7.2f}" if v["n"] else "n 0"))
    print(f"저장: {out}")


if __name__ == "__main__":
    import sys
    ml = Path(__file__).resolve().parents[1] / "ml"
    sys.path.insert(0, str(ml))
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", help="기본 $STRAWBERRY_ML_DATA/datasets/s2.yaml")
    ap.add_argument("--split", default="train")
    ap.add_argument("--max-images", type=int, default=None)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", help="기본 $STRAWBERRY_ML_DATA/metrics/sim_adapt/real_stats.json")
    main(ap.parse_args())
