"""변환 결과 점검과 통계 (계획 4.2의 2~4번, 4.4).

데이터셋(datasets/src/<name>)마다:
  2. 무작위 50장에 박스를 그려 datasets/src/<name>/_check/ 에 저장 (눈으로 확인)
  3. 클래스별 박스 수, 박스 크기(px: 원본 해상도와 640 letterbox 기준) 분위수
  4. 클래스별 박스 안쪽(가운데 50%) 색: 빨간 픽셀 비율, 색조(원형 평균), 채도·명도 중앙값
     → 데이터셋마다 "ripe" 기준이 다른지 비교 (4.5 라벨 노이즈)

결과: metrics/data_stats.csv (+ 화면 표)
사용: python data/stats.py [luke strawdi ...] [--n-check 50] [--n-color 500]
"""
from __future__ import annotations

import argparse
import csv
import random
from collections import defaultdict

import cv2
import numpy as np

from strawberry_common import METRICS, NAMES_1CLS, NAMES_2CLS, SRC, image_size, read_meta, read_yolo

COLORS = {0: (0, 0, 255), 1: (0, 200, 0)}  # BGR: ripe 빨강, unripe 초록


def draw_check(name, metas, n, rng):
    out = SRC / name / "_check"
    out.mkdir(exist_ok=True)
    for m in rng.sample(metas, min(n, len(metas))):
        img = cv2.imread(m["orig"])
        H, W = img.shape[:2]
        for c, cx, cy, w, h in read_yolo(SRC / name / "labels" / f"{m['id']}.txt"):
            x1, y1, x2, y2 = int((cx - w / 2) * W), int((cy - h / 2) * H), int((cx + w / 2) * W), int((cy + h / 2) * H)
            cv2.rectangle(img, (x1, y1), (x2, y2), COLORS.get(c, (255, 0, 0)), max(1, W // 400))
        cv2.imwrite(str(out / f"{m['id']}.jpg"), img)
    print(f"[{name}] 확인용 이미지 {min(n, len(metas))}장 → {out}")


def color_feats(img_hsv, box):
    """가운데 50% 영역의 HSV 특징."""
    c, cx, cy, w, h = box
    H, W = img_hsv.shape[:2]
    x1, x2 = int((cx - w / 4) * W), int((cx + w / 4) * W)
    y1, y2 = int((cy - h / 4) * H), int((cy + h / 4) * H)
    roi = img_hsv[max(0, y1) : max(y1 + 1, y2), max(0, x1) : max(x1 + 1, x2)].reshape(-1, 3).astype(np.float32)
    if len(roi) == 0:
        return None
    hue, sat, val = roi[:, 0] * 2.0, roi[:, 1], roi[:, 2]  # OpenCV H는 0~180 → 도(°)
    red = ((hue < 20) | (hue > 340)) & (sat > 80) & (val > 50)
    ang = np.deg2rad(hue)
    mean_hue = np.rad2deg(np.arctan2(np.sin(ang).mean(), np.cos(ang).mean())) % 360
    return red.mean(), mean_hue, np.median(sat), np.median(val)


def main(a):
    names = a.datasets or sorted(p.name for p in SRC.iterdir() if (p / "meta.csv").exists())
    rng = random.Random(0)
    rows = []
    for name in names:
        metas = read_meta(name)
        draw_check(name, metas, a.n_check, rng)
        cls_names = NAMES_1CLS if name == "strawdi" else NAMES_2CLS
        sizes, colors, n_img_empty = defaultdict(list), defaultdict(list), 0
        color_budget = defaultdict(int)
        for m in rng.sample(metas, len(metas)):
            boxes = read_yolo(SRC / name / "labels" / f"{m['id']}.txt")
            if not boxes:
                n_img_empty += 1
                continue
            need_color = any(color_budget[b[0]] < a.n_color for b in boxes)
            img = cv2.imread(m["orig"]) if need_color else None
            if img is not None:
                H, W = img.shape[:2]
            else:
                W, H = image_size(m["orig"])
            r = 640 / max(W, H)  # 640 letterbox 축소 비율 (학습 입력 기준 크기)
            hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV) if img is not None else None
            for b in boxes:
                side = (b[3] * W * b[4] * H) ** 0.5
                sizes[b[0]].append((side, side * r))
                if hsv is not None and color_budget[b[0]] < a.n_color:
                    f = color_feats(hsv, b)
                    if f:
                        colors[b[0]].append(f)
                        color_budget[b[0]] += 1
        for c in sorted(sizes):
            s = np.array(sizes[c])
            col = np.array(colors[c]) if colors[c] else np.full((1, 4), np.nan)
            ang = np.deg2rad(col[:, 1])
            rows.append({
                "dataset": name, "class": cls_names.get(c, c), "boxes": len(s), "images_no_box": n_img_empty,
                "side_px_p10": round(np.percentile(s[:, 0], 10), 1), "side_px_p50": round(np.percentile(s[:, 0], 50), 1),
                "side_px_p90": round(np.percentile(s[:, 0], 90), 1),
                "side640_p10": round(np.percentile(s[:, 1], 10), 1), "side640_p50": round(np.percentile(s[:, 1], 50), 1),
                "side640_p90": round(np.percentile(s[:, 1], 90), 1),
                "red_ratio_mean": round(float(np.nanmean(col[:, 0])), 3),
                "hue_circ_mean_deg": round(float(np.rad2deg(np.arctan2(np.nanmean(np.sin(ang)), np.nanmean(np.cos(ang)))) % 360), 1),
                "sat_median": round(float(np.nanmedian(col[:, 2])), 1), "val_median": round(float(np.nanmedian(col[:, 3])), 1),
                "color_samples": len(colors[c]),
            })
    METRICS.mkdir(exist_ok=True)
    out = METRICS / "data_stats.csv"
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"\n{'dataset':<10}{'class':<11}{'boxes':>7}{'side640 p10/p50/p90':>22}{'red':>7}{'hue°':>7}{'S':>6}{'V':>6}")
    for r in rows:
        print(f"{r['dataset']:<10}{r['class']:<11}{r['boxes']:>7}"
              f"{r['side640_p10']:>8}/{r['side640_p50']}/{r['side640_p90']:<8}"
              f"{r['red_ratio_mean']:>7}{r['hue_circ_mean_deg']:>7}{r['sat_median']:>6}{r['val_median']:>6}")
    print(f"\n→ {out}\n참고: 우리 카메라(640, 약 90°)에서 0.3 m 딸기는 약 30~40 px (4.4)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("datasets", nargs="*")
    ap.add_argument("--n-check", type=int, default=50)
    ap.add_argument("--n-color", type=int, default=500, help="클래스당 색 통계 표본 박스 수")
    main(ap.parse_args())
