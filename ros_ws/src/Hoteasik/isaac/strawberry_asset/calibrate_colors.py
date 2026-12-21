"""s2 사진에서 익은/덜 익은 딸기 평균 색을 뽑아 팔레트와 비교한다 (시스템 python3, numpy + Pillow).

bbox 가운데 50% (가로·세로 각각 절반) 만 써서 배경이 섞이지 않게 한다.
사진 조명이 섞인 값이므로 팔레트를 자동으로 덮어쓰지 않고 비교용으로만 출력한다.

실행: python3 calibrate_colors.py [--data ~/strawberry_ml/datasets/s2] [--split train] [--limit 2000]
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
from PIL import Image

CLASS_NAMES = {0: "ripe", 1: "unripe"}  # datasets/s2.yaml
IMAGE_EXTS = (".png", ".jpg", ".jpeg")


def center_crop_mean(img: np.ndarray, box: tuple) -> np.ndarray:
    """YOLO 정규화 bbox (cx, cy, w, h) 의 가운데 50% 영역 평균 sRGB."""
    H, W = img.shape[:2]
    cx, cy, w, h = box
    x0, x1 = int(round((cx - w / 4) * W)), int(round((cx + w / 4) * W))
    y0, y1 = int(round((cy - h / 4) * H)), int(round((cy + h / 4) * H))
    crop = img[max(0, y0):min(H, y1), max(0, x0):min(W, x1), :3]
    return crop.reshape(-1, 3).mean(axis=0)


def class_means(pairs) -> dict:
    """(이미지 경로, 라벨 경로) 목록 → {클래스: {'srgb': 평균, 'linear': 평균, 'n': 개수}}."""
    acc: dict[int, list] = {}
    for img_path, lbl_path in pairs:
        img = None
        for line in Path(lbl_path).read_text().splitlines():
            f = line.split()
            if len(f) < 5:
                continue
            if img is None:
                img = np.asarray(Image.open(img_path).convert("RGB"))
            acc.setdefault(int(f[0]), []).append(center_crop_mean(img, tuple(map(float, f[1:5]))))
    out = {}
    for c, vals in acc.items():
        srgb = np.mean(vals, axis=0)
        out[c] = dict(srgb=srgb, linear=(srgb / 255.0) ** 2.2, n=len(vals))
    return out


def _pairs(data: Path, split: str, limit: int):
    img_dir, lbl_dir = data / "images" / split, data / "labels" / split
    imgs = sorted(p for p in img_dir.iterdir() if p.suffix.lower() in IMAGE_EXTS)[:limit]
    return [(p, lbl_dir / (p.stem + ".txt")) for p in imgs if (lbl_dir / (p.stem + ".txt")).exists()]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", type=Path, default=Path.home() / "strawberry_ml" / "datasets" / "s2")
    ap.add_argument("--split", default="train")
    ap.add_argument("--limit", type=int, default=2000)
    args = ap.parse_args()

    from berry_shape import DEEP_RED, GREEN, LIGHT_RED, WHITE

    means = class_means(_pairs(args.data, args.split, args.limit))
    for c, m in sorted(means.items()):
        print(f"{CLASS_NAMES.get(c, c)} (n={m['n']}): sRGB {np.round(m['srgb']).astype(int)}  "
              f"linear {np.round(m['linear'], 3)}")
    print("팔레트 (linear):")
    for name, v in (("DEEP_RED", DEEP_RED), ("LIGHT_RED", LIGHT_RED), ("WHITE", WHITE), ("GREEN", GREEN)):
        print(f"  {name:9s} {np.round(v, 3)}  (sRGB {np.round(v ** (1 / 2.2) * 255).astype(int)})")


if __name__ == "__main__":
    main()
