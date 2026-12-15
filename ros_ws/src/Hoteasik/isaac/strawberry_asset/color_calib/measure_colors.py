"""렌더된 후보 딸기 색 측정 (ml .venv: ml/data/stats.color_feats 사용).

render_berry_colors.py 출력(images/*.png, boxes/*.json, meta.json) → measurements.csv
  열: cand, ripeness, ripe, red, hue_signed, sat, val, lin_r, lin_g, lin_b, light, stem
가림 > max_occ 이거나 짧은 변 < min_px 인 박스는 뺀다. 측정이 0개인 후보는 경고.

사용: python color_calib/measure_colors.py --render <렌더 폴더> [--out <렌더 폴더>/measurements.csv] [--region outline]
  --region box (기본): 박스 가운데 50 % (class_check boxes.csv 목표와 같은 영역).
  --region outline: seg/ (render_berry_colors.py --save-seg) 의 딸기 윤곽 전체 (berry_real 실측 목표와 같은 영역).
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
MAX_OCC = 0.3
MIN_PX = 8


def box_rows(boxes, W: int, H: int, max_occ: float = MAX_OCC, min_px: int = MIN_PX) -> list:
    """[cand, x1, y1, x2, y2, occ] → [(cand, (0, cx, cy, w, h) 정규화)] — color_feats 입력 형식."""
    out = []
    for cand, x1, y1, x2, y2, occ in boxes:
        if occ > max_occ or min(x2 - x1, y2 - y1) < min_px:
            continue
        out.append((int(cand), (0, (x1 + x2) / 2 / W, (y1 + y2) / 2 / H, (x2 - x1) / W, (y2 - y1) / H)))
    return out


def center_linear_median(img_bgr: np.ndarray, xyxy) -> np.ndarray:
    """박스 가운데 50 % 의 linear RGB 중앙값."""
    from calib_math import srgb_to_linear
    x1, y1, x2, y2 = xyxy
    cx, cy, hw, hh = (x1 + x2) / 2, (y1 + y2) / 2, (x2 - x1) / 4, (y2 - y1) / 4
    roi = img_bgr[int(max(cy - hh, 0)):int(cy + hh) or 1, int(max(cx - hw, 0)):int(cx + hw) or 1]
    rgb = roi.reshape(-1, 3)[:, ::-1].astype(float) / 255.0
    return np.median(srgb_to_linear(rgb), axis=0)


MIN_AXIS_PX = 30  # berry_real 실측 색 목표와 같은 조건 (outline.reject_reason 의 축 길이 하한)


def seg_rows(entries: dict, max_occ: float = MAX_OCC, min_axis_px: float = MIN_AXIS_PX) -> list:
    """seg/<stem>.json {n: {cand, occlusion, calyx_uv, tip_uv}} → [(n, cand)].
    가림 ≤ max_occ (가림 미상은 0 으로 본다), 꼭지–끝점 축 ≥ min_axis_px (작은 마스크는 가장자리 픽셀이 채도·명도를 낮춘다),
    화면에 잘리지 않음 (실사 목표는 온전한 윤곽만; 가림 비율은 화면 밖 잘림을 세지 않는다)."""
    out = []
    for n, e in sorted(entries.items(), key=lambda kv: int(kv[0])):
        occ = e.get("occlusion")
        axis = float(np.linalg.norm(np.subtract(e["tip_uv"], e["calyx_uv"]))) if "tip_uv" in e else float("inf")
        if (0.0 if occ is None else float(occ)) <= max_occ and axis >= min_axis_px and not e.get("touches_border", False):
            out.append((int(n), int(e["cand"])))
    return out


def mask_linear_median(img_bgr: np.ndarray, mask: np.ndarray) -> np.ndarray:
    from calib_math import srgb_to_linear
    rgb = img_bgr[mask][:, ::-1].astype(float) / 255.0
    return np.median(srgb_to_linear(rgb), axis=0)


def _outline_rows(render: Path, cands: list, max_occ: float):
    """(cand, (red, hue_signed, sat, val), lin, light, stem) — 윤곽 전체 색 (berry_real.color_profile)."""
    import cv2
    from berry_real.color_profile import pixel_color_feats  # ml .venv: ~/strawberry_ml 이 경로에 있음
    for sj in sorted((render / "seg").glob("*.json")):
        img = cv2.imread(str(render / "images" / f"{sj.stem}.png"))
        index = cv2.imread(str(sj.with_suffix(".png")), cv2.IMREAD_UNCHANGED)
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        light = json.loads((render / "boxes" / f"{sj.stem}.json").read_text())["light"]
        for n, cand in seg_rows(json.loads(sj.read_text()), max_occ):
            m = index == n
            f = pixel_color_feats(hsv[m])
            if f is not None:
                yield cand, f, mask_linear_median(img, m), light, sj.stem


def main(a) -> None:
    import cv2
    sys.path.insert(0, str(HERE))
    ml = HERE.parents[2] / "ml"
    sys.path[:0] = [str(ml / "data"), str(ml)]
    from calib_math import signed_hue
    from stats import color_feats

    render = Path(a.render)
    meta = json.loads((render / "meta.json").read_text())
    cands = meta["candidates"]
    out = Path(a.out or render / "measurements.csv")
    counts = [0] * len(cands)
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["cand", "ripeness", "ripe", "red", "hue_signed", "sat", "val", "lin_r", "lin_g", "lin_b", "light", "stem"])
        if a.region == "outline":
            for cand, (red, hue, sat, val), lin, light, stem in _outline_rows(render, cands, a.max_occ):
                c = cands[cand]
                w.writerow([cand, c["ripeness"], int(c["ripe"]), f"{red:.4f}", f"{hue:.3f}", f"{sat:.1f}", f"{val:.1f}",
                            *[f"{v:.5f}" for v in lin], light, stem])
                counts[cand] += 1
        for bj in ([] if a.region == "outline" else sorted((render / "boxes").glob("*.json"))):
            info = json.loads(bj.read_text())
            img = cv2.imread(str(render / "images" / f"{bj.stem}.png"))
            H, W = img.shape[:2]
            hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
            for cand, box in box_rows(info["boxes"], W, H, a.max_occ, a.min_px):
                feats = color_feats(hsv, box)
                if feats is None:
                    continue
                red, hue, sat, val = feats
                _, cx, cy, bw, bh = box
                lin = center_linear_median(img, ((cx - bw / 2) * W, (cy - bh / 2) * H, (cx + bw / 2) * W, (cy + bh / 2) * H))
                c = cands[cand]
                w.writerow([cand, c["ripeness"], int(c["ripe"]), f"{red:.4f}", f"{float(signed_hue(hue)):.3f}",
                            f"{sat:.1f}", f"{val:.1f}", *[f"{v:.5f}" for v in lin], info["light"], bj.stem])
                counts[cand] += 1
    missing = [cands[i]["file"] for i, n in enumerate(counts) if n == 0]
    if missing:
        print(f"경고: 측정 0개 후보 {len(missing)}개: {missing[:5]}")
    print(f"측정 {sum(counts)}개 (후보 {len(cands)}개, 후보당 중앙값 {int(np.median(counts))}) → {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--render", required=True)
    ap.add_argument("--out")
    ap.add_argument("--max-occ", type=float, default=MAX_OCC)
    ap.add_argument("--min-px", type=int, default=MIN_PX)
    ap.add_argument("--region", choices=("box", "outline"), default="box")
    main(ap.parse_args())
