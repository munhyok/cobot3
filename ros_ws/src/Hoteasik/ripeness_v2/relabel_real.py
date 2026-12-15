"""실사 s2 imanlab 라벨을 착색 7단계로 다시 붙여 s2_v2 를 만든다 (ml .venv).

- 주석(…_keypoint.json annotations) 마다 윤곽(segmentation 최대 다각형) → 착색 (stages.coloring_from_pixels:
  꼭지 · 끝 키포인트가 보이면 꼭지→끝 10칸 평균, 아니면 윤곽 전체 비율) → 단계 (stages.real_stage_of: c80 은 c90 으로 합침).
- s2 라벨 행은 convert_one_imanlab 이 annotations 순서로 만든 것이라, 첫 칸(클래스)만 바꾸고 박스 · 키포인트는 그대로 둔다.
- 주석 수 ≠ 라벨 행 수, 또는 윤곽이 없는 주석이 있는 이미지는 뺀다 (보고서에 이유별 개수).
- luke 등 imanlab 이 아닌 이미지는 윤곽이 없어 v2 에 넣지 않는다.

출력 (<out>, 기본 ~/strawberry_ml/datasets/s2_v2):
  images/<split>/*.png (s2 이미지 심볼릭 링크), labels/<split>/*.txt, s2_v2.yaml, colorings.csv, report.md,
  check/class_<이름>.jpg (클래스별 train 딸기 무작위 24개, 숫자 = 착색, 뒤 a = 면적 계산)

사용: python relabel_real.py
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from collections import Counter
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
for p in (HERE, HERE.parent / "ml", Path.home() / "strawberry_ml"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from stages import CLASS_NAMES, REAL_MERGE, coloring_from_pixels, names_yaml, real_stage_of, stage_of  # noqa: E402

SPLITS = ("train", "val", "test")
MIN_TRAIN = 30
SHEET_MAX = 24


def ann_json_for(orig: Path, img_root: Path, ann_root: Path) -> Path:
    rel = Path(orig).relative_to(img_root)
    name = rel.name
    if not name.endswith("_rgb.png"):
        raise ValueError(f"imanlab rgb 이미지가 아님: {orig}")
    return ann_root / rel.parent / (name[: -len("_rgb.png")] + "_keypoint.json")


def relabel_lines(lines: list[str], classes: list[int]) -> list[str]:
    if len(lines) != len(classes):
        raise ValueError(f"라벨 행 {len(lines)}개 ≠ 클래스 {len(classes)}개")
    out = []
    for ln, c in zip(lines, classes):
        head, sep, rest = ln.partition(" ")
        out.append(f"{int(c)}{sep}{rest}")
    return out


def _calyx_tip(an: dict):
    """주석 keypoints (5, 3) 의 꼭지(1) · 끝(2) 이 둘 다 보이고 3 px 넘게 떨어져 있으면 (꼭지, 끝), 아니면 None."""
    k = np.asarray(an.get("keypoints", []) or [], float)
    if k.size < 9:
        return None
    k = k.reshape(-1, 3)
    if (k[1:3, 2] < 2).any() or np.linalg.norm(k[2, :2] - k[1, :2]) <= 3:
        return None
    return k[1, :2], k[2, :2]


def berry_colorings(img_bgr: np.ndarray, annotations: list[dict]) -> list[tuple[float, str] | None]:
    """주석마다 (착색, "axis" | "area") 또는 None (윤곽 없음 · 픽셀 없음)."""
    import cv2
    from berry_real.outline import _largest_polygon
    hsv = cv2.cvtColor(img_bgr, cv2.COLOR_BGR2HSV)
    out = []
    for an in annotations:
        poly = _largest_polygon(an.get("segmentation", []) or [])
        if len(poly) < 3:
            out.append(None)
            continue
        m = np.zeros(img_bgr.shape[:2], np.uint8)
        cv2.fillPoly(m, [np.round(np.asarray(poly, float)).astype(np.int32)], 1)
        ys, xs = np.nonzero(m)
        t = None
        ct = _calyx_tip(an)
        if ct is not None:
            calyx, tip = ct
            ax = tip - calyx
            t = ((np.c_[xs, ys] - calyx) @ ax) / float(ax @ ax)
        c, how = coloring_from_pixels(hsv[ys, xs], t)
        out.append(None if c is None else (c, how))
    return out


def _sheet(items: list[tuple], out: Path, seed: int = 0) -> int:
    """items = [(이미지 경로, 라벨 행, 착색, 방식)] → 무작위 SHEET_MAX 개를 착색 순으로 잘라 2×12 격자."""
    import cv2
    if not items:
        return 0
    rng = np.random.default_rng(seed)
    pick = sorted([items[int(i)] for i in rng.choice(len(items), min(SHEET_MAX, len(items)), replace=False)],
                  key=lambda it: it[2])
    tiles = []
    for img_path, line, col, how in pick:
        img = cv2.imread(str(img_path))
        H, W = img.shape[:2]
        _, cx, cy, w, h = map(float, line.split()[:5])
        x1, y1 = max(0, int((cx - w / 2) * W)), max(0, int((cy - h / 2) * H))
        x2, y2 = min(W, int((cx + w / 2) * W) + 1), min(H, int((cy + h / 2) * H) + 1)
        t = cv2.resize(img[y1:y2, x1:x2], (120, 120))
        txt = f"{col:.2f}" + ("a" if how == "area" else "")
        cv2.putText(t, txt, (3, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 2)
        cv2.putText(t, txt, (3, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        tiles.append(t)
    while len(tiles) % 12:
        tiles.append(np.zeros_like(tiles[0]))
    rows = [np.hstack(tiles[i:i + 12]) for i in range(0, len(tiles), 12)]
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), np.vstack(rows))
    return len(pick)


def main(a) -> None:
    import cv2
    from strawberry_common import DATASETS, RAW
    s2 = DATASETS / "s2"
    out = Path(a.out or DATASETS / "s2_v2").expanduser()
    img_root = Path(a.img_root or RAW / "imanlab" / "strawberry_dataset2022")
    ann_root = Path(a.ann_root or RAW / "imanlab" / "repo" / "annotations" / "dyson_annotations")
    orig = {r["id"]: Path(r["orig"]) for r in csv.DictReader(open(DATASETS / "src" / "imanlab" / "meta.csv"))}

    skipped, counts, raw, moves, hows = Counter(), {s: Counter() for s in SPLITS}, Counter(), Counter(), Counter()
    sheet_items, records = {}, []
    for split in SPLITS:
        (out / "images" / split).mkdir(parents=True, exist_ok=True)
        (out / "labels" / split).mkdir(parents=True, exist_ok=True)
        for img in sorted((s2 / "images" / split).glob("imanlab_*")):
            lab = s2 / "labels" / split / (img.stem + ".txt")
            lines = [ln for ln in lab.read_text().splitlines() if ln.strip()] if lab.exists() else []
            if img.stem not in orig:
                skipped["meta 에 없음"] += 1
                continue
            jp = ann_json_for(orig[img.stem], img_root, ann_root)
            if not jp.exists():
                skipped["주석 JSON 없음"] += 1
                continue
            anns = json.loads(jp.read_text())["annotations"]
            if len(anns) != len(lines):
                skipped["주석 수 ≠ 라벨 행 수"] += 1
                continue
            res = berry_colorings(cv2.imread(str(img)), anns)
            if any(c is None for c in res):
                skipped["윤곽 없는 주석"] += 1
                continue
            cols = [c for c, _ in res]
            new = real_stage_of(np.array(cols)).tolist()
            (out / "labels" / split / lab.name).write_text("\n".join(relabel_lines(lines, new)) + "\n")
            link = out / "images" / split / img.name
            if link.is_symlink() or link.exists():
                link.unlink()
            os.symlink(img.resolve(), link)
            for k, (ln, (c, how), n) in enumerate(zip(lines, res, new)):
                old = int(ln.split()[0])
                counts[split][n] += 1
                raw[int(stage_of(c))] += 1
                moves[(old, n)] += 1
                hows[how] += 1
                records.append((img.stem, split, k, c, how, old, n))
                if split == "train":
                    sheet_items.setdefault(n, []).append((img, ln, c, how))

    with open(out / "colorings.csv", "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["id", "split", "row", "coloring", "how", "old_cls", "new_cls"])
        w.writerows([(i, s, k, f"{c:.4f}", h, o, n) for i, s, k, c, h, o, n in records])
    (out / "s2_v2.yaml").write_text(
        f"# relabel_real.py: imanlab 만, 착색 7단계 (stages.py, 실사 c80 → c90)\npath: {out}\ntrain: images/train\nval: images/val\n"
        "test: images/test\nkpt_shape: [3, 3]\nflip_idx: [0, 1, 2]\n" + names_yaml())
    n_sheet = {CLASS_NAMES[k]: _sheet(v, out / "check" / f"class_{CLASS_NAMES[k]}.jpg") for k, v in sorted(sheet_items.items())}
    nc = len(CLASS_NAMES)
    merged = {CLASS_NAMES[k] for k in REAL_MERGE}
    lines = ["# 실사 v2 라벨 (착색 7단계, 사진 기준)", "",
             "실사는 80 % 와 90 % 를 못 가른다 → " + ", ".join(f"{CLASS_NAMES[a]} → {CLASS_NAMES[b]}" for a, b in REAL_MERGE.items())
             + " (합친 클래스는 0개).", "",
             "| 단계 | " + " | ".join(SPLITS) + " | 합치기 전 (전체) |", "|---|" + "---|" * (len(SPLITS) + 1)]
    for k, n in enumerate(CLASS_NAMES):
        lines.append(f"| {k} {n} | " + " | ".join(str(counts[s][k]) for s in SPLITS) + f" | {raw[k]} |")
    lines += ["", "v1 → v2 클래스 이동 (모든 split)", "", "| v1 \\ v2 | " + " | ".join(CLASS_NAMES) + " |",
              "|---|" + "---|" * nc]
    for o, on in ((0, "ripe"), (1, "unripe")):
        lines.append(f"| {on} | " + " | ".join(str(moves[(o, n)]) for n in range(nc)) + " |")
    lines += ["", "착색 계산: " + ", ".join(f"{k} {v}" for k, v in hows.items()) + " (axis = 꼭지→끝 10칸, area = 윤곽 전체)",
              "뺀 이미지: " + (", ".join(f"{k} {v}" for k, v in skipped.items()) or "없음"),
              "확인 사진 (train 무작위): " + ", ".join(f"{n} {c}개" for n, c in n_sheet.items())]
    warn = [f"경고: {CLASS_NAMES[k]} train {counts['train'][k]}개 (< {MIN_TRAIN})" for k in range(nc)
            if counts["train"][k] < MIN_TRAIN and CLASS_NAMES[k] not in merged]
    text = "\n".join(lines + ([""] + warn if warn else [])) + "\n"
    (out / "report.md").write_text(text)
    print(text)
    print(f"저장: {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out")
    ap.add_argument("--img-root")
    ap.add_argument("--ann-root")
    main(ap.parse_args())
