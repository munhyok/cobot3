"""ripe/unripe 의미가 데이터셋마다 같은지 확인 (계획 4.1, 4.5의 2번 라벨 노이즈).

2클래스 데이터셋(datasets/src/<name>, strawdi 제외)의 모든 박스에 대해:
  1) 색 특징: 박스 가운데 50%의 빨간 픽셀 비율, 색조 원형 평균, 채도·명도 중앙값 (data/stats.py와 같은 계산)
  2) 경계 사례 시트  boundary_<name>.jpg
       위: unripe 중 가장 빨간 K개   아래: ripe 중 가장 덜 빨간 K개
       → 데이터셋마다 "어디부터 ripe인가"를 눈으로 비교. 반숙이 어느 쪽에 들어갔는지 보인다.
  3) 분포 시트  spread_<name>_<class>.jpg : 빨강 비율 순으로 고르게 뽑은 박스 (낮음 → 높음)
  4) 히스토그램  hist.png : 데이터셋 × 클래스별 빨강 비율·색조 분포
  5) 경계값 비교 (화면 + thresholds.csv)
       데이터셋마다 빨강 비율 하나로 ripe/unripe를 가장 잘 가르는 경계값(균형 정확도 최대)을 찾고,
       그 경계값을 다른 데이터셋에 적용했을 때의 균형 정확도를 표로 낸다.
       경계값이 크게 다르거나 남의 경계값에서 정확도가 크게 떨어지면 "ripe" 기준이 다를 가능성이 있다.
       ⚠ 조명·카메라 차이도 색에 섞여 있으므로 숫자만으로 단정하지 말고 2)의 시트와 함께 본다.

결과: metrics/class_check/ (boxes.csv, thresholds.csv, *.jpg, hist.png)
사용: python data/class_check.py [luke imanlab ...] [--k 30]
"""
from __future__ import annotations

import argparse
import csv

import cv2
import numpy as np

from stats import color_feats
from strawberry_common import METRICS, NAMES_2CLS, SRC, read_meta, read_yolo

OUT = METRICS / "class_check"
TILE = 112  # 시트 한 칸 크기 (px)


def crop_tile(img, box, text):
    """박스 + 여백 10%를 잘라 TILE×TILE에 비율 유지로 넣고, 아래에 글자를 쓴다."""
    _, cx, cy, w, h = box
    H, W = img.shape[:2]
    x1, x2 = int((cx - w * 0.6) * W), int((cx + w * 0.6) * W)
    y1, y2 = int((cy - h * 0.6) * H), int((cy + h * 0.6) * H)
    c = img[max(0, y1) : max(y1 + 1, y2), max(0, x1) : max(x1 + 1, x2)]
    tile = np.full((TILE, TILE, 3), 40, np.uint8)
    if c.size:
        s = (TILE - 16) / max(c.shape[:2])
        c = cv2.resize(c, (max(1, int(c.shape[1] * s)), max(1, int(c.shape[0] * s))))
        oy, ox = (TILE - 16 - c.shape[0]) // 2, (TILE - c.shape[1]) // 2
        tile[oy : oy + c.shape[0], ox : ox + c.shape[1]] = c
    cv2.putText(tile, text, (3, TILE - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1, cv2.LINE_AA)
    return tile


def sheet(rows, title, cols=10):
    """rows = [(img_path, box, text)] → 제목 줄 + 격자 이미지."""
    tiles, cache = [], {}
    for path, box, text in rows:
        if path not in cache:
            cache.clear()
            cache[path] = cv2.imread(path)
        tiles.append(crop_tile(cache[path], box, text))
    while len(tiles) % cols:
        tiles.append(np.full((TILE, TILE, 3), 40, np.uint8))
    grid = np.vstack([np.hstack(tiles[i : i + cols]) for i in range(0, len(tiles), cols)]) if tiles else \
        np.full((TILE, TILE * cols, 3), 40, np.uint8)
    head = np.full((28, grid.shape[1], 3), 255, np.uint8)
    cv2.putText(head, title, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1, cv2.LINE_AA)
    return np.vstack([head, grid])


def best_threshold(red_ripe, red_unripe):
    """빨강 비율 t 이상이면 ripe로 볼 때 균형 정확도가 최대인 t."""
    cand = np.unique(np.concatenate([red_ripe, red_unripe]))
    best = (0.0, 0.5)
    for t in cand:
        bacc = ((red_ripe >= t).mean() + (red_unripe < t).mean()) / 2
        if bacc > best[0]:
            best = (bacc, float(t))
    return best[1], best[0]


def bal_acc(red_ripe, red_unripe, t):
    return ((red_ripe >= t).mean() + (red_unripe < t).mean()) / 2


def main(a):
    names = a.datasets or sorted(p.name for p in SRC.iterdir() if (p / "meta.csv").exists() and p.name != "strawdi")
    OUT.mkdir(parents=True, exist_ok=True)
    boxes = []  # dict: dataset, id, cls, red, hue, sat, val, side640, path, box
    for name in names:
        for m in read_meta(name):
            labels = read_yolo(SRC / name / "labels" / f"{m['id']}.txt")
            if not labels:
                continue
            img = cv2.imread(m["orig"])
            if img is None:
                raise SystemExit(f"이미지를 못 읽음: {m['orig']}")
            H, W = img.shape[:2]
            hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
            for b in labels:
                f = color_feats(hsv, b)
                if f is None:
                    continue
                boxes.append({"dataset": name, "id": m["id"], "cls": NAMES_2CLS[b[0]], "red": float(f[0]),
                              "hue": float(f[1]), "sat": float(f[2]), "val": float(f[3]),
                              "side640": (b[3] * W * b[4] * H) ** 0.5 * 640 / max(W, H), "path": m["orig"], "box": b})
        print(f"[{name}] 박스 {sum(x['dataset'] == name for x in boxes)}개")

    with open(OUT / "boxes.csv", "w", newline="") as f:
        keys = ["dataset", "id", "cls", "red", "hue", "sat", "val", "side640"]
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows({k: (round(x[k], 4) if isinstance(x[k], float) else x[k]) for k in keys} for x in boxes)

    # 2) 경계 사례, 3) 분포 시트
    for name in names:
        rp = sorted((x for x in boxes if x["dataset"] == name and x["cls"] == "ripe"), key=lambda x: x["red"])
        ur = sorted((x for x in boxes if x["dataset"] == name and x["cls"] == "unripe"), key=lambda x: -x["red"])
        lab = lambda x: (x["path"], x["box"], f"{x['red']:.2f} {x['hue']:.0f}d")
        top = sheet([lab(x) for x in ur[: a.k]], f"{name}: UNRIPE, most red first  (text = red ratio, hue deg)")
        bot = sheet([lab(x) for x in rp[: a.k]], f"{name}: RIPE, least red first")
        cv2.imwrite(str(OUT / f"boundary_{name}.jpg"), np.vstack([top, bot]), [cv2.IMWRITE_JPEG_QUALITY, 90])
        for cls, xs in (("ripe", rp), ("unripe", sorted(ur, key=lambda x: x["red"]))):
            if xs:
                idx = np.unique(np.linspace(0, len(xs) - 1, min(a.k * 2, len(xs))).astype(int))
                img = sheet([lab(xs[i]) for i in idx], f"{name}: {cls.upper()}, red ratio low -> high (evenly spaced)")
                cv2.imwrite(str(OUT / f"spread_{name}_{cls}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 90])

    # 4) 히스토그램
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(1, 2, figsize=(12, 4))
    for name in names:
        for cls, ls in (("ripe", "-"), ("unripe", "--")):
            xs = [x for x in boxes if x["dataset"] == name and x["cls"] == cls]
            if not xs:
                continue
            axes[0].hist([x["red"] for x in xs], bins=40, range=(0, 1), density=True, histtype="step", ls=ls,
                         label=f"{name} {cls} (n={len(xs)})")
            hue = [((x["hue"] + 180) % 360) - 180 for x in xs]  # 빨강(0°) 주변이 끊기지 않게 -180~180
            axes[1].hist(hue, bins=60, range=(-60, 120), density=True, histtype="step", ls=ls, label=f"{name} {cls}")
    axes[0].set(title="red pixel ratio (box center 50%)", xlabel="ratio", ylabel="density")
    axes[1].set(title="mean hue", xlabel="deg (0 = red, 60 = yellow)")
    axes[0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "hist.png", dpi=120)

    # 5) 경계값 비교
    reds = {n: ({c: np.array([x["red"] for x in boxes if x["dataset"] == n and x["cls"] == c]) for c in ("ripe", "unripe")})
            for n in names}
    valid = [n for n in names if len(reds[n]["ripe"]) and len(reds[n]["unripe"])]
    th = {n: best_threshold(reds[n]["ripe"], reds[n]["unripe"]) for n in valid}
    rows = []
    print(f"\n빨강 비율 경계값 (이 값 이상이면 ripe) — 행: 경계값을 정한 데이터셋, 열: 적용한 데이터셋의 균형 정확도")
    print(f"{'':<10}{'경계값':>8}" + "".join(f"{n:>10}" for n in valid))
    for n in valid:
        t, _ = th[n]
        accs = {m: bal_acc(reds[m]["ripe"], reds[m]["unripe"], t) for m in valid}
        print(f"{n:<10}{t:>8.3f}" + "".join(f"{accs[m]:>10.3f}" for m in valid))
        rows.append({"threshold_from": n, "threshold": round(t, 4), **{f"bal_acc_on_{m}": round(accs[m], 4) for m in valid}})
    if rows:
        with open(OUT / "thresholds.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    print(f"\n→ {OUT}  (boundary_*.jpg를 먼저 보고, hist.png · thresholds.csv로 확인)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("datasets", nargs="*", help="기본: strawdi를 뺀 변환된 데이터셋 전부")
    ap.add_argument("--k", type=int, default=30, help="경계 시트에 클래스당 넣을 박스 수")
    main(ap.parse_args())
