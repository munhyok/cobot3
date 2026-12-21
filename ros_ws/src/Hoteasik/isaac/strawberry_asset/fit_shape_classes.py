"""딸기 모양 분류 그림(8종)에서 윤곽 폭을 재서 모양 프로파일 표(shape_classes.json)를 만든다.

기준 그림: 8가지 모양 oblate, globose, globose conic, conic, long conic, necked, long wedge, short wedge
    - 그림 출처: The FruitGuys, "A Berry by Any Other Name" (https://fruitguys.com/blog/a-berry-by-any-other-name/)
    - 같은 8분류: "Postharvest Quality Management of Strawberries", IntechOpen (https://www.intechopen.com/chapters/66681) Fig. 3,
      PMC7772123 (딸기 형질 descriptor, "Anonymous 2000"), US PP29965 ('Vaulter') 과실 모양 항목
그림 파일은 저작권 때문에 저장소에 넣지 않는다. 잰 수치만 shape_classes.json 에 저장한다.

측정 방법
    - 빨간 픽셀 = 딸기 몸체, 초록 픽셀 = 꽃받침.
    - 몸체 윗끝(t=0)은 꽃받침 초록 폭이 가장 넓은 행으로 둔다 (꽃받침이 윗부분을 가림).
    - 보이는 행마다 반폭을 재고 (long conic 은 왼쪽 아래가 아이콘에 가려 오른쪽 반폭만),
      그림 속 씨 점 때문에 생기는 들쭉날쭉함은 가우시안(σ=3행)으로 다듬는다.
    - 꽃받침 잎이 몸체 옆선에 닿아 있는 행(가장자리 바깥 3픽셀 안에 초록)까지는 폭이 믿을 수 없으므로 버리고,
      맨 위에서 최대 반폭의 75% (necked 50%) 보다 좁은 행도 잎 사이로 보이는 일부라 버린다.
      그 위 구간(t=0 ~ 처음 쓰는 행)은 그 행의 폭까지 1/4 타원으로 둥글게 채운다 (가정).
    - 결과: t = 0..1 에서 101점의 반경/최대반경, aspect = 길이 / 최대 지름.

실행: python3 fit_shape_classes.py <그림.png> [--out shape_classes.json] [--preview 미리보기.png]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw
from scipy import ndimage as ndi

ORDER = ["oblate", "globose", "globose_conic", "conic", "long_conic", "necked", "long_wedge", "short_wedge"]
RIGHT_HALF_ONLY = {"long_conic"}
# 윗부분에서 이 비율(최대 반폭 대비)보다 좁은 행은 꽃받침 잎 사이로 보이는 일부라 버린다.
# necked 는 꽃받침 아래 잘록한 목이 그 분류의 특징이고 그림의 잎이 작아서 더 낮게 둔다.
TOP_MIN_WIDTH = 0.75
TOP_MIN_WIDTH_BY_CLASS = {"necked": 0.5}
N_SAMPLES = 101
FINE = 401  # 다듬기용 촘촘한 격자
SMOOTH_T = 0.035  # 표 다듬기 가우시안 σ (t 단위). 그림의 씨 점·선 굵기로 생긴 출렁임 제거


def _masks(img: np.ndarray):
    R, G, B = (img[..., k].astype(int) for k in range(3))
    red = (R > 140) & (R - G > 60) & (R - B > 50)
    green = (G > 100) & (G - R > 30) & (G - B > 20)
    return red, green


def measure(img: np.ndarray) -> dict:
    red, green = _masks(img)
    lab, n = ndi.label(ndi.binary_closing(red, iterations=2))
    ids = [i for i in range(1, n + 1) if (lab == i).sum() > 3000]
    if len(ids) != 8:
        raise ValueError(f"딸기 8개를 찾아야 하는데 {len(ids)}개")
    split = img.shape[0] * 0.55
    ids.sort(key=lambda i: (np.where(lab == i)[0].min() > split, np.where(lab == i)[1].min()))
    out = {}
    for name, i in zip(ORDER, ids):
        body = ndi.binary_fill_holes(lab == i)
        ys = np.where(body.any(1))[0]
        L = np.array([np.where(body[y])[0].min() for y in ys])
        R = np.array([np.where(body[y])[0].max() for y in ys])
        half = (R - np.median((L + R) / 2)) if name in RIGHT_HALF_ONLY else (R - L) / 2
        g = green[max(0, ys[0] - 70):ys[0] + 30, L.min():R.max() + 1].sum(1)
        top = min(max(0, ys[0] - 70) + int(np.argmax(g)), ys[0])
        # 꽃받침 잎이 몸체 옆선을 가리는 마지막 행: 몸체 가장자리 바깥 3픽셀 안에 초록이 있는 가장 아래 행
        occl = ys[0]
        for y, l, r in zip(ys, L, R):
            if green[y, max(0, l - 3):l + 1].any() or green[y, r:r + 4].any():
                occl = y
        out[name] = dict(ys=ys.astype(float), half=half.astype(float), top=float(top), bottom=float(ys[-1] + 1),
                         occluded_until=float(occl))
    return out


def profile_table(ys, half, top, bottom, occluded_until, min_width=TOP_MIN_WIDTH) -> dict:
    half = ndi.gaussian_filter1d(half, 3.0, mode="nearest")
    k0 = max(int(np.searchsorted(ys, occluded_until + 1)), int(np.argmax(half >= min_width * half.max())))
    ys, half = ys[k0:], half[k0:]
    t_rows = (ys + 0.5 - top) / (bottom - top)
    tf = np.linspace(0.0, 1.0, FINE)
    rf = np.interp(tf, t_rows, half)
    t_vis = t_rows[0]
    r_vis = half[0]
    hidden = tf < t_vis
    rf[hidden] = r_vis * np.sqrt(1 - (1 - tf[hidden] / t_vis) ** 2)  # 가려진 어깨: 1/4 타원
    rf[-1] = 0.0
    rf = ndi.gaussian_filter1d(rf, SMOOTH_T * (FINE - 1), mode="nearest")
    t = np.linspace(0.0, 1.0, N_SAMPLES)
    r = np.interp(t, tf, rf)
    # 끝점: 꽃받침 쪽은 어깨 곡률을, 과실 끝은 0 으로 (다듬기로 둥글어진 끝을 다시 닫는다)
    r *= np.sqrt(np.clip(t / 0.03, 0, 1)) * np.sqrt(np.clip((1 - t) / 0.03, 0, 1))
    r[0], r[-1] = 0.0, 0.0
    rmax = r.max()
    return dict(aspect=round(float((bottom - top) / (2 * rmax)), 3),
                hidden_top=round(float(t_vis), 3),
                t=[round(float(x), 4) for x in t],
                r=[round(float(x / rmax), 4) for x in r])


def preview(classes: dict, path: Path) -> None:
    img = Image.new("RGB", (120 * len(classes), 250), "white")
    dr = ImageDraw.Draw(img)
    for j, (name, c) in enumerate(classes.items()):
        x, H = 60 + 120 * j, 100 * c["aspect"]
        tt = np.linspace(0, 1, 200)
        rr = np.interp(tt, c["t"], c["r"]) * 50
        dr.polygon([(x + r, 10 + t * H) for t, r in zip(tt, rr)] + [(x - r, 10 + t * H) for t, r in zip(tt[::-1], rr[::-1])],
                   fill=(200, 30, 40))
        dr.text((10 + 120 * j, 232), name, fill="black")
    img.save(path)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("image", type=Path)
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parent / "shape_classes.json")
    ap.add_argument("--preview", type=Path)
    args = ap.parse_args()
    img = np.asarray(Image.open(args.image).convert("RGB"))
    classes = {name: profile_table(**m, min_width=TOP_MIN_WIDTH_BY_CLASS.get(name, TOP_MIN_WIDTH))
               for name, m in measure(img).items()}
    data = dict(
        schema_version=1,
        description="딸기 모양 8분류의 반경 프로파일. t: 0 = 꽃받침 쪽 끝, 1 = 과실 끝. r: 반경 / 최대 반경. aspect = 길이 / 최대 지름.",
        source="The FruitGuys 'A Berry by Any Other Name' 8-shape figure (https://fruitguys.com/blog/a-berry-by-any-other-name/); "
               "same 8 classes: IntechOpen chapter 66681 Fig. 3, PMC7772123, US PP29965",
        note="그림 윤곽을 잰 근사값. hidden_top 까지는 꽃받침에 가려 1/4 타원으로 채운 가정 구간.",
        classes=classes,
    )
    args.out.write_text(json.dumps(data, indent=1, ensure_ascii=False), encoding="utf-8")
    if args.preview:
        preview(classes, args.preview)
    for k, v in classes.items():
        print(f"{k:14s} aspect {v['aspect']:.2f}  hidden_top {v['hidden_top']:.2f}")


if __name__ == "__main__":
    main()
