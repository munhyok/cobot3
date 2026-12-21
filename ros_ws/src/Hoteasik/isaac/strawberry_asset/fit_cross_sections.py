"""큰 딸기를 위에서 본 단면 모양(찌그러진 타원·콩 모양) 그림에서 단면 윤곽을 재서 cross_sections.json 을 만든다.

근거
    - 사용자 제공 참고 그림 (위에서 본 큰 딸기의 단면 예시 9개, Magnific "타원형 모양" 이미지). 그림 파일은 저장소에 넣지 않는다.
    - 단면을 재는 방법: Li et al., "Defining strawberry shape uniformity using 3D imaging and genetic mapping",
      Horticulture Research 7:115, 2020, doi:10.1038/s41438-020-0337-x — 가로 단면(slice) 윤곽의
      최소 외접 사각형 가로세로비(L/W)와 원형도 CIR = 4πA / p² (A, p: 볼록 껍질 넓이·둘레)를 쓴다.
    - 큰 1차 과가 납작한 부채꼴이 되는 현상(대화, fasciation): Purdue "Abiotic Factors may Cause Deformed Strawberry Fruit",
      Horticulture Journal 91(1) (Ai-Berry 대화), Li et al. 2020 ("primary fruit are more likely to be malformed").

측정: 각 윤곽을 무게중심에서 본 반경 R(φ) (360방향) → 평균 반경으로 나눔 → 푸리에 계수 k=2..8.
      (k=1 은 중심 이동이라 버린다.) 결과 단면 s(φ) = 1 + Σ a_k cos kφ + b_k sin kφ.

실행: python3 fit_cross_sections.py <그림.png> [--out cross_sections.json]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage as ndi
from scipy.spatial import ConvexHull

N_ANGLES = 360
K_MAX = 8


def blobs(img: np.ndarray) -> list[np.ndarray]:
    a = img.astype(int)
    sat = a.max(2) - a.min(2)
    m = ndi.binary_opening((sat > 40) & (a.min(2) < 235), iterations=2)
    lab, n = ndi.label(m)
    out = [ndi.binary_fill_holes(lab == i) for i in range(1, n + 1) if (lab == i).sum() > 3000]
    out.sort(key=lambda b: (int(np.where(b)[0].mean() // 60), np.where(b)[1].mean()))
    return out


def radial_profile(mask: np.ndarray) -> np.ndarray:
    ys, xs = np.where(mask)
    cy, cx = ys.mean(), xs.mean()
    phi = np.linspace(0, 2 * np.pi, N_ANGLES, endpoint=False)
    rmax = np.hypot(*mask.shape)
    steps = np.linspace(0, rmax, int(rmax * 2))
    R = np.zeros(N_ANGLES)
    for k, p in enumerate(phi):
        x = cx + steps * np.cos(p)
        y = cy - steps * np.sin(p)  # 이미지 y 는 아래로 → 위쪽이 +φ
        ok = (x >= 0) & (y >= 0) & (x < mask.shape[1]) & (y < mask.shape[0])
        inside = np.zeros_like(steps, bool)
        inside[ok] = mask[y[ok].astype(int), x[ok].astype(int)]
        R[k] = steps[np.where(inside)[0].max()] if inside.any() else 0.0
    return R


def metrics(mask: np.ndarray) -> dict:
    ys, xs = np.where(mask)
    pts = np.stack([xs, ys], 1).astype(float)
    c = pts - pts.mean(0)
    ev = np.linalg.svd(c, full_matrices=False)[2]
    proj = c @ ev.T
    L, W = np.ptp(proj[:, 0]), np.ptp(proj[:, 1])
    hull = ConvexHull(pts)
    cir = 4 * np.pi * hull.volume / hull.area**2  # 2D: volume = 넓이, area = 둘레
    return dict(lw=round(float(L / W), 3), cir=round(float(cir), 3))


def fourier(R: np.ndarray) -> dict:
    s = R / R.mean()
    phi = np.linspace(0, 2 * np.pi, N_ANGLES, endpoint=False)
    a = [float(2 * np.mean(s * np.cos(k * phi))) for k in range(2, K_MAX + 1)]
    b = [float(2 * np.mean(s * np.sin(k * phi))) for k in range(2, K_MAX + 1)]
    return dict(a=[round(x, 4) for x in a], b=[round(x, 4) for x in b])


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("image", type=Path)
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parent / "cross_sections.json")
    args = ap.parse_args()
    img = np.asarray(Image.open(args.image).convert("RGB"))
    shapes = []
    for i, m in enumerate(blobs(img)):
        rec = dict(id=f"xs_{i}", **metrics(m), **fourier(radial_profile(m)))
        shapes.append(rec)
        print(rec["id"], "L/W", rec["lw"], "CIR", rec["cir"])
    data = dict(
        schema_version=1,
        description="위에서 본 딸기 단면 s(φ) = 1 + Σ_k (a_k cos kφ + b_k sin kφ), k = 2..8. 평균 반경 1 로 정규화.",
        source="사용자 제공 참고 그림(큰 딸기 단면 예시). 측정 지표 L/W, CIR: Li et al. 2020 Hortic. Res. 7:115",
        shapes=shapes,
    )
    args.out.write_text(json.dumps(data, indent=1, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
