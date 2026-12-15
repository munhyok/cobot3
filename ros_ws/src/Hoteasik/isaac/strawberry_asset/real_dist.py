"""imanlab 실측 분포(real_dist.json)에서 딸기 형상을 뽑는다 (numpy 만).

real_dist.json 은 ~/strawberry_ml/berry_real/build_dist.py 가 만든다 (근거 보고서: 같은 폴더 report.md).
- 모양: 클래스별 PCA 3개. 실측 PC 점수 한 줄 + N(0, jitter·점수 표준편차) → 꼭지→끝 30곳 평균 반폭/길이로 되돌림.
  되돌린 폭이 0 이하이면 다시 뽑고, 100번 넘게 실패하면 흔들림 없이 그 점수를 쓴다.
- 크기: 실측 (d1 길이, d2 폭, d3 두께) mm 한 줄. unripe 는 같은 이미지 unripe/ripe 픽셀 길이 비 하나를 곱한다
  (실측 크기는 거의 ripe 뿐이라서). size_scale 을 주면 그 비 대신 이 배율을 곱한다 (학습 v2: 숙도별 크기, --size-curve).
- 길이–모양 결합: 보고서 4장에서 |ρ_s| ≥ 0.3 (ripe PC1 vs 실측 d1 −0.36) 이면 가우시안 코퓰라로 함께 뽑는다.
  d1 의 실측 분위수 u → z = ρ·Φ⁻¹(u) + √(1−ρ²)·ε → PC1 분위수 Φ(z) 에 해당하는 실측 모양 줄 (PC2·PC3 도 그 줄 값).
  ρ = real_dist.json 의 coupling_rho[클래스] (0 이면 따로 뽑기).
- 폭: 크기 표의 d2 가 아니라 **모양 자체** (최대 반폭/길이 × d1). PC1 이 곧 길이/폭 비라서, d2 로 다시 늘리면 모양 정보가 버려진다
  (검토 C2: 그렇게 하면 렌더 PC1 W/IQR ≈ 0.57). 단 같은 딸기 140개에서 윤곽 폭/길이가 캘리퍼 d2/d1 보다 4.6 % 넓어
  (주석 윤곽이 가장자리 바깥) real_dist.json 의 width_scale(≈0.954) 을 곱한다.
- 단면: 납작함만 실측 d2/d3 타원 (berry_shape.ellipse_xs), 평균 반경 = 최대 반폭.
설계: ~/Desktop/cobot3/docs/superpowers/specs/2026-12-14-real-dist-berry-design.md 5.2
"""
from __future__ import annotations

import json
from pathlib import Path
from statistics import NormalDist

import numpy as np

from berry_shape import BerryShape, ellipse_xs, real_profile_table

MAX_TRIES = 100
_N = NormalDist()


def _coupled_row(rng: np.random.Generator, d1: float, sizes_d1: np.ndarray, pc1: np.ndarray, rho: float) -> int:
    """길이 d1 과 상관 rho 인 PC1 분위수의 실측 모양 줄 번호 (rho 0 이면 균등)."""
    n = len(pc1)
    if rho == 0.0:
        return int(rng.integers(n))
    u = (np.searchsorted(np.sort(sizes_d1), d1, side="left") + 0.5) / (len(sizes_d1) + 1)
    z = rho * _N.inv_cdf(float(np.clip(u, 1e-6, 1 - 1e-6))) + np.sqrt(1.0 - rho**2) * float(rng.normal())
    q = _N.cdf(z)
    order = np.argsort(pc1, kind="stable")
    return int(order[min(int(q * n), n - 1)])


def load_real_dist(path: Path) -> dict:
    d = json.loads(Path(path).read_text(encoding="utf-8"))
    if d.get("schema_version") != 1:
        raise ValueError(f"real_dist.json 형식이 다름 (schema_version {d.get('schema_version')}): {path}")
    return d


def sample_real_shape(rng: np.random.Generator, dist: dict, ripe: bool, jitter: float | None = None,
                      size_scale: float | None = None) -> tuple[BerryShape, dict]:
    sh = dist["shape"]["ripe" if ripe else "unripe"]
    mean, comp = np.asarray(sh["mean"], float), np.asarray(sh["components"], float)
    scores, sd = np.asarray(sh["scores"], float), np.asarray(sh["score_std"], float)
    j = float(dist["jitter"] if jitter is None else jitter)
    sizes = np.asarray(dist["size_mm"], float)
    size_row = int(rng.integers(len(sizes)))
    d = sizes[size_row].copy()
    rho = float(dist.get("coupling_rho", {}).get("ripe" if ripe else "unripe", 0.0))
    score_row = _coupled_row(rng, d[0], sizes[:, 0], scores[:, 0], rho)  # 결합은 ripe 실측 길이 분위수로 (unripe 비율 곱하기 전)
    base = scores[score_row]
    for _ in range(MAX_TRIES):
        s = base + rng.normal(0.0, 1.0, base.shape) * j * sd
        w = mean + s @ comp
        if np.isfinite(w).all() and w.min() > 0:
            break
    else:
        s = base
        w = mean + s @ comp
    if size_scale is not None:
        d = d * float(size_scale)
    elif not ripe:
        ratio = np.asarray(dist["unripe_length_ratio"], float)
        d = d * ratio[int(rng.integers(len(ratio)))]
    t, r = real_profile_table(w, dist["t_grid"])
    a, b = ellipse_xs(d[1], d[2])
    # 모양의 최대 반폭/길이 × 실측 길이 × width_scale (실사 윤곽 폭이 캘리퍼보다 넓은 만큼 보정, 같은 딸기 짝으로 잰 값)
    radius_mm = float(w.max()) * float(d[0]) * float(dist.get("width_scale", 1.0))
    e = a[0]
    shape = BerryShape(length=float(d[0]) / 1000.0, radius=radius_mm / 1000.0, class_name="real",
                       warp=1.0, sun_dir=float(rng.uniform(0.0, 2.0 * np.pi)), xs_a=a, xs_b=b,
                       profile_t=tuple(float(v) for v in t), profile_r=tuple(float(v) for v in r))
    eff = (float(d[0]), 2 * radius_mm * (1 + e), 2 * radius_mm * (1 - e))  # 메시의 실제 길이·폭·두께
    rec = dict(pc_scores=[round(float(v), 6) for v in s], d_mm=[round(v, 3) for v in eff],
               size_row=size_row, score_row=score_row)
    return shape, rec
