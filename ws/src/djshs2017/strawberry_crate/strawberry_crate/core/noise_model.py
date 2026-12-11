"""D435 깊이 노이즈 모델 (설계 문서 8.6).

Isaac 깊이 영상에는 노이즈가 없으므로, 노이즈 주입 노드(depth_noise_injector)와 단위 테스트가
이 모델로 실기 수준의 깊이를 만든다.

    depth_sigma  : 거리별 깊이 노이즈 표준편차 σ(z) = k · z² · subpixel / (f · B)
    apply_noise  : 깨끗한 깊이 영상 → 경계 튐 + 거리 비례 노이즈 + 픽셀 누락

순서
    1. 경계 튐 (깨끗한 영상 기준): 상하좌우 이웃과 깊이가 edge_jump 이상 끊기는 픽셀 중 flying_ratio만큼을
       가장 크게 끊긴 이웃과의 중간값으로 바꾼다 (스테레오 경계에서 앞뒤가 섞이는 현상)
    2. 모든 유효 픽셀에 정규분포 노이즈 σ(z)
    3. 무작위 dropout 비율만큼 NaN (측정 실패)
원래 무효(NaN, 0 이하)였던 픽셀은 그대로 NaN.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class D435NoiseParams:
    """기본값: D435 깊이 848 × 480, 화각 87° → f ≈ 446.8 px, 기선 50 mm, 서브픽셀 0.08, 실제 환경 배수 k = 3."""

    k: float = 3.0
    baseline: float = 0.050
    focal_px: float = 424.0 / np.tan(np.radians(87.0) / 2)
    subpixel: float = 0.08
    dropout: float = 0.01
    edge_jump: float = 0.020
    flying_ratio: float = 0.5

    def __post_init__(self) -> None:
        if self.k < 0 or not self.baseline > 0 or not self.focal_px > 0 or self.subpixel < 0:
            raise ValueError("k, subpixel은 0 이상, baseline, focal_px는 양수")
        for name in ("dropout", "flying_ratio"):
            if not 0 <= getattr(self, name) <= 1:
                raise ValueError(f"{name}는 [0, 1]: {getattr(self, name)}")
        if not self.edge_jump > 0:
            raise ValueError(f"edge_jump는 양수: {self.edge_jump}")


def depth_sigma(z: np.ndarray | float, params: D435NoiseParams | None = None) -> np.ndarray:
    """거리 z (m)에서 깊이 노이즈 표준편차 (m)."""
    p = params or D435NoiseParams()
    z = np.asarray(z, dtype=np.float64)
    return p.k * z * z * p.subpixel / (p.focal_px * p.baseline)


def _flying_candidates(d: np.ndarray, jump: float) -> tuple[np.ndarray, np.ndarray]:
    """(경계 픽셀 여부, 가장 크게 끊긴 이웃 깊이). 이웃이 NaN이면 비교하지 않는다."""
    h, w = d.shape
    padded = np.pad(d, 1, mode="constant", constant_values=np.nan)
    neighbors = np.stack([padded[0:h, 1:w + 1], padded[2:h + 2, 1:w + 1],
                          padded[1:h + 1, 0:w], padded[1:h + 1, 2:w + 2]], axis=-1)  # 위, 아래, 왼, 오
    diff = np.abs(neighbors - d[..., None])
    diff = np.where(np.isfinite(diff), diff, -np.inf)
    best = diff.argmax(axis=-1)
    best_diff = np.take_along_axis(diff, best[..., None], axis=-1)[..., 0]
    partner = np.take_along_axis(neighbors, best[..., None], axis=-1)[..., 0]
    edge = np.isfinite(d) & (best_diff >= jump)
    return edge, partner


def apply_noise(depth: np.ndarray, params: D435NoiseParams | None = None,
                rng: np.random.Generator | None = None) -> np.ndarray:
    """깨끗한 Z 깊이 영상 (H, W) m → 노이즈를 넣은 새 영상. 입력은 바꾸지 않는다."""
    p = params or D435NoiseParams()
    rng = rng if rng is not None else np.random.default_rng()
    d = np.array(depth, dtype=np.float64, copy=True)
    if d.ndim != 2:
        raise ValueError(f"깊이 영상은 2차원이어야 함: {d.shape}")
    d[~np.isfinite(d) | (d <= 0)] = np.nan
    valid = np.isfinite(d)

    # 1. 경계 튐 (깨끗한 값 기준으로 후보를 정한 뒤 한꺼번에 바꿈)
    edge, partner = _flying_candidates(d, p.edge_jump)
    flying = edge & (rng.random(d.shape) < p.flying_ratio)
    out = np.where(flying, (d + partner) / 2, d)

    # 2. 거리 비례 노이즈
    sigma = np.where(valid, depth_sigma(np.where(valid, out, 0.0), p), 0.0)
    out = out + rng.standard_normal(d.shape) * sigma

    # 3. 픽셀 누락
    out[rng.random(d.shape) < p.dropout] = np.nan
    out[~valid] = np.nan
    return out
