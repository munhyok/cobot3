"""깊이 영상 필터 (설계 문서 8.4 a~b, 5.2).

    temporal_median  : 여러 프레임의 픽셀별 중앙값 (유효값이 min_valid장 이상인 픽셀만)
    spatial_median3  : 3×3 중앙값 (가운데가 무효면 그대로 NaN — 빈 곳을 채우지 않음)
    nan_median3      : 같은 3×3 중앙값을 아무 실수 영상에 (NaN만 무효, 0·음수 유효 — 높이 격자용)
    frame_difference : 두 프레임 깊이 차이의 중앙값 (안정화 판단, 3 mm 미만)
    valid_ratio      : 영역 안 유효 픽셀 비율 (CAMERA_INVALID 판단)

입력 깊이는 m 단위 실수 영상이다 (camera_model.depth_to_meters로 변환).
0 이하, NaN, inf는 측정 실패로 본다. scipy 없이 numpy만 쓴다.
"""

from __future__ import annotations

from typing import Sequence

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view


def _as_valid(depth: np.ndarray) -> np.ndarray:
    """실수 m 영상 복사본. 측정 실패 픽셀은 NaN."""
    d = np.array(depth, dtype=np.float64, copy=True)
    d[~np.isfinite(d) | (d <= 0)] = np.nan
    return d


def _nan_median_last(values: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """마지막 축의 NaN 제외 중앙값과 유효 개수. 유효값이 없으면 NaN.

    np.sort는 NaN을 맨 뒤로 보내므로, 유효 개수 k에서 (k−1)//2, k//2 번째 값을 평균한다.
    (np.nanmedian보다 빠르고 경고가 없다)
    """
    s = np.sort(values, axis=-1)
    k = np.isfinite(values).sum(axis=-1)
    lo = np.take_along_axis(s, np.maximum((k - 1) // 2, 0)[..., None], axis=-1)[..., 0]
    hi = np.take_along_axis(s, np.maximum(k // 2, 0)[..., None], axis=-1)[..., 0]
    med = np.where(k > 0, (lo + hi) / 2, np.nan)
    return med, k


def temporal_median(frames: Sequence[np.ndarray], min_valid: int = 3) -> np.ndarray:
    """프레임별 깊이 (H, W) 여러 장 → 픽셀별 중앙값. 유효값이 min_valid장 미만인 픽셀은 NaN."""
    if min_valid < 1:
        raise ValueError(f"min_valid는 1 이상: {min_valid}")
    if len(frames) < min_valid:
        raise ValueError(f"프레임 {len(frames)}장 < min_valid {min_valid}")
    shape = np.shape(frames[0])
    if len(shape) != 2 or any(np.shape(f) != shape for f in frames):
        raise ValueError(f"모든 프레임은 같은 2차원 크기여야 함: {[np.shape(f) for f in frames]}")
    stack = np.stack([_as_valid(f) for f in frames], axis=-1)  # (H, W, N)
    med, k = _nan_median_last(stack)
    med[k < min_valid] = np.nan
    return med


def nan_median3(values: np.ndarray) -> np.ndarray:
    """3×3 중앙값. NaN만 무효로 본다 (0·음수도 유효값). 가운데가 NaN이면 NaN으로 남긴다.

    가장자리 밖은 무효로 본다. 높이 격자(바닥 = 0)처럼 0이 정상값인 영상에 쓴다.
    """
    v = np.array(values, dtype=np.float64, copy=True)
    if v.ndim != 2:
        raise ValueError(f"2차원 영상이어야 함: {v.shape}")
    v[~np.isfinite(v)] = np.nan
    padded = np.pad(v, 1, mode="constant", constant_values=np.nan)
    windows = sliding_window_view(padded, (3, 3)).reshape(v.shape[0], v.shape[1], 9)
    med, _ = _nan_median_last(windows)
    med[np.isnan(v)] = np.nan
    return med


def spatial_median3(depth: np.ndarray) -> np.ndarray:
    """깊이 영상 3×3 중앙값. 가운데가 유효한 픽셀만 주변 유효값(가운데 포함)의 중앙값으로 바꾼다.

    0 이하·NaN·inf는 측정 실패로 본다. 가운데가 무효인 픽셀은 NaN으로 남긴다
    (hole filling 금지, 설계 8.5 ①). 영상 가장자리 밖은 무효로 본다.
    """
    d = _as_valid(depth)
    if d.ndim != 2:
        raise ValueError(f"깊이 영상은 2차원이어야 함: {d.shape}")
    return nan_median3(d)


def frame_difference(a: np.ndarray, b: np.ndarray) -> float:
    """두 프레임에서 모두 유효한 픽셀의 |a − b| 중앙값 (m). 겹치는 유효 픽셀이 없으면 NaN."""
    a, b = _as_valid(a), _as_valid(b)
    if a.shape != b.shape:
        raise ValueError(f"프레임 크기가 다름: {a.shape}, {b.shape}")
    both = np.isfinite(a) & np.isfinite(b)
    if not both.any():
        return float("nan")
    return float(np.median(np.abs(a[both] - b[both])))


def valid_ratio(depth: np.ndarray, mask: np.ndarray | None = None) -> float:
    """mask(True인 영역, 없으면 전체) 안에서 유효 깊이 픽셀 비율."""
    d = _as_valid(depth)
    if mask is None:
        mask = np.ones(d.shape, dtype=bool)
    mask = np.asarray(mask, dtype=bool)
    if mask.shape != d.shape:
        raise ValueError(f"mask 크기 {mask.shape} ≠ 깊이 {d.shape}")
    n = int(mask.sum())
    if n == 0:
        raise ValueError("mask 영역이 비어 있음")
    return float(np.isfinite(d[mask]).sum() / n)
