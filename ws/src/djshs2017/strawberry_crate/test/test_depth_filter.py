"""depth_filter 단독 테스트 (설계 문서 8.4 a~b, 5.2).

다른 기능 모듈을 쓰지 않는다 (numpy만).
    python3 test/test_depth_filter.py      # pytest 없이 실행
    python3 -m pytest test/test_depth_filter.py -q
"""

from __future__ import annotations

import sys
import warnings
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import numpy as np  # noqa: E402

from strawberry_crate.core.depth_filter import (  # noqa: E402
    frame_difference,
    nan_median3,
    spatial_median3,
    temporal_median,
    valid_ratio,
)

H, W = 120, 160
BASE = 0.60  # 바닥까지 0.6 m


def _plane(value=BASE):
    return np.full((H, W), value)


def test_temporal_median_reduces_noise():
    rng = np.random.default_rng(0)
    sigma = 0.002
    frames = [_plane() + rng.normal(0, sigma, (H, W)) for _ in range(5)]
    out = temporal_median(frames)
    # 5장 중앙값의 표준편차 ≈ 0.54 σ (정규분포)
    assert np.std(out - BASE) < 0.65 * sigma
    assert abs(np.mean(out) - BASE) < 1e-4


def test_temporal_median_needs_min_valid_frames():
    frames = [_plane() for _ in range(5)]
    frames[0][0, 0] = frames[1][0, 0] = np.nan  # 유효 3장 → 값 유지
    for f in frames[:3]:
        f[1, 1] = 0.0  # 유효 2장 → NaN
    frames[0][2, 2], frames[1][2, 2] = -0.1, np.inf
    out = temporal_median(frames)
    assert out[0, 0] == BASE and np.isnan(out[1, 1]) and out[2, 2] == BASE
    assert temporal_median(frames, min_valid=2)[1, 1] == BASE


def test_temporal_median_rejects_spike_frame():
    frames = [_plane() for _ in range(5)]
    frames[2][50, 50] = 0.30  # 한 프레임만 튐
    frames[4][60, 60] = 2.0
    out = temporal_median(frames)
    assert out[50, 50] == BASE and out[60, 60] == BASE


def test_median_helper_matches_numpy_reference():
    rng = np.random.default_rng(1)
    frames = [rng.uniform(0.4, 0.8, (H, W)) for _ in range(5)]
    for f in frames:
        f[rng.random((H, W)) < 0.3] = np.nan
    out = temporal_median(frames, min_valid=1)
    stack = np.stack(frames)
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)
        ref = np.nanmedian(stack, axis=0)
    assert np.allclose(out, ref, equal_nan=True)


def test_spatial_median_removes_single_spike():
    d = _plane()
    d[40, 40] = 0.50  # 100 mm 튐 (flying pixel)
    d[41, 80] = 0.0  # 측정 실패
    out = spatial_median3(d)
    assert out[40, 40] == BASE
    assert np.isnan(out[41, 80])  # 구멍은 채우지 않음
    assert out[41, 79] == BASE and out[40, 80] == BASE  # 구멍 옆은 유효값만으로


def test_spatial_median_keeps_berry_sized_blob():
    """딸기 지름 22 mm는 0.6 m에서 약 30 px (D435 848 폭). 그보다 작은 20 px 블록으로 확인."""
    d = _plane()
    d[50:70, 60:80] = BASE - 0.030
    out = spatial_median3(d)
    assert np.all(out[51:69, 61:79] == BASE - 0.030)  # 안쪽 그대로
    changed = np.sum(out[50:70, 60:80] != BASE - 0.030)
    assert changed <= 4  # 네 꼭짓점만 바뀔 수 있음
    assert np.all(out[:50] == BASE)


def test_spatial_median_even_count_and_edges():
    d = np.full((3, 3), np.nan)
    d[1, 1], d[1, 2] = 0.60, 0.62  # 가운데 + 이웃 하나 → 두 값의 평균
    out = spatial_median3(d)
    assert abs(out[1, 1] - 0.61) < 1e-12
    e = _plane()
    out_e = spatial_median3(e)
    assert np.all(out_e == BASE)  # 영상 가장자리도 값 유지


def test_nan_median3_keeps_zero_and_negative_values():
    g = np.zeros((5, 5))
    g[2, 2] = 0.03  # 높이 격자 스파이크
    g[0, 0] = -0.002
    g[4, 4] = np.nan
    out = nan_median3(g)
    assert out[2, 2] == 0.0 and np.isnan(out[4, 4])
    assert out[0, 0] == 0.0 and out[1, 1] == 0.0
    assert np.all(np.isfinite(out[:4]))


def test_frame_difference():
    a = _plane()
    b = _plane(BASE + 0.002)
    assert abs(frame_difference(a, b) - 0.002) < 1e-12
    b[:60] = np.nan
    a[:, :10] = 0.0
    assert abs(frame_difference(a, b) - 0.002) < 1e-12  # 겹치는 유효 픽셀만
    assert np.isnan(frame_difference(np.full((2, 2), np.nan), np.ones((2, 2))))


def test_valid_ratio():
    d = _plane()
    d[:, :40] = np.nan  # 1/4 무효
    assert abs(valid_ratio(d) - 0.75) < 1e-12
    mask = np.zeros((H, W), dtype=bool)
    mask[:, :80] = True
    assert abs(valid_ratio(d, mask) - 0.5) < 1e-12


def test_invalid_inputs_rejected():
    bad = [
        lambda: temporal_median([_plane(), _plane()]),  # 3장 미만
        lambda: temporal_median([_plane(), _plane(), np.zeros((2, 2))]),
        lambda: temporal_median([_plane()] * 3, min_valid=0),
        lambda: spatial_median3(np.zeros(5)),
        lambda: frame_difference(_plane(), np.zeros((2, 2))),
        lambda: valid_ratio(_plane(), np.zeros((2, 2), dtype=bool)),
        lambda: valid_ratio(_plane(), np.zeros((H, W), dtype=bool)),
    ]
    for call in bad:
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 입력을 받아들임")


def test_inputs_not_modified():
    frames = [_plane() for _ in range(3)]
    frames[0][0, 0] = 0.0
    temporal_median(frames)
    d = _plane()
    d[5, 5] = -1.0
    spatial_median3(d)
    assert frames[0][0, 0] == 0.0 and d[5, 5] == -1.0


def _run_all() -> int:
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {e!r}")
    print(f"\n{len(tests) - failed}/{len(tests)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(_run_all())
