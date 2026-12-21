"""noise_model 단독 테스트 (설계 문서 8.6) + 높이맵 통합 확인 (설계 8.2 ±5 mm).

    python3 test/test_noise_model.py      # pytest 없이 실행
    python3 -m pytest test/test_noise_model.py -q
"""

from __future__ import annotations

import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, Path(__file__).resolve().parent):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

from strawberry_crate.core.noise_model import D435NoiseParams, apply_noise, depth_sigma  # noqa: E402

TOL = 0.005  # 설계 8.2 구역 높이 ±5 mm


def test_sigma_formula_and_design_value():
    p = D435NoiseParams()
    assert abs(p.focal_px - 446.8) < 0.1
    z = np.array([0.4, 0.7])
    expected = 3.0 * z**2 * 0.08 / (p.focal_px * 0.050)
    assert np.allclose(depth_sigma(z), expected)
    assert 0.0050 < float(depth_sigma(0.7)) < 0.0055  # 설계 3.2 먼 구역 약 5 mm
    assert np.isclose(3 * float(depth_sigma(0.7, D435NoiseParams(k=1.0))), float(depth_sigma(0.7)))


def test_noise_std_matches_sigma_on_flat_image():
    p = D435NoiseParams(dropout=0.0, flying_ratio=0.0)
    rng = np.random.default_rng(0)
    for z in (0.4, 0.55, 0.7):
        out = apply_noise(np.full((240, 320), z), p, rng)
        s = float(depth_sigma(z, p))
        assert abs(out.mean() - z) < 3 * s / np.sqrt(out.size) + 1e-9
        assert abs(out.std() / s - 1.0) < 0.02, (z, out.std(), s)


def test_dropout_ratio():
    p = D435NoiseParams(dropout=0.01, flying_ratio=0.0)
    out = apply_noise(np.full((480, 848), 0.6), p, np.random.default_rng(1))
    ratio = np.isnan(out).mean()
    assert 0.009 < ratio < 0.011, ratio


def test_flying_pixels_only_on_edges_and_between_depths():
    """왼쪽 0.5 m, 오른쪽 0.6 m 계단. 튐은 계단 양옆 두 열에만, 값은 둘의 중간."""
    d = np.full((200, 100), 0.5)
    d[:, 50:] = 0.6
    p = D435NoiseParams(k=0.0, dropout=0.0, flying_ratio=0.5)
    out = apply_noise(d, p, np.random.default_rng(2))
    changed = out != d
    assert not changed[:, :49].any() and not changed[:, 51:].any()
    assert np.allclose(out[changed], 0.55)
    frac = changed[:, 49:51].mean()
    assert 0.4 < frac < 0.6, frac
    # 끊김이 edge_jump보다 작으면 튐 없음
    d2 = np.full((50, 50), 0.5)
    d2[:, 25:] = 0.51
    assert np.array_equal(apply_noise(d2, p, np.random.default_rng(3)), d2)


def test_invalid_pixels_stay_invalid_and_input_unchanged():
    d = np.full((60, 80), 0.6)
    d[10:20, 10:20] = np.nan
    d[30, 30] = 0.0
    d[40, 40] = -1.0
    before = d.copy()
    out = apply_noise(d, D435NoiseParams(dropout=0.0), np.random.default_rng(4))
    assert np.isnan(out[10:20, 10:20]).all() and np.isnan(out[30, 30]) and np.isnan(out[40, 40])
    assert np.isfinite(out[50:, 50:]).all()
    assert np.array_equal(np.isnan(before), np.isnan(d)) and np.nanmax(np.abs(before - d)) == 0
    # NaN 이웃은 튐 후보가 아님 (구멍 가장자리가 바뀌지 않음)
    flat = apply_noise(d, D435NoiseParams(k=0.0, dropout=0.0, flying_ratio=1.0), np.random.default_rng(5))
    assert np.allclose(flat[np.isfinite(flat)], 0.6)


def test_same_seed_same_result():
    d = np.random.default_rng(6).uniform(0.4, 0.7, (100, 120))
    a = apply_noise(d, rng=np.random.default_rng(42))
    b = apply_noise(d, rng=np.random.default_rng(42))
    c = apply_noise(d, rng=np.random.default_rng(43))
    assert np.array_equal(a, b, equal_nan=True)
    assert not np.array_equal(a, c, equal_nan=True)


def test_invalid_params_rejected():
    bad = [dict(k=-1), dict(baseline=0), dict(dropout=1.5), dict(flying_ratio=-0.1), dict(edge_jump=0)]
    for kw in bad:
        try:
            D435NoiseParams(**kw)
        except ValueError:
            continue
        raise AssertionError(f"잘못된 파라미터를 받아들임: {kw}")
    try:
        apply_noise(np.zeros(5))
    except ValueError:
        pass
    else:
        raise AssertionError("1차원 입력을 받아들임")


# ---------------------------------------------------------------------------
# 통합: D435 노이즈(k = 3, 경계 튐·누락 포함) → 필터 → 높이맵 (설계 8.2 ±5 mm)

def _height_errors(k: float, use_mask: bool, seed: int = 0):
    """딸기 6개 장면에서 (딸기 구역 최대 오차, 빈 구역 최대 |높이|) m."""
    import test_height_map as T
    from strawberry_crate.core.depth_filter import spatial_median3, temporal_median

    p = D435NoiseParams(k=k)
    rng = np.random.default_rng(seed)
    zones = [0, 4, 7, 10, 12, 14] if use_mask else [1, 3, 5, 8, 11, 13]
    berries = T._random_berries(np.random.default_rng(seed + 100), zones)

    def measure(bs):
        depth, labels = T.render(T.CAM, berries=bs)
        filt = spatial_median3(temporal_median([apply_noise(depth, p, rng) for _ in range(5)]))
        return T.CAM.backproject(filt), labels

    empty_pts, _ = measure(())
    plane = T.fit_floor_plane(empty_pts, T.CRATE)
    none = np.zeros(empty_pts.shape[:2], bool) if use_mask else None
    bias = T.MAPPER.zone_bias(empty_pts, plane, T.CAM.position, none)
    pts, labels = measure(berries)
    hm = T.MAPPER.compute(pts, plane, T.CAM.position, labels > 0 if use_mask else None, bias)
    err = max(abs(hm.zone_height[z] - b.top) for z, b in zip(zones, berries))
    rest = [i for i in range(len(T.GRID.zones)) if i not in zones]
    return err, float(np.max(np.abs(hm.zone_height[rest]))), hm


def test_height_map_within_5_mm_under_d435_noise_with_mask():
    for seed in (0, 1, 2):
        err, empty, hm = _height_errors(3.0, use_mask=True, seed=seed)
        assert not hm.unknown.any()
        assert err <= TOL and empty <= TOL, (seed, err, empty)


def test_height_map_within_5_mm_under_d435_noise_depth_only():
    for seed in (0, 1, 2):
        err, empty, hm = _height_errors(3.0, use_mask=False, seed=seed)
        assert not hm.unknown.any()
        assert err <= TOL and empty <= TOL, (seed, err, empty)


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
