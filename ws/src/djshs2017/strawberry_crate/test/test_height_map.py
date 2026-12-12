"""height_map 단독 테스트 (설계 문서 8.4 e~k, 8.2 ±5 mm 요구).

완성된 zone_grid, camera_model, depth_filter, floor_plane과 합성 장면(synthetic_scene.py)만 쓴다.
딸기 마스크는 합성 장면의 정답 라벨(Isaac gt_semantic 흉내)로 만든다.
    python3 test/test_height_map.py      # pytest 없이 실행
    python3 -m pytest test/test_height_map.py -q
"""

from __future__ import annotations

import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, Path(__file__).resolve().parent):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

from strawberry_crate.core.camera_model import CameraModel, Intrinsics, look_at  # noqa: E402
from strawberry_crate.core.depth_filter import spatial_median3, temporal_median  # noqa: E402
from strawberry_crate.core.error_codes import ARM_CLEARANCE_FAILED  # noqa: E402
from strawberry_crate.core.floor_plane import fit_floor_plane  # noqa: E402
from strawberry_crate.core.height_map import HeightMapParams, HeightMapper, erode_mask  # noqa: E402
from strawberry_crate.core.types import CrateGeometry, GripperFootprint  # noqa: E402
from strawberry_crate.core.zone_grid import generate_zone_grid  # noqa: E402
from strawberry_crate.core.zone_selector import SELECTED, ZoneSelector  # noqa: E402
from synthetic_scene import Berry, add_gaussian_noise, berry_on, render  # noqa: E402

CRATE = CrateGeometry(0.570, 0.370, 0.100)
GRID = generate_zone_grid(CRATE, GripperFootprint(0.0736, 0.0428))
CAM = CameraModel(Intrinsics.from_fov(848, 480, 69.4, 42.5), look_at((0.0, 0.225, 0.6), (0.0, 0.0, 0.0)))
MAPPER = HeightMapper(GRID)
TOL = 0.005  # 설계 8.2 구역 높이 ±5 mm


def _center(zid):
    return GRID.zones[zid].center


def _measure(berries=(), noise=0.0, seed=0, use_mask=True, bias=None, points_hook=None):
    """렌더링(+노이즈 5프레임 + 필터) → 역투영 → T0 평면 → 높이맵."""
    depth, labels = render(CAM, berries=berries)
    if noise > 0:
        rng = np.random.default_rng(seed)
        depth = spatial_median3(temporal_median([add_gaussian_noise(depth, noise, rng) for _ in range(5)]))
    pts = CAM.backproject(depth)
    if points_hook is not None:
        pts = points_hook(pts)
    return pts, labels


_EMPTY_PTS, _ = _measure()
PLANE = fit_floor_plane(_EMPTY_PTS, CRATE)


def _map(berries=(), noise=0.0, seed=0, use_mask=True, bias=None, points_hook=None):
    pts, labels = _measure(berries, noise, seed, use_mask, bias, points_hook)
    mask = labels > 0 if use_mask else None
    return MAPPER.compute(pts, PLANE, CAM.position, mask, bias)


def test_empty_crate_all_zones_zero_and_covered():
    hm = _map()
    assert hm.valid and not hm.arm_in_view
    assert np.all(np.abs(hm.zone_height) < 1e-6)
    assert np.all(hm.zone_coverage >= 0.95), hm.zone_coverage.round(2)
    assert np.all(np.abs(hm.zone_mean_height) < 1e-9)  # 빈 칸의 평균 높이 = 0 → 채움 비율 0


def test_single_berry_height_and_mean_height():
    x, y = _center(7)
    hm = _map([berry_on(x, y, 0.030, 0.040)])
    assert abs(hm.zone_height[7] - 0.030) <= TOL, hm.zone_height[7]
    others = np.delete(hm.zone_height, 7)
    assert np.all(np.abs(others) < 1e-6)
    # 평균 높이: 딸기(30 × 40 mm) 높이맵 부피 약 24 cm³ ÷ 칸 넓이 81 cm² ≈ 3 mm. 다른 구역은 0
    assert 0.0020 < hm.zone_mean_height[7] < 0.0045, hm.zone_mean_height[7]
    assert np.all(np.delete(hm.zone_mean_height, 7) < 1e-9)


def test_mean_height_follows_berry_to_neighbor_zone():
    """딸기가 옆 칸으로 굴러가면 평균 높이도 그 칸으로 옮겨 간다 (구역별 개수를 세지 않는 이유)."""
    (x7, y7), (x8, y8) = _center(7), _center(8)
    a = _map([berry_on(x7, y7, 0.030, 0.040)]).zone_mean_height
    b = _map([berry_on(x8, y8, 0.030, 0.040)]).zone_mean_height
    assert a[7] > 0.002 and a[8] < 1e-9 and b[8] > 0.002 and b[7] < 1e-9
    two = _map([berry_on(x7 - 0.02, y7, 0.030, 0.040, 1.57), berry_on(x7 + 0.02, y7, 0.030, 0.040, 1.57)])
    assert 1.6 < two.zone_mean_height[7] / a[7] < 2.4  # 두 개면 약 두 배


def test_shadow_behind_pile_is_conservative():
    """카메라는 +Y 쪽. 70 mm 더미 뒤(−Y) 구역 2에 25 mm 딸기 → 구역 2 높이는 실제 이상."""
    x7, _ = _center(7)
    pile = [Berry((x7, -0.040, 0.035), (0.030, 0.025, 0.035))]  # 높이 70 mm
    hidden = berry_on(x7, -0.090, 0.025)
    hm = _map(pile + [hidden])
    assert hm.shadow_filled.any()
    assert hm.zone_height[2] >= 0.025 - TOL, hm.zone_height[2]
    assert abs(hm.zone_height[7] - 0.070) <= TOL


def _random_berries(rng, zones):
    out = []
    for z in zones:
        x, y = _center(z)
        d = rng.uniform(0.022, 0.036)
        out.append(berry_on(x + rng.uniform(-0.015, 0.015), y + rng.uniform(-0.015, 0.015), d,
                            d * rng.uniform(1.0, 1.45), rng.uniform(0, np.pi)))
    return out


def test_noisy_multi_berry_within_5_mm_with_mask():
    rng = np.random.default_rng(3)
    zones = [0, 4, 7, 10, 12, 14]
    berries = _random_berries(rng, zones)
    empty_pts, _ = _measure(noise=0.003, seed=10)
    bias = MAPPER.zone_bias(empty_pts, PLANE, CAM.position, np.zeros(empty_pts.shape[:2], bool))
    assert np.all(np.abs(bias) < 1e-6)  # 마스크를 쓰면 빈 바닥 편향 0
    hm = _map(berries, noise=0.003, seed=11, bias=bias)
    for z, b in zip(zones, berries):
        assert abs(hm.zone_height[z] - b.top) <= TOL, (z, hm.zone_height[z], b.top)
    rest = [i for i in range(len(GRID.zones)) if i not in zones]
    assert np.all(np.abs(hm.zone_height[rest]) <= TOL)


def test_noisy_multi_berry_within_5_mm_depth_only_with_bias():
    rng = np.random.default_rng(4)
    zones = [1, 3, 5, 8, 11, 13]
    berries = _random_berries(rng, zones)
    empty_pts, _ = _measure(noise=0.003, seed=20)
    bias = MAPPER.zone_bias(empty_pts, PLANE, CAM.position)
    assert np.all(bias > 0)  # 깊이만 쓰면 노이즈 최댓값만큼 편향
    hm = _map(berries, noise=0.003, seed=21, use_mask=False, bias=bias)
    for z, b in zip(zones, berries):
        assert abs(hm.zone_height[z] - b.top) <= TOL, (z, hm.zone_height[z], b.top)
    rest = [i for i in range(len(GRID.zones)) if i not in zones]
    assert np.all(np.abs(hm.zone_height[rest]) <= TOL), hm.zone_height[rest]


def test_mask_forces_floor_outside_berries():
    """마스크 밖의 가짜 높이(바닥 노이즈 스파이크)는 마스크를 쓰면 사라진다."""
    def spike(pts):
        pts = pts.copy()
        x4, y4 = _center(4)
        near = (np.abs(pts[..., 0] - x4) < 0.010) & (np.abs(pts[..., 1] - y4) < 0.010)
        pts[..., 2] = np.where(near, pts[..., 2] + 0.020, pts[..., 2])
        return pts
    with_mask = _map(points_hook=spike)
    without = _map(points_hook=spike, use_mask=False)
    assert abs(with_mask.zone_height[4]) < 1e-6
    assert abs(without.zone_height[4] - 0.020) < 0.002


def test_missing_column_is_unknown():
    def drop(pts):
        pts = pts.copy()
        pts[pts[..., 0] > 0.130] = np.nan
        return pts
    hm = _map(points_hook=drop)
    assert all(hm.unknown[z] for z in (4, 9, 14)), hm.zone_coverage.round(2)
    assert not hm.unknown[[0, 1, 2, 3, 5, 6, 7, 8]].any()


def test_held_berry_in_view_is_dropped_not_invalid():
    """손목 카메라: 쥔 딸기·손가락이 영상에 들어와도 그 점만 버리고 계속 잰다."""
    held = Berry((0.0, 0.05, 0.30), (0.02, 0.018, 0.018))  # 카메라와 상자 사이에 매달린 딸기
    hm = _map([held], use_mask=False)
    assert hm.valid and not hm.arm_in_view
    assert np.nanmax(hm.zone_height) < 0.005  # 상자 안에는 아무것도 없음


def test_self_mask_removes_marked_pixels():
    x, y = _center(7)
    pts, labels = _measure([berry_on(x, y, 0.030, 0.040)])
    hm = MAPPER.compute(pts, PLANE, CAM.position, labels > 0, None, self_mask=labels > 0)
    assert hm.valid and (np.isnan(hm.zone_height[7]) or hm.zone_height[7] < 0.005)  # 가린 픽셀은 높이에 안 들어감
    try:
        MAPPER.compute(pts, PLANE, CAM.position, None, None, self_mask=np.zeros((2, 2), dtype=bool))
    except ValueError:
        return
    raise AssertionError("크기가 다른 self_mask가 통과됨")


def test_too_much_occlusion_invalidates():
    arm = Berry((0.0, 0.0, 0.25), (0.16, 0.12, 0.05))  # 상자 위를 넓게 가림
    hm = _map([arm], use_mask=False)
    assert not hm.valid and hm.arm_in_view and hm.error_code == ARM_CLEARANCE_FAILED
    assert np.all(hm.unknown)


def test_selector_takes_height_map_output():
    x, y = _center(4)
    hm = _map([berry_on(x, y, 0.030)])
    r = ZoneSelector.for_robot(GRID, camera_side=1, arm_side=-1).select(hm.zone_height, hm.zone_mean_height)
    assert r.status == SELECTED and r.zone_id == 3  # 1번 순서(구역 4)가 차 있으니 다음 순서


def test_erode_mask():
    m = np.zeros((7, 7), bool)
    m[1:6, 1:6] = True
    e = erode_mask(m, 1)
    assert e.sum() == 9 and e[2:5, 2:5].all()
    assert erode_mask(m, 0).sum() == 25


def test_invalid_inputs_rejected():
    pts, _ = _measure()
    bad = [
        lambda: MAPPER.compute(pts[..., :2], PLANE, CAM.position),
        lambda: MAPPER.compute(pts, PLANE, CAM.position, zone_bias=np.zeros(3)),
        lambda: MAPPER.compute(pts, PLANE, CAM.position, mask=np.zeros((2, 2), bool)),
        lambda: HeightMapParams(bin_size=0),
        lambda: HeightMapParams(min_coverage=1.5),
    ]
    for call in bad:
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 입력을 받아들임")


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
