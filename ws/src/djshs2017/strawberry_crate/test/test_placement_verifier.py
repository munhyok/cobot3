"""placement_verifier 단독 테스트 (2026-12-12: 높이 격자 비교 방식).

놓기 전·후 장면을 합성하고 D435 노이즈(k = 3) + 필터 + hsv 마스크 + 높이맵으로 측정한 뒤,
두 측정의 5 mm 높이 격자를 비교한다. 두 측정의 카메라 자세가 달라도 되는지도 본다 (손목 카메라).
    python3 test/test_placement_verifier.py      # pytest 없이 실행
    python3 -m pytest test/test_placement_verifier.py -q
"""

from __future__ import annotations

import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, Path(__file__).resolve().parent):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

from strawberry_crate.core.camera_model import look_at  # noqa: E402
from strawberry_crate.core.crate_measurement import observation_of  # noqa: E402
from strawberry_crate.core.crate_segmenter import CrateSegmenter  # noqa: E402
from strawberry_crate.core.depth_filter import spatial_median3, temporal_median  # noqa: E402
from strawberry_crate.core.error_codes import BERRY_DROPPED  # noqa: E402
from strawberry_crate.core.floor_plane import fit_floor_plane  # noqa: E402
from strawberry_crate.core.noise_model import apply_noise  # noqa: E402
from strawberry_crate.core.placement_verifier import (  # noqa: E402
    NOT_FOUND,
    OCCUPIED,
    ROLLED,
    UNCERTAIN,
    Observation,
    PlacementVerifier,
    VerifierParams,
)
from test_height_map import CAM, CRATE, GRID, MAPPER  # noqa: E402
from synthetic_scene import berry_on, calyx_of, render_rgb  # noqa: E402

VER = PlacementVerifier(GRID)
RNG = np.random.default_rng(2026)
TARGET = 7  # 가운데 구역
CAM2 = CAM.with_pose(look_at(CAM.position + np.array([0.03, -0.02, 0.02]), (0.01, 0.0, 0.0)))  # 조금 다른 촬영 자세


def _c(zid):
    return GRID.zones[zid].center


def _points(cam, objs):
    rgb, depth, _ = render_rgb(cam, berries=objs, rng=RNG)
    pts = cam.backproject(spatial_median3(temporal_median([apply_noise(depth, rng=RNG) for _ in range(5)])))
    return pts, CrateSegmenter("hsv", cam, CRATE).segment(rgb)


_EMPTY_PTS, _EMPTY_SEG = _points(CAM, ())
PLANE = fit_floor_plane(_EMPTY_PTS, CRATE)
BIAS = MAPPER.zone_bias(_EMPTY_PTS, PLANE, CAM.position, _EMPTY_SEG.mask)


def _measure(objs, cam=CAM) -> Observation:
    pts, seg = _points(cam, objs)
    hm = MAPPER.compute(pts, PLANE, cam.position, seg.mask, BIAS)
    return observation_of(hm)


def _with_calyx(berries):
    out = []
    for b in berries:
        out += [b, calyx_of(b)]
    return out


EXISTING = [berry_on(*_c(2), 0.030, 0.040, 0.4), berry_on(*_c(4), 0.026, 0.030, 1.2),
            berry_on(*_c(12), 0.033, 0.045, 2.0)]
BEFORE = _measure(_with_calyx(EXISTING))


def _after(new, cam=CAM):
    return _measure(_with_calyx(EXISTING + list(new)), cam)


def test_berry_in_target_zone_is_occupied():
    r = VER.verify(BEFORE, _after([berry_on(*_c(TARGET), 0.030, 0.040, 0.7)]), TARGET)
    assert r.status == OCCUPIED and r.zone_id == TARGET and r.error_code == ""
    assert 5e-6 < r.rise_volume < 40e-6, r.rise_volume  # 딸기 하나 (높이맵 부피 약 15~25 cm³)
    x, y = _c(TARGET)
    assert abs(r.rise_xy[0] - x) < 0.010 and abs(r.rise_xy[1] - y) < 0.010


def test_small_berry_is_found():
    r = VER.verify(BEFORE, _after([berry_on(*_c(TARGET), 0.022, 0.025)]), TARGET)
    assert r.status == OCCUPIED, r.reason


def test_rolled_berry_reports_other_zone():
    r = VER.verify(BEFORE, _after([berry_on(*_c(8), 0.030, 0.040, 0.3)]), TARGET)
    assert r.status == ROLLED and r.zone_id == 8 and r.error_code == ""


def test_no_change_is_berry_dropped():
    r = VER.verify(BEFORE, _after([]), TARGET)
    assert r.status == NOT_FOUND and r.zone_id is None and r.error_code == BERRY_DROPPED
    assert r.rise_volume < VER.params.min_rise_volume


def test_stacked_berry_is_occupied():
    """목표 구역의 딸기 위에 얹혀도 칸 높이가 오르므로 찾는다."""
    x, y = _c(2)
    r = VER.verify(BEFORE, _after([berry_on(x + 0.004, y, 0.028, 0.035, 0.4, z_base=0.024)]), 2)
    assert r.status == OCCUPIED and r.zone_id == 2, r.reason


def test_berry_next_to_existing_is_occupied():
    """같은 구역의 기존 딸기 옆 바닥에 놓여 구역 최고 높이가 그대로여도 찾는다."""
    x, y = _c(12)
    r = VER.verify(BEFORE, _after([berry_on(x - 0.028, y + 0.022, 0.026, 0.030)]), 12)
    assert r.status == OCCUPIED and r.zone_id == 12, r.reason
    assert abs(r.rise[12]) < 0.008  # 구역 최고 높이는 거의 그대로


def test_different_camera_pose_still_works():
    """다음 딸기를 들고 왔을 때의 촬영 자세가 조금 달라도 격자 비교는 그대로 된다."""
    r = VER.verify(BEFORE, _after([berry_on(*_c(TARGET), 0.030, 0.040, 0.7)], CAM2), TARGET)
    assert r.status == OCCUPIED and r.zone_id == TARGET, r.reason
    r = VER.verify(BEFORE, _after([], CAM2), TARGET)
    assert r.status == NOT_FOUND, r.reason


def test_too_few_common_cells_is_uncertain():
    a = _after([berry_on(*_c(TARGET), 0.030, 0.040)])
    g = a.grid.copy()
    g[:, : g.shape[1] * 2 // 3] = np.nan  # 격자의 2/3가 가려짐
    r = VER.verify(BEFORE, Observation(a.zone_height, g, a.origin, a.bin_size), TARGET)
    assert r.status == UNCERTAIN and r.zone_id is None and r.common_ratio < 0.5


def test_bad_inputs_rejected():
    for bad in (-1, len(GRID.zones)):
        try:
            VER.verify(BEFORE, BEFORE, bad)
        except ValueError:
            continue
        raise AssertionError(f"구역 {bad}가 통과됨")
    try:
        VerifierParams(rise_threshold=0.0)
    except ValueError:
        return
    raise AssertionError("rise_threshold 0이 통과됨")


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
