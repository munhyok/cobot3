"""placement_verifier 단독 테스트 (설계 문서 8.5 ③).

T1(놓기 직전)·T2(놓은 뒤) 장면을 합성하고 D435 노이즈(k = 3) + 필터 + hsv 마스크 + 높이맵으로 측정한다.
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

from strawberry_crate.core.crate_segmenter import CrateSegmenter  # noqa: E402
from strawberry_crate.core.depth_filter import spatial_median3, temporal_median  # noqa: E402
from strawberry_crate.core.error_codes import BERRY_DROPPED, PLACEMENT_UNCERTAIN  # noqa: E402
from strawberry_crate.core.floor_plane import fit_floor_plane  # noqa: E402
from strawberry_crate.core.noise_model import apply_noise  # noqa: E402
from strawberry_crate.core.placement_verifier import (  # noqa: E402
    NOT_FOUND,
    OCCUPIED,
    QUARANTINED,
    ROLLED,
    UNCERTAIN,
    Observation,
    PlacementVerifier,
    VerifierParams,
    resolve,
)
from test_height_map import CAM, CRATE, GRID, MAPPER  # noqa: E402
from synthetic_scene import berry_on, calyx_of, render_rgb  # noqa: E402

SEG = CrateSegmenter("hsv", CAM, CRATE)
VER = PlacementVerifier(GRID)
RNG = np.random.default_rng(2026)
TARGET = 7  # 가운데 구역


def _c(zid):
    return GRID.zones[zid].center


def _observe(objs):
    rgb, depth, _ = render_rgb(CAM, berries=objs, rng=RNG)
    pts = CAM.backproject(spatial_median3(temporal_median([apply_noise(depth, rng=RNG) for _ in range(5)])))
    seg = SEG.segment(rgb)
    return pts, seg


_EMPTY_PTS, _EMPTY_SEG = _observe(())
PLANE = fit_floor_plane(_EMPTY_PTS, CRATE)
BIAS = MAPPER.zone_bias(_EMPTY_PTS, PLANE, CAM.position, _EMPTY_SEG.mask)


def _measure(objs) -> Observation:
    pts, seg = _observe(objs)
    hm = MAPPER.compute(pts, PLANE, CAM.position, seg.mask, BIAS)
    return Observation(hm.zone_height, seg.mask, pts)


def _with_calyx(berries):
    out = []
    for b in berries:
        out += [b, calyx_of(b)]
    return out


EXISTING = [berry_on(*_c(2), 0.030, 0.040, 0.4), berry_on(*_c(4), 0.026, 0.030, 1.2),
            berry_on(*_c(12), 0.033, 0.045, 2.0)]
BEFORE = _measure(_with_calyx(EXISTING))


def test_placed_in_target_is_occupied():
    after = _measure(_with_calyx(EXISTING + [berry_on(*_c(TARGET), 0.028, 0.036, 0.7)]))
    r = VER.verify(BEFORE, after, TARGET)
    assert r.status == OCCUPIED and r.zone_id == TARGET and not r.stacked, r
    assert r.depth_zone == r.instance_zone == TARGET and r.new_pixels >= 300


def test_rolled_to_neighbor():
    after = _measure(_with_calyx(EXISTING + [berry_on(*_c(8), 0.030, 0.034, 0.2)]))
    r = VER.verify(BEFORE, after, TARGET)
    assert r.status == ROLLED and r.zone_id == 8, r


def test_nothing_new_is_not_found():
    after = _measure(_with_calyx(EXISTING))  # 같은 장면, 새 노이즈
    r = VER.verify(BEFORE, after, TARGET)
    assert r.status == NOT_FOUND and r.zone_id is None and r.error_code == BERRY_DROPPED, r
    assert np.nanmax(np.abs(r.rise)) < 0.011


def test_berry_touching_existing_one_is_still_found():
    """구역 6 오른쪽 끝의 딸기에 붙여 놓음 → hsv에서는 한 덩어리지만 새 픽셀로 잡힘."""
    x6, y6 = _c(6)
    x7, y7 = _c(TARGET)
    old = berry_on(x6 + 0.030, y6, 0.022)
    new = berry_on(x7 - 0.032, y7, 0.034)
    before = _measure([old])
    after = _measure([old, new])
    _, seg = _observe([old, new])
    assert seg.n_instances == 1  # 실제로 한 덩어리로 합쳐지는 상황인지
    r = VER.verify(before, after, TARGET)
    assert r.status == OCCUPIED and r.zone_id == TARGET, r


def test_stacked_on_existing_berry():
    x7, y7 = _c(TARGET)
    bottom = berry_on(x7, y7, 0.030, 0.040)
    top = berry_on(x7 + 0.002, y7, 0.024, 0.030, z_base=0.024)
    before = _measure([bottom])
    after = _measure([bottom, top])
    r = VER.verify(before, after, TARGET)
    assert r.status == OCCUPIED and r.zone_id == TARGET, r
    assert r.depth_zone == TARGET and r.rise[TARGET] >= 0.011


def test_signals_disagree_is_uncertain():
    after_depth = _measure(_with_calyx(EXISTING + [berry_on(*_c(TARGET), 0.030)]))
    after_mask = _measure(_with_calyx(EXISTING + [berry_on(*_c(13), 0.030)]))
    mixed = Observation(after_depth.zone_height, after_mask.mask, after_mask.points)
    r = VER.verify(BEFORE, mixed, TARGET)
    assert r.status == UNCERTAIN and r.depth_zone == TARGET and r.instance_zone == 13, r


def test_second_berry_beside_existing_one():
    """옆자리 (I3): 구역 7의 큰 딸기 옆 바닥에 더 낮은 딸기 → 구역 최고 높이는 그대로지만 OCCUPIED + side."""
    x7, y7 = _c(TARGET)
    old = berry_on(x7, y7 - 0.022, 0.034, 0.040)
    new = berry_on(x7, y7 + 0.025, 0.026, 0.032)
    before = _measure(_with_calyx(EXISTING + [old]))
    after = _measure(_with_calyx(EXISTING + [old, new]))
    r = VER.verify(before, after, TARGET)
    assert r.depth_zone is None and r.instance_zone == TARGET, r  # 실제로 깊이 신호가 없는 상황인지
    assert r.status == OCCUPIED and r.zone_id == TARGET and r.side and not r.stacked, r
    assert r.local_rise is not None and r.local_rise >= 0.011, r.local_rise
    # 끄면 I3 이전과 같음
    strict = PlacementVerifier(GRID, VerifierParams(allow_side=False))
    assert strict.verify(before, after, TARGET).status == UNCERTAIN


def test_second_berry_rolls_beside_berry_in_other_zone():
    """목표 7에 놓았는데 이미 딸기가 있는 구역 8의 옆자리로 굴러감 → ROLLED 8 (격리 아님)."""
    x8, y8 = _c(8)
    old = berry_on(x8, y8 - 0.022, 0.034, 0.040)
    new = berry_on(x8, y8 + 0.025, 0.026, 0.032)
    before = _measure(_with_calyx(EXISTING + [old]))
    after = _measure(_with_calyx(EXISTING + [old, new]))
    r = VER.verify(before, after, TARGET)
    assert r.status == ROLLED and r.zone_id == 8 and r.side, r


# ---------------------------------------------------------------------------
# 규칙 단위 테스트 (렌더링 없이 작은 배열로)

def _obs(heights, mask_block=None, xy=(0.0, 0.0)):
    mask = np.zeros((60, 60), bool)
    if mask_block is not None:
        r0, c0 = mask_block
        mask[r0:r0 + 20, c0:c0 + 20] = True
    pts = np.zeros((60, 60, 3))
    pts[..., 0], pts[..., 1] = xy
    return Observation(np.asarray(heights, float), mask, pts)


def test_stacked_rule_and_switch():
    h0 = np.zeros(15)
    h0[TARGET] = 0.030
    h1 = h0.copy()
    h1[TARGET] = 0.055
    before = _obs(h0, (10, 10), _c(TARGET))
    after = _obs(h1, (10, 10), _c(TARGET))  # 새 픽셀 없음
    r = VER.verify(before, after, TARGET)
    assert r.status == OCCUPIED and r.stacked and r.instance_zone is None
    strict = PlacementVerifier(GRID, VerifierParams(allow_stacked=False))
    assert strict.verify(before, after, TARGET).status == UNCERTAIN
    # 목표 구역이 T1에 비어 있었으면 쌓임 예외가 아님
    h0e, h1e = np.zeros(15), np.zeros(15)
    h1e[TARGET] = 0.030
    assert VER.verify(_obs(h0e), _obs(h1e), TARGET).status == UNCERTAIN


def test_side_rule_needs_local_height_rise():
    """새 픽셀은 있는데 깊이 신호가 없을 때: 그 자리 높이가 올라야 옆자리, 아니면 UNCERTAIN."""
    h = np.zeros(15)
    h[TARGET] = 0.030  # 구역 최고 높이는 그대로
    before = _obs(h, None, _c(TARGET))
    flat = _obs(h, (20, 20), _c(TARGET))  # 색만 바뀜 (점 z = 0 그대로)
    r = VER.verify(before, flat, TARGET)
    assert r.status == UNCERTAIN and r.local_rise == 0.0 and not r.side, r
    raised = _obs(h, (20, 20), _c(TARGET))
    raised.points[20:40, 20:40, 2] = 0.020
    r = VER.verify(before, raised, TARGET)
    assert r.status == OCCUPIED and r.side and abs(r.local_rise - 0.020) < 1e-9, r
    low = _obs(h, (20, 20), _c(TARGET))
    low.points[20:40, 20:40, 2] = 0.010  # 11 mm 미만
    assert VER.verify(before, low, TARGET).status == UNCERTAIN
    # 유효 픽셀 부족 (T2 깊이 없음) → 판단 안 함
    holes = _obs(h, (20, 20), _c(TARGET))
    holes.points[20:40, 20:40, 2] = np.nan
    holes.points[20:22, 20:40, 2] = 0.020  # 40 px < 50
    r = VER.verify(before, holes, TARGET)
    assert r.status == UNCERTAIN and r.local_rise is None, r
    # 깊이가 다른 구역을 가리키면 옆자리 예외를 쓰지 않음
    h2 = h.copy()
    h2[13] = 0.030
    r = VER.verify(before, Observation(h2, raised.mask, raised.points), TARGET)
    assert r.status == UNCERTAIN and r.depth_zone == 13 and r.local_rise is None, r


def test_unknown_zone_is_excluded_from_depth_signal():
    h0 = np.zeros(15)
    h0[TARGET] = np.nan
    h1 = np.zeros(15)
    h1[TARGET] = 0.030
    before = _obs(h0)
    after = _obs(h1, (20, 20), _c(TARGET))
    r = VER.verify(before, after, TARGET)
    assert np.isnan(r.rise[TARGET]) and r.depth_zone is None and r.instance_zone == TARGET
    assert r.status == UNCERTAIN


def test_small_new_blob_is_ignored():
    before = _obs(np.zeros(15))
    after = _obs(np.zeros(15))
    after.mask[5:15, 5:15] = True  # 100 px < 150
    assert VER.instance_signal(before.mask, after.mask, after.points) == (None, 100)


def test_zone_of_xy():
    for z in GRID.zones:
        assert VER.zone_of_xy(*z.center) == z.id
    assert VER.zone_of_xy(0.27, 0.17) == 14  # 측정 창 밖 (벽 근처) → 가장 가까운 구역
    assert VER.zone_of_xy(-0.27, -0.17) == 0


def test_resolve_rules():
    h0 = np.zeros(15)
    h1 = np.zeros(15)
    h1[TARGET] = 0.030
    unc = VER.verify(_obs(h0), _obs(h1, (20, 20), _c(13)), TARGET)
    ok = VER.verify(_obs(h0), _obs(h1, (20, 20), _c(TARGET)), TARGET)
    assert unc.status == UNCERTAIN and ok.status == OCCUPIED
    assert resolve(ok) is ok and resolve(unc) is unc
    again = resolve(unc, ok)
    assert again.status == OCCUPIED and again.retried
    q = resolve(unc, unc)
    assert q.status == QUARANTINED and q.zone_id == TARGET and q.error_code == PLACEMENT_UNCERTAIN and q.retried


def test_invalid_inputs_rejected():
    good = _obs(np.zeros(15))
    bad = [
        lambda: VER.verify(good, good, 15),
        lambda: VER.verify(good, _obs(np.zeros(3)), 0),
        lambda: VER.instance_signal(good.mask, np.zeros((5, 5), bool), good.points),
        lambda: VerifierParams(rise_threshold=0),
        lambda: VerifierParams(min_new_pixels=0),
        lambda: VerifierParams(side_min_valid_px=0),
        lambda: VER.local_rise(good.mask, good.points, np.zeros((5, 5, 3))),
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
