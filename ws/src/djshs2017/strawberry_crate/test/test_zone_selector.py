"""zone_selector 단독 테스트 (설계 문서 9.4, 9.5).

높이맵 없이 임의의 구역 높이 배열을 넣어 확인한다. zone_grid만 쓴다.
    python3 test/test_zone_selector.py      # pytest 없이 실행
    python3 -m pytest test/test_zone_selector.py -q
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import numpy as np  # noqa: E402
import yaml  # noqa: E402

from strawberry_crate.core.types import CrateGeometry, GripperFootprint  # noqa: E402
from strawberry_crate.core.zone_grid import generate_zone_grid  # noqa: E402
from strawberry_crate.core.zone_selector import (  # noqa: E402
    FULL,
    FULL_HEIGHT,
    NEIGHBOR_TOO_HIGH,
    QUARANTINED,
    RESERVED,
    SELECTED,
    UNCERTAIN,
    UNKNOWN,
    ZONE_COUNT_FULL,
    SelectorParams,
    ZoneSelector,
    params_from_config,
)

NAN = float("nan")
GRID = generate_zone_grid(CrateGeometry(0.570, 0.370, 0.100), GripperFootprint(0.0736, 0.0428))
N = len(GRID.zones)  # 15


def _robot_a(params=None):
    return ZoneSelector.for_robot(GRID, camera_side=1, arm_side=-1, params=params)


def _flat(h):
    return [h] * N


def _collision_from_heights(heights):
    """구역 충돌 창과 겹치는 모든 구역의 높이 최댓값 (높이맵 대신 쓰는 근사)."""
    out = []
    for z in GRID.zones:
        out.append(max(heights[o.id] for o in GRID.zones if z.collision.overlaps(o.cell)))
    return out


def test_derived_values_match_design():
    p = SelectorParams()
    assert abs(p.max_neighbor_excess - 0.0685) < 1e-12
    assert abs(p.tcp_offset - 0.090) < 1e-12
    assert abs(p.full_threshold - 0.034) < 1e-12


def test_empty_crate_starts_at_first_in_fill_order():
    r = _robot_a().select(_flat(0.0), _flat(0.0))
    assert (r.status, r.zone_id) == (SELECTED, 4)  # 9.3 표 1번 = (+0.18, −0.09)
    assert r.place_point == (0.18, -0.09, 0.0) and abs(r.tcp_height - 0.09) < 1e-12
    assert r.open_axis == "x" and len(r.tie_set) == N and not r.reasons
    rb = ZoneSelector.for_robot(GRID, camera_side=1, arm_side=1).select(_flat(0.0), _flat(0.0))
    assert rb.zone_id == 0  # 로봇 B는 팔이 +X → (−0.18, −0.09)부터


def test_lowest_zone_wins():
    h = _flat(0.030)
    h[7] = 0.010
    r = _robot_a().select(h, _collision_from_heights(h))
    assert r.zone_id == 7 and r.tie_set == (7,)


def test_tie_within_delta_uses_fill_order():
    h = _flat(0.030)
    h[7], h[4] = 0.012, 0.017  # 차이 5 mm → 동률, 순서가 빠른 4
    assert _robot_a().select(h, _collision_from_heights(h)).zone_id == 4
    h[4] = 0.0171  # 5 mm 초과 → 최저인 7
    assert _robot_a().select(h, _collision_from_heights(h)).zone_id == 7


def test_full_threshold_boundary():
    h = _flat(0.034)
    h[2] = 0.0339
    r = _robot_a().select(h, _flat(0.034))
    assert r.zone_id == 2 and r.reasons[4] == FULL_HEIGHT
    h[2] = 0.034
    assert _robot_a().select(h, _flat(0.034)).status == FULL


def test_neighbor_too_high_boundary():
    h = _flat(0.030)
    h[4] = 0.0
    c = _flat(0.030)
    c[4] = 0.0685  # 정확히 허용 한계 → 고름
    assert _robot_a().select(h, c).zone_id == 4
    c[4] = 0.0686
    r = _robot_a().select(h, c)
    assert r.reasons[4] == NEIGHBOR_TOO_HIGH and r.zone_id != 4


def test_reason_priority_and_recording():
    h = _flat(0.010)
    c = _flat(0.010)
    h[0], h[1], h[2] = 0.050, NAN, 0.050
    c[3] = NAN
    r = _robot_a().select(h, c, reserved=[5, 2], quarantined=[6, 0])
    assert r.reasons[0] == QUARANTINED  # 격리가 가득 참보다 먼저
    assert r.reasons[2] == RESERVED  # 예약이 가득 참보다 먼저
    assert r.reasons[1] == UNKNOWN and r.reasons[3] == UNKNOWN
    assert r.reasons[5] == RESERVED and r.reasons[6] == QUARANTINED
    assert r.zone_id not in r.reasons and r.status == SELECTED


def test_full_vs_uncertain():
    h = _flat(0.050)
    assert _robot_a().select(h, h).status == FULL
    # 격리 구역은 FULL 판단을 막지 않음
    assert _robot_a().select(h, h, quarantined=[3]).status == FULL
    # 이웃 조건만으로 막혀도 FULL (다시 재도 바뀌지 않음)
    h2 = _flat(0.050)
    h2[7] = 0.0
    r = _robot_a().select(h2, _collision_from_heights(h2))
    assert r.zone_id == 7  # 이웃 0.050 → 차이 50 mm ≤ 68.5 mm라 고를 수 있음
    c = _flat(0.050)
    c[7] = 0.080
    assert _robot_a().select(h2, c).status == FULL
    # UNKNOWN이나 예약 중 구역이 있으면 UNCERTAIN (재측정)
    h3 = _flat(0.050)
    h3[9] = NAN
    assert _robot_a().select(h3, _flat(0.050)).status == UNCERTAIN
    assert _robot_a().select(h, h, reserved=[9]).status == UNCERTAIN


def test_capped_zones_are_excluded():
    """구역당 딸기 개수 상한 (I3): 장부가 넘긴 구역은 높이와 관계없이 제외, 전부 상한이면 FULL."""
    sel = _robot_a()
    h = _flat(0.025)  # 누운 딸기 한 층: 높이 기준 34 mm 미만이라 높이로는 가득 차지 않음
    first = sel.order[0]
    r = sel.select(h, h, capped=[first])
    assert r.status == SELECTED and r.zone_id == sel.order[1] and r.reasons[first] == ZONE_COUNT_FULL
    assert first not in r.candidates and len(r.candidates) == N - 1
    assert sel.select(h, h, capped=range(N)).status == FULL
    # 상한 구역은 기다려도 풀리지 않음: 예약 중이어도 FULL, 나머지가 UNKNOWN이면 UNCERTAIN
    assert sel.select(h, h, capped=range(N), reserved=[3]).status == FULL
    h2 = _flat(0.025)
    h2[4] = NAN
    assert sel.select(h2, h2, capped=[z for z in range(N) if z != 4]).status == UNCERTAIN
    # 격리가 먼저
    assert sel.select(h, h, capped=[2], quarantined=[2]).reasons[2] == QUARANTINED
    try:
        sel.select(h, h, capped=[N])
    except ValueError:
        return
    raise AssertionError("없는 구역 id를 받아들임")


def test_negative_height_clamped_in_place_point():
    h = _flat(0.020)
    h[4] = -0.002
    r = _robot_a().select(h, _flat(0.020))
    assert r.zone_id == 4 and r.place_point[2] == 0.0 and abs(r.tcp_height - 0.09) < 1e-12


def test_invalid_inputs_rejected():
    sel = _robot_a()
    bad_calls = [
        lambda: sel.select(_flat(0.0)[:-1], _flat(0.0)),
        lambda: sel.select(_flat(0.0), _flat(0.0), reserved=[99]),
        lambda: ZoneSelector(GRID, list(range(N - 1))),
        lambda: ZoneSelector(GRID, list(range(N)), SelectorParams(h_full=0.095)),  # 깊이 0.100 − 0.010 초과
        lambda: SelectorParams(h_full=0.030),  # 딸기 최대 높이보다 작음
        lambda: SelectorParams(tie_delta=-0.001),
    ]
    for call in bad_calls:
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 입력을 받아들임")


def test_config_file_matches_defaults():
    cfg = yaml.safe_load((PKG_ROOT / "config" / "zone_selector.yaml").read_text(encoding="utf-8"))
    assert params_from_config(cfg) == SelectorParams()
    assert params_from_config({"h_full_m": 0.04}).h_full == 0.04
    assert cfg["robots"]["robot_a"]["arm_side"] == -1 and cfg["robots"]["robot_b"]["arm_side"] == 1


def test_two_layer_fill_until_full():
    """빈 상자부터 딸기(높이 22~36 mm)를 고른 구역에 쌓아 FULL까지 채운다."""
    for seed in range(20):
        rng = np.random.default_rng(seed)
        sel = _robot_a()
        h = _flat(0.0)
        placed = 0
        while True:
            r = sel.select(h, _collision_from_heights(h))
            assert NEIGHBOR_TOO_HIGH not in r.reasons.values(), "정상 적재에서 이웃 조건이 걸림"
            if r.status == FULL:
                break
            assert r.status == SELECTED
            h[r.zone_id] += rng.uniform(0.022, 0.036)
            placed += 1
            assert placed <= 2 * N
        assert max(h) <= sel.params.h_full + 1e-9, f"h_full 초과 {max(h):.4f}"
        assert min(h) >= 0.022  # 모든 구역에 하나 이상
        assert N <= placed <= 2 * N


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
    assert not math.isnan(0.0)
    sys.exit(_run_all())
