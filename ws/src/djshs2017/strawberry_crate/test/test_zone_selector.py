"""zone_selector 단독 테스트 (2026-12-12 규칙: 채움 비율이 가장 낮은 구역, 구역 중심에 놓기).

높이맵 없이 임의의 구역 최고 높이·평균 높이 배열을 넣어 확인한다. zone_grid만 쓴다.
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

import yaml  # noqa: E402

from strawberry_crate.core.types import CrateGeometry, GripperFootprint  # noqa: E402
from strawberry_crate.core.zone_grid import generate_zone_grid  # noqa: E402
from strawberry_crate.core.zone_selector import (  # noqa: E402
    CRATE_FILL,
    FULL,
    FULL_FILL,
    FULL_HEIGHT,
    OVER_RIM,
    QUARANTINED,
    RESERVED,
    SELECTED,
    UNCERTAIN,
    UNKNOWN,
    SelectorParams,
    ZoneSelector,
    params_from_config,
)

NAN = float("nan")
# 실제 상자(바닥 455 × 280, 깊이 77 = 림 윗면) + 놓을 때 벌린 커터 그리퍼
GRID = generate_zone_grid(CrateGeometry(0.455, 0.280, 0.077), GripperFootprint(0.035, 0.030))
N = len(GRID.zones)


def _robot_a(params=None):
    """계산하기 쉽게 채움 비율 1.0 = 평균 높이 30 mm로 둔다 (기본값은 36 mm)."""
    return ZoneSelector.for_robot(GRID, camera_side=1, arm_side=-1,
                                  params=params or SelectorParams(fill_ref_height=0.030))


def _flat(v):
    return [v] * N


def test_real_crate_gives_15_zones():
    assert N == 15 and GRID.n_cols == 5 and GRID.n_rows == 3


def test_grasp_height_rule():
    p = SelectorParams()  # 니퍼 팁: 패드 중심 아래 32 mm + 여유 10 mm = 42 mm > 30 mm
    assert abs(p.grasp_offset - 0.042) < 1e-12
    assert abs(p.grasp_height(0.020) - 0.062) < 1e-12
    assert abs(p.grasp_height(-0.003) - 0.042) < 1e-12  # 음수 높이는 0으로
    assert abs(p.grasp_height(NAN) - (0.040 + 0.042)) < 1e-12  # 모르면 한 층이 찬 높이 기준
    q = SelectorParams(tool_below_grasp=0.013)  # 니퍼 없음: 사용자 결정 30 mm 그대로
    assert abs(q.grasp_offset - 0.030) < 1e-12


def test_config_file_loads():
    cfg = yaml.safe_load((PKG_ROOT / "config" / "zone_selector.yaml").read_text(encoding="utf-8"))
    p = params_from_config(cfg)
    assert p.zone_full_height == 0.065 and p.grasp_clearance == 0.030 and p.blind_per_zone == 4
    assert p.fill_ref_height == 0.036 and p.over_rim_tolerance == 0.0 and p.blind_zone_height == 0.040
    assert params_from_config(None) == SelectorParams()


def test_empty_crate_picks_first_in_fill_order():
    sel = _robot_a()
    r = sel.select(_flat(0.0), _flat(0.0))
    assert r.status == SELECTED and r.zone_id == sel.order[0] and not r.blind
    x, y = GRID.zones[r.zone_id].center
    assert r.place_point == (x, y, 0.0)  # 항상 구역 중심
    assert r.tie_set == sel.order and r.candidates == sel.order


def test_lowest_fill_ratio_wins_over_lowest_height():
    """최고 높이는 낮지만 넓게 찬 구역보다, 구석에 높은 딸기 하나만 있는 덜 찬 구역을 고른다."""
    sel = _robot_a()
    h, m = _flat(0.030), _flat(0.020)
    h[4], m[4] = 0.034, 0.006  # 높이는 가장 높지만 평균은 가장 낮음
    r = sel.select(h, m)
    assert r.zone_id == 4 and abs(r.fill_ratio - 0.2) < 1e-9
    assert abs(r.grasp_height - (0.034 + 0.042)) < 1e-9


def test_tie_uses_fill_order():
    sel = _robot_a()
    m = _flat(0.015)
    m[sel.order[5]] = 0.0140  # 차이 0.033 → 동률 폭 0.05 안
    r = sel.select(_flat(0.030), m)
    assert r.zone_id == sel.order[0] and len(r.tie_set) == N
    m[sel.order[5]] = 0.012  # 차이 0.1 → 이 구역이 단독 최저
    r = sel.select(_flat(0.030), m)
    assert r.zone_id == sel.order[5] and r.tie_set == (sel.order[5],)


def test_zone_full_by_height_or_fill():
    sel = _robot_a()
    h, m = _flat(0.020), _flat(0.010)
    h[0] = 0.065  # 최고 높이 기준
    m[1] = 0.030  # 채움 비율 1.0
    r = sel.select(h, m)
    assert r.reasons[0] == FULL_HEIGHT and r.reasons[1] == FULL_FILL
    assert 0 not in r.candidates and 1 not in r.candidates and len(r.candidates) == N - 2


def test_all_zones_full_means_crate_full():
    sel = _robot_a()
    assert sel.select(_flat(0.066), _flat(0.010)).status == FULL
    assert sel.select(_flat(0.064), _flat(0.010)).status == SELECTED  # 이전 기준(40 mm)을 넘어도 계속 놓는다
    assert sel.select(_flat(0.030), _flat(0.031)).status == FULL


def test_excluded_zones_and_uncertain():
    sel = _robot_a()
    h, m = _flat(0.0), _flat(0.0)
    unk = sel.order[2]
    h[unk] = NAN
    r = sel.select(h, m, reserved=[sel.order[0]], quarantined=[sel.order[1]])
    assert r.reasons[sel.order[0]] == RESERVED and r.reasons[sel.order[1]] == QUARANTINED and r.reasons[unk] == UNKNOWN
    assert r.zone_id == sel.order[3]
    # 남은 구역이 전부 가득 찼고 UNKNOWN이 하나 있으면 FULL이 아니라 UNCERTAIN
    h2 = _flat(0.070)
    h2[3] = NAN
    assert sel.select(h2, m).status == UNCERTAIN
    assert sel.select(_flat(0.070), m, reserved=[2]).status == UNCERTAIN
    assert sel.select(_flat(0.070), m, quarantined=[2]).status == FULL


def test_rolled_berry_changes_next_choice():
    """구역 a에 놓은 딸기가 b로 굴러가면 다음 선택에서 a가 다시 덜 찬 구역이 된다 (개수 장부 없이)."""
    sel = _robot_a()
    a, b = sel.order[0], sel.order[1]
    m = _flat(0.0)
    m[b] = 0.006  # a에 놓았지만 b에서 발견됨
    assert sel.select(_flat(0.0), m).zone_id == a


def test_blind_round_robin():
    sel = _robot_a()
    picks = [sel.select_blind(k).zone_id for k in range(2 * N)]
    assert picks[:N] == list(sel.order) and picks[N:] == list(sel.order)
    r = sel.select_blind(0)
    assert r.blind and math.isnan(r.fill_ratio) and r.place_point[2] == 0.0
    assert abs(r.grasp_height - (0.040 + 0.042)) < 1e-12  # 높이를 모르므로 가장 높게
    assert sel.select_blind(0, reserved=[sel.order[0]]).zone_id == sel.order[1]
    assert sel.select_blind(N * 4).status == FULL  # 구역당 4개까지만
    assert sel.select_blind(0, quarantined=list(sel.order)).status == FULL


def test_crate_fill_is_mean_of_clipped_zone_ratios():
    sel = _robot_a()
    m = _flat(0.015)  # 0.5
    m[0] = 0.060  # 2.0 → 1.0으로 자름
    m[1] = NAN  # 제외
    want = (0.5 * (N - 2) + 1.0) / (N - 1)
    assert abs(sel.crate_fill(m) - want) < 1e-9
    assert math.isnan(sel.crate_fill(_flat(NAN)))
    assert sel.capacity == N * 6


def test_full_height_must_fit_crate_depth():
    try:
        _robot_a(SelectorParams(zone_full_height=0.070))  # 0.077 − 0.010 = 0.067 초과
    except ValueError:
        return
    raise AssertionError("상자 깊이 0.077 − 0.010보다 높은 zone_full_height가 통과됨")


def test_fill_simulation_ends_with_crate_full():
    """딸기 하나가 구역 평균 높이를 6 mm, 최고 높이를 최대 34 mm까지 올린다고 보고 끝까지 채운다."""
    sel = _robot_a()
    h, m = _flat(0.0), _flat(0.0)
    placed = 0
    while True:
        r = sel.select(h, m)
        if r.status != SELECTED:
            break
        z = r.zone_id
        m[z] += 0.006
        h[z] = min(0.030 + 0.004 * (m[z] / 0.006 - 1), 0.039) if m[z] > 0 else 0.0
        placed += 1
        assert placed < 1000
    assert r.status == FULL and placed == N * 5  # 6 mm × 5 = 30 mm = 채움 비율 1.0
    assert max(m) - min(m) < 1e-9  # 고르게 채워짐


def test_over_rim_means_crate_full():
    """어느 구역이든 최고 높이가 림 윗면(상자 깊이 77 mm)을 넘으면, 빈 구역이 남아 있어도 상자 가득 참."""
    sel = _robot_a()
    h, m = _flat(0.0), _flat(0.0)
    h[7] = 0.077  # 림과 같은 높이: 그 구역만 가득 참
    r = sel.select(h, m)
    assert r.status == SELECTED and r.reasons[7] == FULL_HEIGHT
    h[7] = 0.078
    r = sel.select(h, m)
    assert r.status == FULL and r.reasons == {7: OVER_RIM} and r.zone_id is None
    # 격리·예약 구역이 넘어도 같다. 높이를 모르는 구역은 넘은 것으로 보지 않는다
    assert sel.select(h, m, quarantined=[7]).status == FULL and sel.select(h, m, reserved=[7]).status == FULL
    h[7] = NAN
    assert sel.select(h, m).status == SELECTED
    # 측정 오차만큼 허용하도록 바꿀 수 있다
    tol = _robot_a(SelectorParams(over_rim_tolerance=0.005))
    h[7] = 0.080
    assert tol.select(h, m).status == SELECTED
    h[7] = 0.083
    assert tol.select(h, m).status == FULL


def _crate_ratio(ratio):
    return _robot_a(SelectorParams(fill_ref_height=0.030, crate_full_ratio=ratio))


def test_crate_full_ratio_below_threshold_keeps_selecting():
    """상자 채움 비율 0.79 < 0.80 → 계속 놓는다 (구역 평균 23.7 mm ÷ 30 mm)."""
    sel = _crate_ratio(0.80)
    means = _flat(0.0237)
    assert abs(sel.crate_fill(means) - 0.79) < 1e-9
    r = sel.select(_flat(0.040), means)
    assert r.status == SELECTED and len(r.candidates) == N


def test_crate_full_ratio_reached_means_crate_full():
    """상자 채움 비율 ≥ 0.80이면 구역이 아직 가득 차지 않았어도 상자 가득 참 (CRATE_FILL)."""
    sel = _crate_ratio(0.80)
    r = sel.select(_flat(0.040), _flat(0.024))  # 정확히 0.80, 구역 최고 40 mm < 65 mm
    assert r.status == FULL and r.zone_id is None
    assert r.reasons == {z: CRATE_FILL for z in range(N)}
    # 고르지 않게 찬 경우: 10구역 1.0(잘림) + 5구역 0.4 → 평균 0.80
    means = [0.045] * 10 + [0.012] * 5
    assert abs(sel.crate_fill(means) - 0.80) < 1e-9
    assert sel.select(_flat(0.040), means).status == FULL
    # 림 초과가 먼저: 이유는 OVER_RIM
    heights = _flat(0.040)
    heights[7] = 0.080
    assert sel.select(heights, _flat(0.024)).reasons == {7: OVER_RIM}


def test_crate_full_ratio_zero_is_off():
    """0(기본값)이면 예전과 같다: 채움 비율 0.95여도 후보가 있으면 고른다."""
    assert SelectorParams().crate_full_ratio == 0.0
    heights, means = _flat(0.040), _flat(0.0285)
    off, on = _crate_ratio(0.0).select(heights, means), _crate_ratio(0.80).select(heights, means)
    assert off.status == SELECTED and on.status == FULL
    assert off == _robot_a().select(heights, means)
    try:
        SelectorParams(crate_full_ratio=1.2)
    except ValueError:
        pass
    else:
        raise AssertionError("crate_full_ratio > 1인데 오류가 없음")


def test_crate_full_ratio_ignores_unknown_zones():
    """모르는 구역(NaN)은 빼고 계산한다. 전부 모르면 가득 참이 아니라 UNCERTAIN."""
    sel = _crate_ratio(0.80)
    heights, means = _flat(0.040), _flat(0.027)  # 아는 구역 0.90
    for z in (0, 1, 2):
        heights[z] = means[z] = NAN
    r = sel.select(heights, means)
    assert r.status == FULL and r.reasons[0] == CRATE_FILL
    means = _flat(0.012)  # 아는 구역 0.40 → 계속 놓는다
    for z in (0, 1, 2):
        means[z] = NAN
    r = sel.select(heights, means)
    assert r.status == SELECTED and r.reasons == {0: UNKNOWN, 1: UNKNOWN, 2: UNKNOWN}
    assert sel.select(_flat(NAN), _flat(NAN)).status == UNCERTAIN


def test_config_crate_full_ratio():
    cfg = yaml.safe_load((PKG_ROOT / "config" / "zone_selector.yaml").read_text(encoding="utf-8"))
    assert params_from_config(cfg).crate_full_ratio == 0.95


def test_default_criteria_fill_two_layers():
    """기본값(최고 65 mm, 평균 36 mm): 상자 모델의 25 % 상자에는 더 놓고, 50 % 상자에서 가득 참."""
    sel = ZoneSelector.for_robot(GRID, camera_side=1, arm_side=-1)
    assert sel.select(_flat(0.050), _flat(0.017)).status == SELECTED  # 25 % 상자: 평균 17, 최고 48~52 mm
    assert sel.select(_flat(0.064), _flat(0.035)).status == SELECTED
    assert sel.select(_flat(0.064), _flat(0.036)).status == FULL  # 50 % 상자: 평균 36 mm
    assert sel.select(_flat(0.065), _flat(0.030)).status == FULL
    assert sel.capacity == 90
    # 딸기 하나가 구역 평균 높이를 6 mm 올린다고 보면 구역당 6개 = 90개에서 가득 참
    h, m = _flat(0.0), _flat(0.0)
    placed = 0
    while True:
        r = sel.select(h, m)
        if r.status != SELECTED:
            break
        m[r.zone_id] += 0.006
        h[r.zone_id] = min(0.030 + 0.006 * (m[r.zone_id] / 0.006 - 1), 0.064)
        placed += 1
        assert placed < 1000
    assert r.status == FULL and placed == N * 6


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
