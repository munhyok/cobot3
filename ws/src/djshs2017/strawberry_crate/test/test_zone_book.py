"""zone_book 단독 테스트 (설계 7.1 #1·#2, 9.4): 높이맵 구역 예약 장부 (v3 ReserveSlot 의미).

높이맵 대신 구역 높이 배열을 직접 넣는다. 시계는 가짜 시계.
    python3 test/test_zone_book.py
    python3 -m pytest test/test_zone_book.py -q
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import yaml  # noqa: E402

from strawberry_crate.core.error_codes import HEIGHTMAP_UNCERTAIN  # noqa: E402
from strawberry_crate.core.types import CrateGeometry, GripperFootprint  # noqa: E402
from strawberry_crate.core.zone_book import (  # noqa: E402
    ACTIVE,
    CRATE_FULL,
    CRATE_MISMATCH,
    EMPTY,
    FULL,
    HEIGHTMAP_STALE,
    OCCUPIED,
    QUARANTINED,
    REQUEST_ID_CONFLICT,  # noqa: F401  (노드에서 씀)
    RESERVATION_EXPIRED,
    TOKEN_INVALID,
    ZONE_NOT_ELIGIBLE,
    BookParams,
    RequestCache,
    ZoneBook,
    book_params_from_config,
    map_view,
)
from strawberry_crate.core.zone_grid import generate_zone_grid  # noqa: E402
from strawberry_crate.core.zone_selector import ZoneSelector  # noqa: E402

GRID = generate_zone_grid(CrateGeometry(0.570, 0.370, 0.100), GripperFootprint(0.0736, 0.0428))
N = len(GRID.zones)
CRATE = "crate-001"


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


def _map(clock, heights, reason="PRE_SELECT", crate=CRATE, valid=True, uncertain=False, unknown=(), dt=0.0,
         means=None):
    """means(구역 평균 높이)를 안 주면 최고 높이의 1/5로 둔다 (딸기 하나 = 최고 20 mm, 평균 4 mm 근사)."""
    state = [1 if i in unknown else 0 for i in range(N)]
    means = [v / 5 for v in heights] if means is None else means
    return map_view(clock() + dt, crate, reason, valid, uncertain, heights, means, state, GRID.grid_hash)


def _book(clock=None, **kw):
    clock = clock or Clock()
    seq = iter(range(10_000))
    book = ZoneBook("robot_a", ZoneSelector.for_robot(GRID, 1, -1), clock, BookParams(**kw),
                    token_factory=lambda: f"tok{next(seq)}")
    book.update_map(_map(clock, [0.0] * N, reason="BASELINE"))
    return book, clock


def _tick(clock, s=1.0):
    clock.t += s


def test_reserve_lowest_zone_and_pose():
    book, clock = _book()
    assert book.crate_id == CRATE and book.status().status == EMPTY and book.status().eligible_zones == N
    _tick(clock)
    r = book.reserve(CRATE, "task1")
    first = ZoneSelector.for_robot(GRID, 1, -1).order[0]
    assert r.success and r.zone_id == first and r.token == "tok0"
    assert r.place_point == (*GRID.zones[first].center, 0.0) and r.yaw == 0.0  # open_axis x
    assert abs(r.lease_remaining - 30.0) < 1e-9 and r.resource_id == f"robot_a/{CRATE}/zone/{first}"
    assert r.status.reserved_count == 1 and r.status.status == ACTIVE and r.status.eligible_zones == N - 1
    r2 = book.reserve(CRATE, "task2")  # 예약 중인 구역은 제외
    assert r2.success and r2.zone_id != first


def test_fill_crate_until_full():
    """예약 → (딸기가 놓여 높이 증가) → 새 높이맵 → COMMIT 반복. 모든 구역이 가득 찰 때까지 채워 CRATE_FULL."""
    book, clock = _book()
    h = [0.0] * N
    count = 0
    while True:
        _tick(clock)
        r = book.reserve(CRATE, f"t{count}")
        if not r.success:
            break
        h[r.zone_id] += 0.035  # 딸기 하나 = 최고 높이 35 mm 증가 (근사) → 두 개째에 70 mm ≥ 65 mm = 가득 참
        _tick(clock)
        book.update_map(_map(clock, h, reason="POST_PLACE"))
        c = book.commit(r.token, OCCUPIED, "DAMAGED" if count % 5 == 0 else "OK")
        assert c.success, c
        count += 1
        assert count < 100
    assert r.error_code == CRATE_FULL and book.status().status == FULL
    st = book.status()
    assert count == 2 * N and st.loaded_count == 2 * N and st.damaged_count == 6 and st.eligible_zones == 0
    assert st.reserved_count == 0 and st.capacity == N * 6
    assert abs(st.fill_ratio - 0.014 / 0.036) < 1e-9  # 구역 평균 높이 14 mm(최고 70 mm의 1/5) ÷ 36 mm


def test_reply_carries_grasp_height():
    book, clock = _book()
    h = [0.0] * N
    first = book.selector.order[0]
    h[first] = 0.025
    means = [0.0] * N  # 최고 높이는 높아도 평균이 같으면 채우는 순서 첫 구역
    book.update_map(_map(clock, h, means=means))
    r = book.reserve(CRATE)
    assert r.success and r.zone_id == first and not r.blind
    assert abs(r.place_point[2] - 0.025) < 1e-12 and abs(r.grasp_height - (0.025 + 0.042)) < 1e-12


def test_lowest_fill_ratio_zone_is_reserved():
    book, clock = _book()
    means = [0.010] * N
    means[9] = 0.002
    book.update_map(_map(clock, [0.030] * N, means=means))
    assert book.reserve(CRATE).zone_id == 9


def test_blind_reserve_when_map_unusable():
    """높이맵을 쓸 수 없으면 allow_blind로 채우는 순서대로 돌아가며 예약한다."""
    book, clock = _book()
    order = book.selector.order
    _tick(clock)
    book.mark_stale()
    assert book.reserve(CRATE).error_code == HEIGHTMAP_STALE  # 기본은 거절
    zones = []
    for k in range(N + 2):
        r = book.reserve(CRATE, allow_blind=True)
        assert r.success and r.blind and r.place_point[2] == 0.0
        assert abs(r.grasp_height - (0.040 + 0.042)) < 1e-12  # 높이를 모르므로 가장 높게
        assert book.commit(r.token, OCCUPIED).success
        zones.append(r.zone_id)
    assert zones == list(order) + list(order[:2])
    book.loaded = N * 4  # 구역당 4개까지
    assert book.reserve(CRATE, allow_blind=True).error_code == CRATE_FULL


def test_unreachable_zone_is_excluded_until_cleared():
    """경로 계획에 실패한 구역은 release(unreachable=True)로 후보에서 빠진다. 전부 빠지면 CRATE_FULL."""
    book, clock = _book()
    order = book.selector.order
    r = book.reserve(CRATE)
    assert r.zone_id == order[0] and book.release(r.token, unreachable=True).success
    r2 = book.reserve(CRATE)
    assert r2.zone_id == order[1] and book.status().eligible_zones == N - 2
    assert book.release(r2.token).success  # 그냥 풀면 다시 후보
    assert book.reserve(CRATE).zone_id == order[1]
    book.clear_unreachable()  # 정차 위치가 바뀜
    assert order[0] not in book.unreachable and book.status().eligible_zones == N - 1
    b2, clock2 = _book()
    for _k in range(N):
        x = b2.reserve(CRATE)
        b2.release(x.token, unreachable=True)
    assert b2.reserve(CRATE).error_code == CRATE_FULL
    b2.update_map(_map(clock2, [0.0] * N, reason="BASELINE", crate="crate-002"))  # 상자 교환 → 풀림
    assert not b2.unreachable and b2.reserve("crate-002").success


def test_report_missing_decrements_loaded():
    book, clock = _book()
    h = [0.0] * N
    _, c = _place(book, clock, h, rise=0.02)
    assert c.success and book.status().loaded_count == 1
    book.report_missing()
    assert book.status().loaded_count == 0
    book.report_missing()
    assert book.status().loaded_count == 0  # 0 아래로 내려가지 않음


def test_apply_verification_counts_each_measurement_once():
    """측정에 실려 온 NOT_FOUND는 측정(request_id)마다 한 번만 적재 수를 줄인다. 다른 상자·다른 결과는 무시."""
    book, clock = _book()
    h = [0.0] * N
    for _ in range(2):
        _place(book, clock, h, rise=0.02)
    assert book.status().loaded_count == 2
    assert not book.apply_verification("m1", CRATE, "OCCUPIED")
    assert not book.apply_verification("m1", CRATE, "")
    assert not book.apply_verification("m1", "crate-999", "NOT_FOUND")
    assert book.status().loaded_count == 2
    assert book.apply_verification("m2", CRATE, "NOT_FOUND") and book.status().loaded_count == 1
    assert not book.apply_verification("m2", CRATE, "NOT_FOUND") and book.status().loaded_count == 1  # 같은 측정
    assert book.apply_verification("m3", CRATE, "NOT_FOUND") and book.status().loaded_count == 0


def _place(book, clock, h, rise=0.0, actual=-1, state=OCCUPIED):
    """예약 → 높이맵 → COMMIT 한 번. 예약 실패면 (reply, None)."""
    _tick(clock)
    r = book.reserve(CRATE, "t")
    if not r.success:
        return r, None
    h[r.zone_id if actual < 0 else actual] += rise
    _tick(clock)
    book.update_map(_map(clock, h, reason="POST_PLACE"))
    return r, book.commit(r.token, state, "OK", actual)


def test_stale_map_rules():
    book, clock = _book()
    _tick(clock)
    r = book.reserve(CRATE)
    _tick(clock)
    assert book.commit(r.token, OCCUPIED).success
    # COMMIT 뒤 놓기 전에 찍힌 지도 → STALE
    again = book.reserve(CRATE)
    assert again.error_code == HEIGHTMAP_STALE and "이전" in again.message
    book.update_map(_map(clock, [0.0] * N))  # 새 PRE_SELECT
    assert book.reserve(CRATE).success
    # 외부 적재
    book2, clock2 = _book()
    _tick(clock2)
    book2.mark_stale()
    assert book2.reserve(CRATE).error_code == HEIGHTMAP_STALE
    # 나이 제한: 기본은 끔, map_max_age를 주면 켜짐
    book3, clock3 = _book()
    _tick(clock3, 3600.0)
    assert book3.reserve(CRATE).success
    book4, clock4 = _book(map_max_age=30.0)
    _tick(clock4, 31.0)
    r = book4.reserve(CRATE)
    assert r.error_code == HEIGHTMAP_STALE and "오래됨" in r.message
    # 무효·불확실 지도가 최신이면 STALE (옛 유효 지도로 돌아가지 않음)
    for bad in (dict(valid=False), dict(uncertain=True)):
        b, c = _book()
        b.update_map(_map(c, [0.0] * N, **bad))
        assert b.reserve(CRATE).error_code == HEIGHTMAP_STALE


def test_unknown_zones_and_uncertain():
    book, clock = _book()
    book.update_map(_map(clock, [0.065] * N, unknown={3, 7}))  # 나머지는 가득 참, 3·7은 UNKNOWN
    r = book.reserve(CRATE)
    assert r.error_code == HEIGHTMAP_UNCERTAIN
    book.update_map(_map(clock, [0.065] * N))
    assert book.reserve(CRATE).error_code == CRATE_FULL


def test_requested_zone_and_mismatch():
    book, clock = _book()
    r = book.reserve(CRATE, requested_zone=9)
    assert r.success and r.zone_id == 9
    assert book.reserve(CRATE, requested_zone=9).error_code == ZONE_NOT_ELIGIBLE  # 예약 중
    assert book.reserve(CRATE, requested_zone=99).error_code == ZONE_NOT_ELIGIBLE
    assert book.reserve("crate-999").error_code == CRATE_MISMATCH
    fresh = ZoneBook("robot_a", ZoneSelector.for_robot(GRID, 1, -1), Clock())
    assert fresh.reserve(CRATE).error_code == HEIGHTMAP_STALE  # T0 없음


def test_lease_renew_expire_release():
    book, clock = _book(default_lease=10.0, max_lease=20.0)
    r = book.reserve(CRATE, lease=500.0)
    assert abs(r.lease_remaining - 20.0) < 1e-9  # 최대로 자름
    _tick(clock, 15.0)
    n = book.renew(r.token, 5.0)
    assert n.success and abs(n.lease_remaining - 5.0) < 1e-9
    _tick(clock, 6.0)
    assert book.renew(r.token).error_code == RESERVATION_EXPIRED
    assert [x.token for x in book.expired()] == [r.token]
    # 만료돼도 구역은 계속 제외
    book.update_map(_map(clock, [0.0] * N))
    assert book.reserve(CRATE, requested_zone=r.zone_id).error_code == ZONE_NOT_ELIGIBLE
    rel = book.release(r.token)  # 만료돼도 해제 가능
    assert rel.success and rel.status.reserved_count == 0
    assert book.release(r.token).error_code == TOKEN_INVALID
    assert book.renew("nope").error_code == TOKEN_INVALID


def test_commit_idempotent_and_quarantine():
    book, clock = _book()
    r = book.reserve(CRATE)
    _tick(clock)
    a = book.commit(r.token, OCCUPIED, "OK")
    b = book.commit(r.token, OCCUPIED, "OK")
    assert a.success and b.success and b.message == "이미 확정됨" and book.loaded == 1
    assert book.commit(r.token, QUARANTINED).error_code == TOKEN_INVALID
    assert book.release(r.token).error_code == TOKEN_INVALID and "확정" in book.release(r.token).message
    book.update_map(_map(clock, [0.0] * N))
    q = book.reserve(CRATE)
    _tick(clock)
    assert book.commit(q.token, QUARANTINED).success
    st = book.status()
    assert st.quarantined_count == 1 and st.loaded_count == 1 and st.eligible_zones == N - 1
    book.update_map(_map(clock, [0.0] * N))
    assert book.reserve(CRATE, requested_zone=q.zone_id).error_code == ZONE_NOT_ELIGIBLE
    for bad in ((OCCUPIED, "BROKEN"), ("LOST", "OK")):
        x = book.reserve(CRATE)
        assert book.commit(x.token, *bad).error_code == TOKEN_INVALID
        book.release(x.token)


def test_crate_exchange_reset():
    book, clock = _book()
    r = book.reserve(CRATE)
    _tick(clock)
    book.commit(r.token, QUARANTINED)
    book.update_map(_map(clock, [0.0] * N))
    held = book.reserve(CRATE)
    assert held.success
    v = book.version
    book.update_map(_map(clock, [0.0] * N, reason="BASELINE", crate="crate-002"))  # 예약이 남아 있음 → 초기화 안 함
    assert book.crate_id == CRATE and book.warnings and book.version == v
    book.release(held.token)
    book.update_map(_map(clock, [0.0] * N, reason="BASELINE", crate="crate-002"))
    st = book.status()
    assert book.crate_id == "crate-002" and st.status == EMPTY and st.quarantined_count == 0 and st.loaded_count == 0
    assert book.reserve(CRATE).error_code == CRATE_MISMATCH and book.reserve("crate-002").success


def test_map_shape_checks_and_request_cache():
    book, clock = _book()
    v = book.version
    book.update_map(map_view(clock(), CRATE, "PRE_SELECT", True, False, [0.0] * 3, [0.0] * 3))
    book.update_map(map_view(clock(), CRATE, "PRE_SELECT", True, False, [0.0] * N, [0.0] * N, (), "deadbeef"))
    assert book.version == v and len(book.warnings) == 2
    cache = RequestCache(size=2)
    assert cache.lookup("a", 1) == (False, None)
    cache.store("a", 1, "reply-a")
    assert cache.lookup("a", 1) == (True, "reply-a")
    try:
        cache.lookup("a", 2)
        raise AssertionError("다른 내용을 받아들임")
    except ValueError:
        pass
    cache.store("b", 1, "x")
    cache.store("c", 1, "y")
    assert cache.lookup("a", 1) == (False, None)  # 가장 오래된 것부터 버림
    cache.store("", 1, "z")
    assert cache.lookup("", 1) == (False, None)


def test_config():
    cfg = yaml.safe_load((PKG_ROOT / "config" / "zone_manager.yaml").read_text(encoding="utf-8"))
    assert book_params_from_config(cfg) == BookParams()
    assert book_params_from_config({}) == BookParams() and BookParams().map_max_age == 0.0
    assert book_params_from_config({"map_max_age_sec": 30.0}).map_max_age == 30.0
    for bad in ({"default_lease_sec": 200.0}, {"lease": 1.0}, {"map_max_age_sec": -1}, {"max_berries_per_zone": 2}):
        try:
            book_params_from_config(bad)
        except ValueError:
            continue
        raise AssertionError(f"잘못된 설정을 받아들임: {bad}")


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
