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


def _collision(h):
    return [max(h[o.id] for o in GRID.zones if z.collision.overlaps(o.cell)) for z in GRID.zones]


def _map(clock, heights, reason="PRE_SELECT", crate=CRATE, valid=True, uncertain=False, unknown=(), dt=0.0):
    state = [1 if i in unknown else 0 for i in range(N)]
    return map_view(clock() + dt, crate, reason, valid, uncertain, heights, _collision(heights), state, GRID.grid_hash)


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
    """예약 → (딸기가 놓여 높이 증가) → POST_PLACE 높이맵 → COMMIT 반복. 2층(34 mm 이상 가득 참)까지 채워 CRATE_FULL."""
    book, clock = _book()
    h = [0.0] * N
    count = 0
    while True:
        _tick(clock)
        r = book.reserve(CRATE, f"t{count}")
        if not r.success:
            break
        h[r.zone_id] += 0.020  # 딸기 하나 = 20 mm 높이 증가 (근사)
        _tick(clock)
        book.update_map(_map(clock, h, reason="POST_PLACE"))
        c = book.commit(r.token, OCCUPIED, "DAMAGED" if count % 5 == 0 else "OK")
        assert c.success, c
        count += 1
        assert count < 100
    assert r.error_code == CRATE_FULL and book.status().status == FULL
    st = book.status()
    assert count == 2 * N and st.loaded_count == 2 * N and st.damaged_count == 6 and st.eligible_zones == 0
    assert st.reserved_count == 0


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


def test_zone_count_cap_fills_to_two_per_zone():
    """구역당 2개 상한 (I3): 누운 딸기 한 층은 높이가 34 mm를 안 넘어도 구역마다 2개면 CRATE_FULL."""
    book, clock = _book(max_per_zone=2)
    assert book.status().capacity == 2 * N
    h = [0.0] * N
    zones = []
    while True:
        r, c = _place(book, clock, h)
        if c is None:
            break
        assert c.success, c
        h[r.zone_id] = 0.025  # 첫째는 +25 mm, 둘째는 옆자리라 구역 최고 높이가 그대로 (Isaac 채우기에서 본 상황)
        zones.append(r.zone_id)
        assert len(zones) < 100
    assert r.error_code == CRATE_FULL and book.status().status == FULL
    assert len(zones) == 2 * N and book.zone_counts == [2] * N and book.status().loaded_count == 2 * N
    assert max(h) < 0.034  # 높이 기준으로는 가득 차지 않은 상태
    assert book.status().eligible_zones == 0
    # 상한에 닿은 구역은 지정 예약도 안 됨
    _tick(clock)
    book.update_map(_map(clock, h))
    assert book.reserve(CRATE, "x", requested_zone=3).error_code == ZONE_NOT_ELIGIBLE
    # 상한 0 = 높이 기준만: 같은 높이맵에서 계속 예약됨
    free, clock2 = _book()
    assert free.status().capacity == N
    for _ in range(3 * N):
        r, c = _place(free, clock2, [0.025] * N)
        assert c is not None and c.success
    assert free.status().status != FULL


def test_zone_count_uses_actual_zone():
    """ROLLED: COMMIT의 actual_zone(실제 들어간 구역)으로 센다. −1이면 예약 구역. 격리·해제는 세지 않는다."""
    book, clock = _book(max_per_zone=2)
    h = [0.0] * N
    r, c = _place(book, clock, h, 0.025, actual=7)  # 예약 구역에서 구역 7로 굴러감
    target = r.zone_id
    assert c.success and target != 7 and book.zone_counts[7] == 1 and book.zone_counts[target] == 0
    assert c.zone_id == target  # 응답의 구역은 예약 구역 그대로
    again = book.commit(r.token, OCCUPIED, "OK", 7)  # 같은 토큰 반복: 다시 세지 않음
    assert again.success and book.zone_counts[7] == 1 and book.status().loaded_count == 1
    r, c = _place(book, clock, h, 0.0, actual=7)
    r, c = _place(book, clock, h, 0.0, actual=7)  # 이미 2개인 구역으로 또 굴러감 → 3개 (막지 않고 셈만)
    assert book.zone_counts[7] == 3 and 7 in book.capped()
    r, c = _place(book, clock, h, 0.025)  # −1 → 예약 구역
    assert book.zone_counts[r.zone_id] == 1
    r, c = _place(book, clock, h, 0.025, state=QUARANTINED)
    assert c.success and book.zone_counts[r.zone_id] == 0 and r.zone_id in book.quarantined
    _tick(clock)
    r = book.reserve(CRATE, "rel")
    before = list(book.zone_counts)
    assert book.release(r.token).success and book.zone_counts == before
    # 없는 구역은 거부하고 예약은 그대로 남는다
    _tick(clock)
    r = book.reserve(CRATE, "bad")
    for bad in (N, -2):
        assert book.commit(r.token, OCCUPIED, "OK", bad).error_code == ZONE_NOT_ELIGIBLE
    assert r.token in book.reservations and book.commit(r.token, OCCUPIED, "OK").success
    # 새 상자 → 개수 초기화
    _tick(clock)
    book.update_map(_map(clock, [0.0] * N, reason="BASELINE", crate="crate-002"))
    assert book.crate_id == "crate-002" and book.zone_counts == [0] * N and not book.capped()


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
    # MiR 이동 / 외부 적재
    book2, clock2 = _book()
    _tick(clock2)
    book2.mark_stale()
    assert book2.reserve(CRATE).error_code == HEIGHTMAP_STALE
    # 오래됨
    book3, clock3 = _book()
    _tick(clock3, 31.0)
    r = book3.reserve(CRATE)
    assert r.error_code == HEIGHTMAP_STALE and "오래됨" in r.message
    # 무효·불확실 지도가 최신이면 STALE (옛 유효 지도로 돌아가지 않음)
    for bad in (dict(valid=False), dict(uncertain=True)):
        b, c = _book()
        b.update_map(_map(c, [0.0] * N, **bad))
        assert b.reserve(CRATE).error_code == HEIGHTMAP_STALE


def test_unknown_zones_and_uncertain():
    book, clock = _book()
    book.update_map(_map(clock, [0.040] * N, unknown={3, 7}))  # 나머지는 가득 참, 3·7은 UNKNOWN
    r = book.reserve(CRATE)
    assert r.error_code == HEIGHTMAP_UNCERTAIN
    book.update_map(_map(clock, [0.040] * N))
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
    assert book_params_from_config(cfg) == BookParams(max_per_zone=0)  # 구역당 상한 폐지 (사용자 결정 2026-12-11)
    assert book_params_from_config({**cfg, "max_berries_per_zone": 2}).max_per_zone == 2  # 값을 주면 다시 켜짐
    assert book_params_from_config({}) == BookParams() and BookParams().max_per_zone == 0
    for bad in ({"default_lease_sec": 200.0}, {"lease": 1.0}, {"map_max_age_sec": 0}, {"max_berries_per_zone": -1}):
        try:
            book_params_from_config(bad)
        except ValueError:
            continue
        raise AssertionError(f"잘못된 설정을 받아들임: {bad}")
    assert math.isclose(BookParams().map_max_age, 30.0)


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
