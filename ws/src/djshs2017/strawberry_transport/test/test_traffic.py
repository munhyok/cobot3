"""traffic 단독 테스트.  python3 test/test_traffic.py"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from _common import graph, run_all  # noqa: E402
from strawberry_transport.core.traffic import NOT_OWNER, TRAFFIC_CONFLICT, UNKNOWN_SEGMENT, TrafficManager  # noqa: E402


def tm(lease=10.0) -> TrafficManager:
    return TrafficManager.for_graph(graph(), lease)


def test_reserve_and_conflict():
    t = tm()
    g = t.reserve("A", ["aisle2", "E2"], now=0.0)
    assert g.success and g.segment_ids == ("aisle2", "E2") and g.expires_at == 10.0
    assert t.owner("aisle2") == "A" and t.held_by("A") == {"aisle2", "E2"}
    bad = t.reserve("B", ["east23", "E2"], now=1.0)
    assert not bad.success and bad.error_code == TRAFFIC_CONFLICT and bad.conflicts == {"E2": "A"}
    assert t.held_by("B") == set() and t.owner("east23") is None  # 일부만 잡지 않는다
    assert t.reserve("B", ["east23", "E3"], now=1.0).success
    assert t.held_by_others("A") == {"east23", "E3"}


def test_reserving_own_segment_again_extends_it():
    t = tm()
    t.reserve("A", ["aisle2"], now=0.0)
    g = t.reserve("A", ["aisle2", "E2"], now=4.0)
    assert g.success and g.expires_at == 14.0 and t.held_by("A") == {"aisle2", "E2"}
    assert t.reserve("A", ["E2", "E2"], now=4.0).segment_ids == ("E2",)


def test_lease_expires_only_before_entering():
    t = tm(lease=5.0)
    t.reserve("A", ["aisle4", "W4"], now=0.0)
    assert t.enter("A", ["aisle4"])  # 통로4 에는 들어갔고, W4 는 아직이다
    assert not t.reserve("B", ["W4"], now=4.9).success
    assert t.reserve("B", ["W4"], now=5.0).success  # 들어가지 않은 예약은 기한이 지나면 풀린다
    assert not t.reserve("B", ["aisle4"], now=100.0).success  # 들어가 있는 구간은 기한이 지나도 넘기지 않는다
    assert t.stale(100.0) == {"aisle4": "A"} and t.stale(1.0) == {}
    assert not t.enter("B", ["aisle4"]) and not t.enter("A", ["W4"])  # 남의 구간에는 들어갔다고 할 수 없다


def test_renew_and_release():
    t = tm(lease=5.0)
    t.reserve("A", ["aisle1", "W1"], now=0.0)
    r = t.renew("A", now=4.0)
    assert r.success and r.expires_at == 9.0 and set(r.segment_ids) == {"aisle1", "W1"}
    assert not t.reserve("B", ["W1"], now=8.0).success
    assert t.renew("B", now=8.0).error_code == NOT_OWNER
    assert t.release("B", ["W1"]) == () and t.owner("W1") == "A"  # 남의 것은 못 돌려준다
    assert t.release("A", ["aisle1"]) == ("aisle1",) and t.held_by("A") == {"W1"}
    assert t.reserve("B", ["aisle1"], now=8.0).success
    assert t.release("A") == ("W1",) and t.held_by("A") == set()
    assert not t.renew("A", now=9.0).success


def test_unknown_segment_and_bad_lease():
    t = tm()
    g = t.reserve("A", ["aisle2", "aisle9"], now=0.0)
    assert not g.success and g.error_code == UNKNOWN_SEGMENT and t.held_by("A") == set()
    try:
        TrafficManager(["a"], lease_s=0.0)
    except ValueError:
        return
    raise AssertionError("lease 0 을 받아들임")


if __name__ == "__main__":
    sys.exit(run_all(globals()))
