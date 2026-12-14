"""복귀 (도킹 해제 → 통로 자리) 단독 테스트. ROS · Isaac 없이 돈다:  python3 test/test_return_trip.py"""

from __future__ import annotations

import math
import sys

import numpy as np

from _common import SOUTH, DiffDriveModel, graph, run_all

from strawberry_transport.core import return_trip as rt
from strawberry_transport.core import route_planner as rp
from strawberry_transport.core.traffic import TrafficManager

DOCKED = (-4.8, 1.8955, SOUTH)  # 교환대에 도킹한 자세 (남쪽 = 교환대를 본다)
HARVEST = (0.0, -0.06)


def run(harvester=lambda t: HARVEST, side=1, heading=0.0, extra=lambda t: {}, start_kw=None, cfg=None, max_s=300.0, traffic=None,
        pose=DOCKED, tau=0.05):
    g = graph()
    tm = traffic or TrafficManager.for_graph(g)
    rc = rt.ReturnController("loader_A", g, tm, cfg=cfg)
    m = DiffDriveModel(pose, tau)
    rc.start(heading, **(start_kw or {}))
    dt, dmin, vmax_dock = 1 / 60, math.inf, 0.0
    while not rc.done and rc.t < max_s:
        h = harvester(rc.t)
        others = {**extra(rc.t)}
        slot = None
        if h is not None:
            others["harvest"] = h
            slot = rt.formation_slot(g, h, side, rc.cfg)
        if rc.state is rt.ReturnState.UNDOCKING:
            vmax_dock = max(vmax_dock, abs(m.v))
        v, w = rc.step(m.pose, m.v, m.w, others, slot, dt)
        m.step(v, w, dt)
        if h is not None:
            dmin = min(dmin, float(np.hypot(m.pose[0] - h[0], m.pose[1] - h[1])))
    return rc, m, tm, dmin, vmax_dock


def test_undock_check_blocks_start():
    for kw, word in (({"crate_on_deck": False}, "빈 상자"), ({"locked": False}, "잠금"), ({"belts_stopped": False}, "벨트")):
        rc, m, *_ = run(start_kw=kw)
        assert rc.state is rt.ReturnState.FAILED and rc.error_code == rt.UNDOCK_NOT_READY and word in rc.log[-1][2], rc.log
        assert np.allclose(m.pose, DOCKED), "확인에 걸렸는데 움직였다"
    assert rt.undock_problems(True, True, True) == []


def test_formation_slot():
    g = graph()
    s = rt.formation_slot(g, HARVEST, +1)
    assert s.edge == "aisle2" and abs(s.x - 1.0) < 1e-9 and abs(s.y + 0.06) < 1e-9, s
    w = rt.formation_slot(g, HARVEST, -1)
    assert abs(w.x + 1.0) < 1e-9, w
    assert rt.formation_slot(g, (1.5, -0.06), +1) is None, "자리가 통로 동쪽 끝을 넘는데 자리를 줬다"
    assert rt.formation_slot(g, (0.0, -0.8), +1) is None, "수확 로봇이 통로 밖(베드 위)인데 자리를 줬다"
    assert rt.slot_at(g, (0.9, -0.05)).edge == "aisle2"


def test_plan_enters_only_from_slot_side():
    """수확 로봇 너머(서쪽)에서는 못 들어오고, 자리 쪽(동쪽) 끝에서만 들어온다."""
    g = graph()
    slot = rt.formation_slot(g, HARVEST, +1)
    g2 = g.with_stop("G", slot.edge, slot.s)
    others = {"harvest": HARVEST}
    be, bn = rp.occupancy(g2, others)
    assert "aisle2.a" in be and "aisle2.b" not in be and "G" not in bn, (be, bn)
    r = rp.plan(g2, (-4.8, 3.0, SOUTH), "G", 0.0, others)
    assert r is not None and r.edges[-1] == "aisle2.b" and r.steps[-1].reverse, r.steps  # 동쪽을 본 채 뒤로 들어온다
    assert "aisle2.a" not in r.edges
    r_pi = rp.plan(g2, (-4.8, 3.0, SOUTH), "G", math.pi, others)
    assert r_pi.edges[-1] == "aisle2.b" and not r_pi.steps[-1].reverse  # 수확 로봇을 보고 서려면 앞으로 들어온다
    # 서쪽 자리라면 서쪽 끝에서 들어온다 (돌아가는 길을 고르지 않는다)
    west = rt.formation_slot(g, HARVEST, -1)
    g3 = g.with_stop("G", west.edge, west.s)
    r3 = rp.plan(g3, (-4.8, 3.0, SOUTH), "G", None, others)
    assert r3.edges[-1] == "aisle2.a" and not any(e.startswith("east") for e in r3.edges), r3.edges
    # 통로 안에서 수확 로봇이 자리 쪽까지 막으면 길이 없다
    assert rp.plan(g2, (-4.8, 3.0, SOUTH), "G", 0.0, {"harvest": HARVEST, "x": (1.6, -0.06)}) is None


def test_stop_node_start_tolerates_small_yaw():
    """정지점(돌 수 없는 자리)에서 방향이 조금 틀어져 있어도 출발한다."""
    g = graph().with_stop("G", "aisle2", 2.5)
    r = rp.plan(g, (1.0, -0.06, math.radians(3.0)), "S", SOUTH, {"harvest": HARVEST})
    assert r is not None and r.edges[0] == "aisle2.b" and not r.steps[0].reverse, r


def test_return_reaches_slot():
    rc, m, tm, dmin, vmax_dock = run()
    assert rc.arrived, rc.log[-3:]
    assert abs(m.pose[0] - 1.0) < 0.02 and abs(m.pose[1] + 0.06) < 0.02 and abs(m.pose[2]) < math.radians(1.0), m.pose
    assert vmax_dock <= 0.25 + 1e-6 and rc.undock_max_lateral < 0.005
    assert dmin > 0.95, f"수확 로봇에 {dmin:.2f} m 까지 다가갔다"
    assert tm.held_by("loader_A") == {"G"}, tm.held_by("loader_A")  # 서 있는 자리만 남는다
    notes = " | ".join(n for _, _, n in rc.log)
    assert "dock 구간 반환" in notes and "aisle2.b" in notes and "aisle2.a" not in notes, notes
    print(f"    복귀 {rc.t:.1f} s, 자리 오차 {1e3 * math.hypot(m.pose[0] - 1.0, m.pose[1] + 0.06):.1f} mm,"
          f" 수확 로봇과 최소 {dmin:.2f} m, 중심선에서 최대 {1e3 * rc.max_lateral_seen:.1f} mm")


def test_return_without_harvester_uses_fixed_slot():
    """수확 로봇 좌표가 없으면 정해 준 자리(출발했던 곳)로 돌아간다."""
    g = graph()
    rc = rt.ReturnController("loader_A", g, TrafficManager.for_graph(g))
    m = DiffDriveModel(DOCKED)
    rc.start(0.0)
    slot = rt.slot_at(g, (0.9, -0.06))
    while not rc.done and rc.t < 300:
        v, w = rc.step(m.pose, m.v, m.w, {}, slot, 1 / 60)
        m.step(v, w, 1 / 60)
    assert rc.arrived and abs(m.pose[0] - 0.9) < 0.02, (rc.log[-2:], m.pose)


def test_slot_follows_moving_harvester():
    """복귀 중에 수확 로봇이 통로를 따라 움직이면 목표 자리를 고친다."""
    def harvester(t):
        return (min(0.3, 0.0 + 0.05 * max(0.0, t - 5.0)), -0.06)  # 5 s 뒤부터 동쪽으로 0.3 m 이동

    rc, m, _, dmin, _ = run(harvester=harvester)
    assert rc.arrived and rc.retargets >= 1, (rc.retargets, rc.log[-3:])
    assert abs(m.pose[0] - 1.3) < 0.02, m.pose
    assert dmin > 0.95, dmin


def test_undock_waits_for_robot_at_approach():
    """접근점에 다른 로봇이 있으면 나가지 않고 기다렸다가, 비면 나간다."""
    def extra(t):
        return {"other": (-4.8, 3.2)} if t < 8.0 else {}

    rc, m, *_ = run(extra=extra)
    assert rc.arrived
    t_ret = next(t for t, s, _ in rc.log if s == "RETURNING")
    assert t_ret > 8.0, f"다른 로봇이 있는데 {t_ret:.1f} s 에 접근점에 나왔다"


def test_undock_reservation_conflict():
    g = graph()
    tm = TrafficManager.for_graph(g)
    assert tm.reserve("loader_B", ["S"], 0.0, lease_s=1000.0, entered=True).success
    rc, m, *_ = run(traffic=tm, cfg=rt.ReturnConfig(undock_wait_s=5.0))
    assert rc.error_code == rt.TRAFFIC_CONFLICT and np.allclose(m.pose, DOCKED), (rc.log, m.pose)


def test_return_fails_when_slot_blocked():
    """자리 쪽 통로까지 막혀 있으면 정해진 횟수만큼 다시 계획한 뒤 RETURN_FAILED."""
    from strawberry_transport.core.transport import TransportConfig

    g = graph()
    rc = rt.ReturnController("loader_A", g, TrafficManager.for_graph(g), transport_cfg=TransportConfig(wait_timeout_s=5.0),
                             cfg=rt.ReturnConfig(max_retries=2))
    m = DiffDriveModel(DOCKED)
    rc.start(0.0)
    others = {"harvest": HARVEST, "x": (1.6, -0.06)}
    slot = rt.formation_slot(g, HARVEST, +1)
    while not rc.done and rc.t < 300:
        v, w = rc.step(m.pose, m.v, m.w, others, slot, 1 / 60)
        m.step(v, w, 1 / 60)
    assert rc.error_code == rt.RETURN_FAILED and rc.retries == 2, (rc.error_code, rc.retries)
    assert abs(m.pose[0] + 4.8) < 0.02 and abs(m.pose[1] - 3.0) < 0.02, "막혔는데 접근점을 떠났다"


def test_crate_lost_stops():
    g = graph()
    rc = rt.ReturnController("loader_A", g, TrafficManager.for_graph(g))
    m = DiffDriveModel(DOCKED)
    rc.start(0.0)
    slot = rt.formation_slot(g, HARVEST, +1)
    while not rc.done and rc.t < 300:
        v, w = rc.step(m.pose, m.v, m.w, {"harvest": HARVEST}, slot, 1 / 60, crate_ok=rc.t < 20.0)
        m.step(v, w, 1 / 60)
    assert rc.error_code == rt.CRATE_LOST


if __name__ == "__main__":
    sys.exit(run_all(globals()))
