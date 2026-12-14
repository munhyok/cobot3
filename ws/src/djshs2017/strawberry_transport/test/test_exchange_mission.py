"""상자 교환 임무 (운반 → 도킹 → 교환 → 복귀) 단독 테스트. ROS · Isaac 없이 돈다:  python3 test/test_exchange_mission.py"""

from __future__ import annotations

import math
import sys

import numpy as np

from _common import START, DiffDriveModel, graph, run_all

from strawberry_transport.core import docking as dk
from strawberry_transport.core import exchange_mission as em
from strawberry_transport.core import return_trip as rt
from strawberry_transport.core.traffic import TrafficManager

HARVEST = (0.0, -0.06)
DT = 1 / 60


def run(exchange=None, harvester=HARVEST, start=START, on_step=None, pose_of=None, max_s=400.0, traffic=None, cfg=None,
        dock_cfg=None, others=None):
    """임무 하나를 끝까지 돌린다. on_step(mission, model): 매 주기. pose_of(mission, model): 넣어 줄 자세 (None = 끊김)."""
    g = graph()
    tm = traffic or TrafficManager.for_graph(g)
    ex = exchange or em.FakeExchange(duration_s=2.0)
    ms = em.ExchangeMission("loader_A", g, tm, ex, cfg=cfg, dock_cfg=dock_cfg)
    m = DiffDriveModel(start)
    ok = ms.start(m.pose, "crate-1", harvester)
    vmax_bad = 0.0
    while ok and not ms.done and ms.t < max_s:
        if on_step:
            on_step(ms, m)
        pose = pose_of(ms, m) if pose_of else m.pose
        oth = dict(others or {})
        if harvester is not None:
            oth["harvest"] = harvester
        v, w = ms.step(pose, m.v, m.w, oth, harvester, DT)
        if pose is None:
            vmax_bad = max(vmax_bad, abs(v), abs(w))
        m.step(v, w, DT)
    return ms, m, tm, ex, vmax_bad


def phases(ms):
    out = []
    for _, phase, _, _ in ms.log:
        if not out or out[-1] != phase:
            out.append(phase)
    return out


def test_dock_frame_matches_road_map():
    g = graph()
    ms = em.ExchangeMission("loader_A", g, TrafficManager.for_graph(g), em.FakeExchange())
    assert np.allclose(ms.dock_pos, (-4.8, 1.5), atol=1e-3) and abs(ms.dock_yaw_deg + 90.0) < 1e-9, (ms.dock_pos, ms.dock_yaw_deg)
    d = g.nodes["D"]
    assert np.allclose(dk.dock_error((d.x, d.y, -math.pi / 2), ms.dock_pos, ms.dock_yaw_deg), 0.0, atol=1e-9)
    s = g.nodes["S"]
    e = dk.dock_error((s.x, s.y, -math.pi / 2), ms.dock_pos, ms.dock_yaw_deg)
    assert abs(e[0] + (s.y - d.y)) < 1e-9 and abs(e[1]) < 1e-9, e  # 접근점에서는 그 거리만큼 뒤 (ex 음수)


def test_round_trip():
    seen = {}

    def watch(ms, m):
        if ms.phase is em.Phase.EXCHANGE and "docked" not in seen:
            seen["docked"] = (ms.docked, ms.dock_err.copy(), abs(m.v))
        seen["max_progress_drop"] = max(seen.get("max_progress_drop", 0.0), seen.get("p", 0.0) - ms.progress)
        seen["p"] = ms.progress

    ms, m, tm, ex, _ = run(on_step=watch)
    assert ms.success and ms.error_code == "", ms.log[-3:]
    assert phases(ms) == ["TRANSPORT", "DOCKING", "EXCHANGE", "RETURN", "DONE"], phases(ms)
    docked, err, v = seen["docked"]
    c = dk.DockConfig()
    assert docked and abs(err[0]) <= c.tol_xy and abs(err[1]) <= c.tol_xy and abs(err[2]) <= c.tol_yaw and v < c.stop_speed, (err, v)
    assert ms.new_crate_id == "crate-1-next" and ex.count == 1
    assert np.hypot(m.pose[0] - START[0], m.pose[1] - START[1]) < 0.03 and abs(m.pose[2] - START[2]) < math.radians(2.0), m.pose
    assert not ms.docked and ms.progress == 1.0 and seen["max_progress_drop"] < 1e-9
    held = tm.held_by("loader_A")
    assert held and not held & {"S", "D", "dock", "link"}, f"끝났는데 교환대 쪽 구간을 쥐고 있다: {held}"
    assert held == {"G.loader_A"}, held  # 서 있는 자리만. 정지점 이름에 로봇 id 가 붙는다
    assert 10.0 < ms.distance < 40.0, ms.distance
    print(f"    왕복 {ms.t:.1f} s, 달린 거리 {ms.distance:.1f} m, 도킹 오차 x {1e3 * err[0]:+.2f} mm y {1e3 * err[1]:+.2f} mm"
          f" yaw {math.degrees(err[2]):+.3f}°, 복귀 자리 오차 {1e3 * np.hypot(m.pose[0] - START[0], m.pose[1] - START[1]):.1f} mm")


def test_return_without_harvester_goes_to_start_slot():
    ms, m, *_ = run(harvester=None)
    assert ms.success, ms.log[-3:]
    assert np.hypot(m.pose[0] - START[0], m.pose[1] - START[1]) < 0.03, m.pose


def test_start_off_aisle_is_refused():
    ms, m, tm, *_ = run(start=(-1.5, 0.7, math.pi / 2))  # 서쪽 도로 위 (통로가 아니다)
    assert ms.phase is em.Phase.FAILED and ms.error_code == rt.NO_RETURN_SLOT, ms.log
    assert not tm.held_by("loader_A") and np.allclose(m.pose, (-1.5, 0.7, math.pi / 2))


def test_docking_failure_stops_before_exchange():
    ex = em.FakeExchange()
    # 허용 오차를 0 에 가깝게 잡으면 세 번 다시 해도 못 맞춘다
    ms, m, tm, ex, _ = run(exchange=ex, dock_cfg=dk.DockConfig(tol_xy=1e-7))
    assert ms.phase is em.Phase.FAILED and ms.error_code == "DOCKING_FAILED", ms.log[-3:]
    assert ms.retry_count == 3 and ex.count == 0 and not ms.docked
    assert "EXCHANGE" not in phases(ms)
    assert abs(m.v) < 1e-3, "실패했는데 움직이고 있다"


def test_exchange_failure_keeps_robot_docked():
    ms, m, tm, ex, _ = run(exchange=em.FakeExchange(duration_s=1.0, fail_code="CONVEYOR_JAM"))
    assert ms.phase is em.Phase.FAILED and ms.error_code == "CONVEYOR_JAM", ms.log[-3:]
    assert ms.docked and ms.new_crate_id == "" and "RETURN" not in phases(ms)
    d = graph().nodes["D"]
    assert np.hypot(m.pose[0] - d.x, m.pose[1] - d.y) < 0.005, "교환에 실패했는데 도킹 자리를 떠났다"
    assert "D" in tm.held_by("loader_A"), "도킹 자리에 서 있는데 예약을 놓았다"


def test_undock_check_failure():
    class NoLock(em.FakeExchange):
        def step(self, dt):
            super().step(dt)
            self.locked = False

    ms, *_ = run(exchange=NoLock(duration_s=1.0))
    assert ms.phase is em.Phase.FAILED and ms.error_code == rt.UNDOCK_NOT_READY, ms.log[-3:]


def test_cancel_while_driving_stops_and_keeps_only_current_place():
    def cancel(ms, m):
        if ms.phase is em.Phase.TRANSPORT and ms.t > 8.0:
            ms.cancel()

    ms, m, tm, ex, _ = run(on_step=cancel)
    assert ms.phase is em.Phase.CANCELED and ms.error_code == em.CANCELED and ex.count == 0, ms.log[-3:]
    assert 8.0 < ms.t < 8.1
    for _ in range(120):  # 명령 0 으로 선다
        v, w = ms.step(m.pose, m.v, m.w, {}, HARVEST, DT)
        assert (v, w) == (0.0, 0.0)
        m.step(v, w, DT)
    assert abs(m.v) < 1e-3
    assert "S" not in tm.held_by("loader_A") and "dock" not in tm.held_by("loader_A")


def test_cancel_during_exchange_finishes_exchange_first():
    def cancel(ms, m):
        if ms.phase is em.Phase.EXCHANGE:
            ms.cancel()

    ms, m, tm, ex, _ = run(on_step=cancel)
    assert ms.phase is em.Phase.CANCELED and ex.count == 1 and ms.new_crate_id == "crate-1-next", ms.log[-3:]
    assert ms.docked and "RETURN" not in phases(ms)


def test_pose_loss_stops_and_fails():
    lost = {}

    def pose_of(ms, m):
        if ms.phase is em.Phase.TRANSPORT and ms.t > 6.0:
            lost.setdefault("t", ms.t)
            return None
        return m.pose

    ms, m, tm, ex, vmax_bad = run(pose_of=pose_of)
    assert ms.phase is em.Phase.FAILED and ms.error_code == em.TF_INVALID, ms.log[-3:]
    assert vmax_bad == 0.0, "자세가 없는데 속도 명령을 냈다"
    assert 0.5 < ms.t - lost["t"] < 0.6, ms.t - lost["t"]


def test_short_pose_gap_is_tolerated():
    def pose_of(ms, m):
        return None if 6.0 < ms.t < 6.3 else m.pose  # 0.3 s 끊김 (기한 0.5 s 안)

    ms, *_ = run(pose_of=pose_of)
    assert ms.success, ms.log[-3:]


def test_waits_for_dock_lane_then_fails():
    g = graph()
    tm = TrafficManager.for_graph(g)
    tm.reserve("loader_B", ["dock", "D"], 0.0, entered=True)  # 다른 로봇이 도킹해 있다
    ms, m, tm, ex, _ = run(traffic=tm, cfg=em.MissionConfig(dock_wait_s=5.0))
    assert ms.phase is em.Phase.FAILED and ms.error_code == "TRAFFIC_CONFLICT", ms.log[-3:]
    s = g.nodes["S"]
    assert np.hypot(m.pose[0] - s.x, m.pose[1] - s.y) < 0.05, "dock 구간을 못 얻었는데 접근점을 떠났다"
    assert tm.owner("D") == "loader_B"


def test_two_robots_share_one_book_with_one_clock():
    """A·B 가 장부 하나를 같은 시계로 쓴다: B 가 늦게 출발해도 예약 기한이 어긋나지 않고, 교환대는 한 대씩 쓴다."""
    g = graph()
    tm = TrafficManager.for_graph(g)
    clock = {"t": 0.0}
    starts = {"loader_A": (0.9, -0.06, 0.0), "loader_B": (0.9, -1.56, 0.0)}
    ms = {k: em.ExchangeMission(k, g, tm, em.FakeExchange(duration_s=2.0), clock=lambda: clock["t"]) for k in starts}
    md = {k: DiffDriveModel(p) for k, p in starts.items()}
    delay = {"loader_A": 0.0, "loader_B": 60.0}  # 20 s 로 두면 B 가 길이 비기를 60 s 넘게 기다리다 PATH_BLOCKED 로 끝난다 (접근 시간 조정은 아직 없다)
    started, both_docked, dmin = set(), False, math.inf
    r = g.footprint.turn_radius
    while clock["t"] < 600.0 and not (len(started) == 2 and all(x.done for x in ms.values())):
        for k in starts:
            if k not in started and clock["t"] >= delay[k]:
                assert ms[k].start(md[k].pose, f"crate-{k}", None)
                started.add(k)
        poses = {k: md[k].pose.copy() for k in starts}
        for k in starts:
            others = {j: (p[0], p[1], r) for j, p in poses.items() if j != k}
            v, w = ms[k].step(poses[k], md[k].v, md[k].w, others, None, DT)
            md[k].step(v, w, DT)
        both_docked |= all(x.phase is em.Phase.EXCHANGE for x in ms.values())
        dmin = min(dmin, float(np.linalg.norm(md["loader_A"].pose[:2] - md["loader_B"].pose[:2])))
        clock["t"] += DT
    assert all(x.success for x in ms.values()), {k: (x.phase.value, x.error_code, x.log[-2:]) for k, x in ms.items()}
    assert not both_docked, "두 대가 동시에 교환대에 도킹했다"
    assert dmin > 2 * r * 0.9, f"두 대가 너무 가까웠다: {dmin:.2f} m"
    for k, p in starts.items():
        assert np.hypot(md[k].pose[0] - p[0], md[k].pose[1] - p[1]) < 0.03
    print(f"    두 대 모두 왕복 {clock['t']:.1f} s, 가장 가까웠던 거리 {dmin:.2f} m")


if __name__ == "__main__":
    sys.exit(run_all(globals()))
