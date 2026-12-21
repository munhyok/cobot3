"""transport 단독 테스트: 계획 → 예약 → 주행을 차동 구동 모델로 끝까지 돌린다.  python3 test/test_transport.py"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

from _common import HARVESTER, SOUTH, START, DiffDriveModel, graph, run_all, run_fleet  # noqa: E402
from strawberry_transport.core.road_graph import wrap  # noqa: E402
from strawberry_transport.core.traffic import TrafficManager  # noqa: E402
from strawberry_transport.core.transport import (  # noqa: E402
    OFF_ROAD, PATH_BLOCKED, PATH_DEVIATION, TRAFFIC_CONFLICT, TransportConfig, TransportController, TransportState)

G = graph()


def make(robot_id="A", pose=START, tm=None, cfg=None, tau=0.05):
    tm = tm or TrafficManager.for_graph(G)
    return TransportController(robot_id, G, tm, cfg=cfg), DiffDriveModel(pose, tau), tm


def drives(c):
    return [note for _, state, note in c.log if state == "DRIVING"]


def test_aisle_to_station_approach_point():
    for tau in (0.05, 0.2):
        c, m, tm = make(tau=tau)
        c.start("S", SOUTH)
        t, dmin = run_fleet({"A": c}, {"A": m}, lambda t: HARVESTER)
        assert c.arrived and c.error_code == "", (c.state, c.error_code, c.log[-1])
        assert drives(c) == ["전진 aisle2 → E2", "전진 east23 → east34 → E4", "전진 aisle4 → link → S"], drives(c)
        s = G.nodes["S"]
        assert np.hypot(m.pose[0] - s.x, m.pose[1] - s.y) < 0.01 and abs(wrap(m.pose[2] - SOUTH)) < math.radians(0.6)
        assert c.max_lateral_seen < 0.01 and dmin > 0.89 and 45.0 < t < 60.0, (c.max_lateral_seen, dmin, t)
        assert tm.held_by("A") == {"S"}  # 지나온 구간은 다 돌려주고 서 있는 자리만 갖고 있다
        assert c.replans == 1


def test_reservation_follows_the_robot():
    c, m, tm = make()
    c.start("S", SOUTH)
    seen = {}
    run_fleet({"A": c}, {"A": m}, lambda t: HARVESTER,
              on_step=lambda t: seen.setdefault((c.state.value, c.leg_index), set(tm.held_by("A"))))
    assert seen[("DRIVING", 0)] == {"aisle2", "E2"}
    assert seen[("TURNING", 1)] == {"E2"}
    assert seen[("DRIVING", 2)] == {"E2", "east23", "E3", "east34", "E4"}  # 한 번에 달리는 직선은 통째로 예약한다
    assert seen[("DRIVING", 4)] == {"E4", "aisle4", "W4", "link", "S"}


def test_waits_while_blocked_then_goes():
    c, m, _ = make()
    c.start("S", SOUTH)
    # 앞(동쪽 도로)이 12 초 동안 막혀 있다. 뒤는 수확 로봇
    t, dmin = run_fleet({"A": c}, {"A": m}, lambda t: {**HARVESTER, **({"x": (2.0, 0.7)} if t < 12.0 else {})})
    states = [s for _, s, _ in c.log]
    assert states[:2] == ["PLANNING", "WAITING"] and "PATH_BLOCKED" in c.log[1][2], c.log[:3]
    first_drive = next(tt for tt, s, _ in c.log if s == "DRIVING")
    assert 12.0 <= first_drive < 13.1 and c.arrived and c.replans >= 12, (first_drive, c.replans)
    assert dmin > 0.89


def test_gives_up_after_wait_timeout_without_moving():
    c, m, _ = make(cfg=TransportConfig(wait_timeout_s=8.0))
    c.start("S", SOUTH)
    t, _ = run_fleet({"A": c}, {"A": m}, lambda t: {**HARVESTER, "x": (2.0, 0.7)})
    assert c.state is TransportState.FAILED and c.error_code == PATH_BLOCKED and 8.0 < t < 9.5, (c.state, c.error_code, t)
    assert np.allclose(m.pose, START)


def test_robot_appearing_ahead_holds_then_replans():
    c, m, _ = make()
    c.start("S", SOUTH)
    # 통로4 를 서쪽으로 달리는 중(27 s 쯤)에 통로4 가운데에 다른 로봇이 나타나 계속 서 있다
    t, dmin = run_fleet({"A": c}, {"A": m}, lambda t: {**HARVESTER, **({"x": (0.0, 3.0)} if t > 27.0 else {})})
    assert c.arrived, (c.state, c.error_code, c.log[-3:])
    notes = [n for _, _, n in c.log]
    assert any("직선 중간에서 다시 계획" in n for n in notes), notes
    assert drives(c)[2:] == ["전진 aisle4 → link → S", "후진 aisle4 → E4", "전진 east34 → E3", "전진 aisle3 → W3",
                             "전진 west34 → W4", "전진 link → S"], drives(c)
    assert dmin > 0.89 and c.max_lateral_seen < 0.01  # 다른 로봇과는 (차체 폭의 절반 + 상대 반지름 + 틈) 보다 가까워지지 않는다


def test_short_block_ahead_only_pauses():
    c, m, _ = make()
    c.start("S", SOUTH)
    t, dmin = run_fleet({"A": c}, {"A": m}, lambda t: {**HARVESTER, **({"x": (0.0, 3.0)} if 27.0 < t < 30.0 else {})})
    assert c.arrived and drives(c) == ["전진 aisle2 → E2", "전진 east23 → east34 → E4", "전진 aisle4 → link → S"]
    assert c.replans == 1 and 53.0 < t < 63.0 and dmin > 0.89, (c.replans, t, dmin)


def test_three_robots_share_the_roads():
    tm = TrafficManager.for_graph(G)
    starts = {"A": ((0.9, -0.06, 0.0), "S", SOUTH), "B": ((-1.5, 3.0, 0.0), "E0", None), "C": ((0.5, -3.06, math.pi), "W3", None)}
    ctrls, models = {}, {}
    for k, (pose, goal, gh) in starts.items():
        ctrls[k], models[k], _ = make(k, pose, tm)
        ctrls[k].start(goal, gh)
    held = []
    t, dmin = run_fleet(ctrls, models, on_step=lambda t: held.append([tm.held_by(k) for k in ctrls]))
    assert all(c.arrived for c in ctrls.values()), {k: (c.state.value, c.error_code) for k, c in ctrls.items()}
    for k, (_, goal, _) in starts.items():
        assert np.linalg.norm(models[k].pose[:2] - G.nodes[goal].xy) < 0.01, k
    assert dmin > 2 * G.footprint.turn_radius, dmin  # 두 로봇이 제자리에서 돌아도 닿지 않는 거리
    assert all(not (a & b) and not (a & c) and not (b & c) for a, b, c in held)  # 같은 구간을 두 대가 가진 적이 없다
    assert any(s == "WAITING" for c in ctrls.values() for _, s, _ in c.log)  # 누군가는 기다렸다 (길이 실제로 겹친다)
    # 곧 풀릴 길을 두고 통로를 되돌아가지 않는다: C 는 W0 에서 기다렸다가 서쪽 도로로 간다
    assert drives(ctrls["C"]) == ["전진 aisle0 → W0", "전진 west01 → west12 → west23 → W3"], drives(ctrls["C"])
    assert t < 70.0, t


def test_head_on_deadlock_fails_safely():
    # 서쪽 도로에서 서로의 자리로 가려는 두 대: 목표 자리에 상대가 있어 둘 다 길이 없다 (이 방식의 한계)
    tm = TrafficManager.for_graph(G)
    cfg = TransportConfig(wait_timeout_s=6.0)
    ca, ma, _ = make("A", (-1.5, -1.56, math.pi / 2), tm, cfg)
    cb, mb, _ = make("B", (-1.5, 1.44, -math.pi / 2), tm, cfg)
    ca.start("W3", None)
    cb.start("W1", None)
    t, dmin = run_fleet({"A": ca, "B": cb}, {"A": ma, "B": mb})
    assert ca.state is cb.state is TransportState.FAILED and {ca.error_code, cb.error_code} <= {PATH_BLOCKED, TRAFFIC_CONFLICT}
    assert abs(dmin - 3.0) < 1e-6 and t < 8.0  # 아무도 움직이지 않고 끝났다


def test_reserved_route_makes_second_robot_detour_or_wait():
    tm = TrafficManager.for_graph(G)
    tm.reserve("X", ["aisle4"], now=0.0, entered=True)  # 좌표는 안 보이지만 통로4 를 예약해 둔 로봇
    c, m, _ = make("A", START, tm)
    c.start("S", SOUTH)
    run_fleet({"A": c}, {"A": m}, lambda t: HARVESTER)
    assert c.arrived and "전진 aisle3 → W3" in drives(c) and not any("aisle4" in d for d in drives(c)), drives(c)
    tm2 = TrafficManager.for_graph(G)
    tm2.reserve("X", ["S"], now=0.0, entered=True)  # 목표 자리를 남이 예약: 예약 충돌로 기다리다 실패
    c2, m2, _ = make("A", START, tm2, TransportConfig(wait_timeout_s=5.0))
    c2.start("S", SOUTH)
    run_fleet({"A": c2}, {"A": m2}, lambda t: HARVESTER)
    assert c2.state is TransportState.FAILED and c2.error_code == TRAFFIC_CONFLICT, (c2.state, c2.error_code)


def test_deviation_and_off_road_stop_the_robot():
    c, m, _ = make()
    c.start("S", SOUTH)
    pushed = []

    def shove(t):
        if t > 3.0 and not pushed:
            m.pose[1] += 0.10  # 누가 로봇을 옆으로 10 cm 밀었다
            pushed.append(t)

    run_fleet({"A": c}, {"A": m}, lambda t: HARVESTER, on_step=shove)
    assert c.state is TransportState.FAILED and c.error_code == PATH_DEVIATION, (c.state, c.error_code)
    assert c.step(m.pose, 0.0, 0.0, {}, 1 / 60) == (0.0, 0.0)
    c2, m2, _ = make(pose=(0.9, 0.3, 0.0))
    c2.start("S", SOUTH)
    run_fleet({"A": c2}, {"A": m2})
    assert c2.state is TransportState.FAILED and c2.error_code == OFF_ROAD
    try:
        c2.start("nowhere")
    except KeyError:
        return
    raise AssertionError("없는 목표를 받아들임")


if __name__ == "__main__":
    sys.exit(run_all(globals()))
