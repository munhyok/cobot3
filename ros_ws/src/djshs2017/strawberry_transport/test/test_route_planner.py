"""route_planner 단독 테스트.  python3 test/test_route_planner.py"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from _common import HARVESTER, SOUTH, START, graph, run_all  # noqa: E402
from strawberry_transport.core import route_planner as rp  # noqa: E402
from strawberry_transport.core.road_graph import wrap  # noqa: E402

G = graph()
CFG = rp.PlanConfig()


def brute_force(g, pose, goal, goal_heading, blocked_e=(), blocked_n=(), cfg=CFG):
    """A* 와 따로 짠 확인용 계산: 모든 (교차점, 방향) 의 비용을 더 줄지 않을 때까지 고쳐 나간다 (우선순위·휴리스틱 없음)."""
    loc = rp.locate(g, pose, cfg)
    heads = [wrap(k * math.pi / 2) for k in range(4)]
    cost = {(n, k): math.inf for n in g.nodes for k in range(4)}

    def idx(hd):
        return min(range(4), key=lambda k: abs(wrap(heads[k] - hd)))

    assert loc.edge is not None
    if loc.edge in blocked_e:  # 지금 서 있는 구간이 막혔으면 움직이지 않는다
        return math.inf
    e = g.edges[loc.edge]
    for end, s_end in ((e.a, 0.0), (e.b, g.length(e.id))):
        th = g.heading(e.id, e.other(end))
        for rev in (False, True):
            hd = wrap(th + (math.pi if rev else 0.0))
            if abs(wrap(pose[2] - hd)) < 1e-6 and end not in blocked_n:
                cost[end, idx(hd)] = abs(s_end - loc.s) / e.v_max * (cfg.reverse_penalty if rev else 1.0)
    changed = True
    while changed:
        changed = False
        for (n, k), c in list(cost.items()):
            if c == math.inf:
                continue
            nxt = []
            if g.nodes[n].can_turn:
                nxt += [((n, j), abs(wrap(heads[j] - heads[k])) / cfg.turn_rate + cfg.turn_overhead_s) for j in range(4) if j != k]
            for eid in g.incident(n):
                ed = g.edges[eid]
                if ed.kind == "dock" or eid in blocked_e or ed.other(n) in blocked_n:
                    continue
                th = g.heading(eid, n)
                for rev in (False, True):
                    if abs(wrap(heads[k] - th - (math.pi if rev else 0.0))) < 1e-6:
                        nxt.append(((ed.other(n), k), g.length(eid) / ed.v_max * (cfg.reverse_penalty if rev else 1.0)))
            for key, dc in nxt:
                if c + dc < cost[key] - 1e-12:
                    cost[key] = c + dc
                    changed = True
    return cost[goal, idx(goal_heading)]


def describe(route):
    return [s.edge if s.kind == "drive" else f"turn@{s.node}" for s in route.steps]


def test_route_from_aisle_to_station_behind_harvester():
    r = rp.plan(G, START, "S", SOUTH, HARVESTER)
    assert describe(r) == ["aisle2", "turn@E2", "east23", "east34", "turn@E4", "aisle4", "link", "turn@S"], describe(r)
    assert not any(s.reverse for s in r.steps) and r.turns == 3
    assert abs(r.steps[-1].heading - SOUTH) < 1e-6
    # 비용을 손으로 계산: 주행 1.1/0.3 + 3.06/0.5 + 3.5/0.3 + 3.3/0.5, 회전 3 × (90° / 0.5 + 1.5)
    want = 1.1 / 0.3 + 3.06 / 0.5 + 3.5 / 0.3 + 3.3 / 0.5 + 3 * (math.pi / 2 / 0.5 + 1.5)
    assert abs(r.cost - want) < 1e-6 and abs(sum(s.cost for s in r.steps) - r.cost) < 1e-9, (r.cost, want)
    assert [(leg.kind, leg.node, leg.edges) for leg in rp.legs(r)] == [
        ("drive", "E2", ["aisle2"]), ("turn", "E2", []), ("drive", "E4", ["east23", "east34"]), ("turn", "E4", []),
        ("drive", "S", ["aisle4", "link"]), ("turn", "S", [])]


def test_astar_cost_equals_exhaustive_search():
    n = 0
    for x in (-0.5, 0.9, 1.6):
        for i, y in enumerate((-3.06, -1.56, -0.06, 1.44, 3.00)):
            for yaw in (0.0, math.pi):
                for be in ((), ("aisle4",), ("east23", "west12"), ("aisle3", "aisle4", "west23")):
                    for gh in (SOUTH, 0.0):
                        r = rp.plan(G, (x, y, yaw), "S", gh, blocked_edges=be)
                        want = brute_force(G, (x, y, yaw), "S", gh, be)
                        got = math.inf if r is None else r.cost
                        assert abs(got - want) < 1e-6 or got == want, ((x, y, yaw), be, gh, got, want)
                        n += 1
    assert n == 240


def test_other_robot_in_aisle_forces_detour():
    r = rp.plan(G, START, "S", SOUTH, {**HARVESTER, "b": (0.5, 3.0)})  # 통로4 에 다른 로봇
    assert describe(r) == ["aisle2", "turn@E2", "east23", "turn@E3", "aisle3", "turn@W3", "west34", "turn@W4", "link",
                           "turn@S"], describe(r)
    assert "aisle4" in r.blocked_edges and "aisle3" not in r.blocked_edges
    free = rp.plan(G, START, "S", SOUTH, HARVESTER)
    assert r.cost > free.cost and r.turns == free.turns + 2


def test_robot_behind_does_not_block_but_robot_ahead_does():
    east = rp.plan(G, START, "S", SOUTH, HARVESTER)  # 수확 로봇은 뒤(서쪽) 0.9 m: 동쪽으로 나가는 데는 상관없다
    assert east.steps[0].node == "E2" and not east.steps[0].reverse
    alone = rp.plan(G, START, "S", SOUTH)  # 혼자면 후진으로 서쪽으로 나가는 쪽이 빠르다
    assert alone.steps[0].node == "W2" and alone.steps[0].reverse and alone.cost < east.cost
    ahead = rp.plan(G, START, "S", SOUTH, {"x": (1.5, -0.06)})  # 앞(동쪽)에 있으면 서쪽으로
    assert ahead.steps[0].node == "W2"
    assert rp.plan(G, START, "S", SOUTH, {**HARVESTER, "x": (1.5, -0.06)}) is None  # 앞뒤가 다 막히면 길이 없다
    assert rp.ahead_blocked(G, "aisle2", 2.4, 3.5, {"x": (1.5, -0.06)}) and not rp.ahead_blocked(G, "aisle2", 2.4, 3.5, HARVESTER)


def test_never_turns_inside_an_aisle():
    for yaw in (0.0, math.pi):
        for others in (None, HARVESTER, {"x": (1.5, -0.06)}):
            r = rp.plan(G, (0.9, -0.06, yaw), "S", SOUTH, others)
            turn_nodes = [s.node for s in r.steps if s.kind == "turn"]
            assert all(G.nodes[n].can_turn for n in turn_nodes) and r.steps[0].kind == "drive"
            assert abs(wrap(r.steps[0].heading - yaw)) < 1e-6  # 통로를 빠져나올 때까지 차체 방향은 그대로
    assert rp.plan(G, (0.9, -0.06, math.pi / 2), "S", SOUTH) is None  # 통로 안에서 옆을 보고 있으면 계획하지 않는다


def test_occupancy_radii():
    be, bn = rp.occupancy(G, {"x": (2.0, 0.7)})  # 동쪽 도로 위, E2 와 E3 사이
    assert "east23" in be and bn == {"E2", "E3"}, (be, bn)
    be, bn = rp.occupancy(G, {"x": (0.5, -0.06)})  # 통로 가운데: 그 통로만 막힌다
    assert be == {"aisle2"} and not bn, (be, bn)
    be2, _ = rp.occupancy(G, {"x": (0.5, -0.06, 1.3)})  # 반지름을 크게 주면 옆 통로까지
    assert {"aisle1", "aisle2", "aisle3"} <= be2
    assert rp.occupancy(G, None) == (frozenset(), frozenset())


def test_start_on_node_goal_blocked_and_off_road():
    r = rp.plan(G, (-1.5, 3.0, 2.8), "S", SOUTH)  # W4 위, 방향은 아무렇게나 (서쪽에 가깝다)
    assert describe(r) == ["turn@W4", "link", "turn@S"] and abs(abs(r.steps[0].heading) - math.pi) < 1e-5 and not r.steps[1].reverse
    r = rp.plan(G, (-1.5, 3.0, 0.3), "S", SOUTH)  # 동쪽에 가까우면 크게 도는 것보다 후진이 빠르다 (비용 모델 그대로)
    assert describe(r) == ["turn@W4", "link", "turn@S"] and abs(r.steps[0].heading) < 1e-5 and r.steps[1].reverse
    assert rp.plan(G, (-4.8, 3.0, SOUTH), "S", SOUTH).steps == []  # 이미 목표에 목표 방향으로 서 있다
    assert rp.plan(G, START, "S", SOUTH, {**HARVESTER, "x": (-4.8, 3.0)}) is None  # 목표 자리에 다른 로봇
    assert rp.plan(G, (0.9, 0.2, 0.0), "S", SOUTH) is None and rp.locate(G, (0.9, 0.2, 0.0)) is None  # 도로 밖
    assert rp.plan(G, START, "S", SOUTH, blocked_nodes=("E2", "W2")) is None
    assert "dock" not in rp.plan(G, START, "W0", None, HARVESTER).edges
    try:
        rp.plan(G, START, "nowhere")
    except KeyError:
        return
    raise AssertionError("없는 목표를 받아들임")


if __name__ == "__main__":
    sys.exit(run_all(globals()))
