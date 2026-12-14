"""경로 계획: 도로 지도 위에서 '가장 빨리 도착하는 길'을 A* 로 찾는다 (flowchart LE4, navigation_controller.py 자리).

탐색 상태는 (교차점, 차체 방향) 이다. 통로 안에서는 돌 수 없고 회전에 시간이 들기 때문에 방향을 같이 본다.
비용 = 주행 시간 + 회전 시간 [s]. 후진은 같은 거리라도 시간에 벌점을 곱한다.
다른 로봇의 좌표를 받으면, 그 로봇이 걸쳐 있는 구간·교차점을 막힌 것으로 보고 탐색에서 뺀다.
"""

from __future__ import annotations

import heapq
import itertools
import math
from dataclasses import dataclass, field

import numpy as np

from .road_graph import RoadGraph, wrap

EPS = 1e-6


@dataclass(frozen=True)
class PlanConfig:
    turn_rate: float = 0.5  # 회전 시간 계산에 쓰는 평균 각속도 [rad/s]
    turn_overhead_s: float = 1.5  # 회전 한 번마다 드는 정지·출발 시간
    reverse_penalty: float = 1.5  # 후진 주행 시간에 곱하는 값 (뒤를 못 보므로 덜 고른다)
    other_radius: float = 0.50  # 다른 로봇을 감싸는 원의 반지름 기본값 [m] (⚠ 가정값)
    block_margin: float = 0.10  # 차체와 다른 로봇 사이에 남길 틈 [m]
    snap_dist: float = 0.15  # 출발 자세가 도로에서 이만큼 안에 있어야 한다 [m]
    node_tol: float = 0.05  # 교차점 위에 있다고 보는 거리 [m]
    align_tol: float = math.radians(20.0)  # 구간 중간에서 출발할 때 차체 방향이 구간과 이만큼 안으로 나란해야 한다
    exclude_kinds: tuple = ("dock",)  # 경로 주행에 쓰지 않는 구간 종류

    def __post_init__(self):
        if min(self.turn_rate, self.reverse_penalty) <= 0 or self.turn_overhead_s < 0:
            raise ValueError("turn_rate, reverse_penalty 는 0 보다 커야 한다")

    def turn_time(self, angle: float) -> float:
        return abs(angle) / self.turn_rate + self.turn_overhead_s

    def drive_time(self, dist: float, v_max: float, reverse: bool) -> float:
        return dist / v_max * (self.reverse_penalty if reverse else 1.0)


@dataclass(frozen=True)
class Step:
    """경로의 한 동작. drive = 구간을 따라 node 까지 간다, turn = node 에서 heading 으로 제자리 회전."""

    kind: str
    node: str
    heading: float  # drive: 달리는 동안의 차체 방향, turn: 회전 뒤 차체 방향 [rad]
    edge: str | None = None
    frm: str | None = None  # drive 의 출발 교차점. None = 구간 중간(지금 자리)에서 출발
    reverse: bool = False
    cost: float = 0.0


@dataclass
class Route:
    steps: list
    cost: float  # 예상 소요 시간 [s]
    blocked_edges: frozenset = frozenset()
    blocked_nodes: frozenset = frozenset()

    @property
    def edges(self) -> list:
        return [s.edge for s in self.steps if s.kind == "drive"]

    @property
    def nodes(self) -> list:
        return [s.node for s in self.steps if s.kind == "drive"]

    @property
    def turns(self) -> int:
        return sum(s.kind == "turn" for s in self.steps)


@dataclass(frozen=True)
class Location:
    """로봇이 도로 지도의 어디에 있는가. node 가 있으면 교차점 위, 없으면 edge 의 a 끝에서 s [m]."""

    node: str | None = None
    edge: str | None = None
    s: float = 0.0


def locate(graph: RoadGraph, pose, cfg: PlanConfig = PlanConfig()) -> Location | None:
    xy = np.asarray(pose[:2], float)
    near = min(graph.nodes.values(), key=lambda n: (round(float(np.linalg.norm(n.xy - xy)), 9), n.id))
    if np.linalg.norm(near.xy - xy) <= cfg.node_tol:
        return Location(node=near.id)
    p = graph.project(xy)
    return Location(edge=p.edge, s=p.s) if p.dist <= cfg.snap_dist else None


def _clear_dist(graph: RoadGraph, radius: float, cfg: PlanConfig, turning: bool) -> float:
    own = graph.footprint.turn_radius if turning else graph.footprint.half_width
    return own + radius + cfg.block_margin


def _others(others, cfg: PlanConfig) -> list:
    """{id: (x, y)} 또는 {id: (x, y, 반지름)} → [(x, y, r)]."""
    out = []
    for o in (others or {}).values():
        out.append((float(o[0]), float(o[1]), float(o[2]) if len(o) > 2 else cfg.other_radius))
    return out


def occupancy(graph: RoadGraph, others, cfg: PlanConfig = PlanConfig()) -> tuple[frozenset, frozenset]:
    """다른 로봇 좌표 → (막힌 구간, 막힌 교차점).

    구간: 중심선에서 (내 차체 폭의 절반 + 상대 반지름 + 틈) 안에 상대가 있으면 막힘.
    교차점: 거기서 돌 수 있어야 하므로 (내 회전 반경 + 상대 반지름 + 틈) 안이면 막힘.
            돌지 않는 교차점(도킹 자리, 통로 안 정지점)은 구간과 같은 기준으로 본다.
    """
    be, bn = set(), set()
    for x, y, r in _others(others, cfg):
        for e in graph.edges:
            if graph.project_on((x, y), e).dist < _clear_dist(graph, r, cfg, False):
                be.add(e)
        for n in graph.nodes.values():
            if math.hypot(n.x - x, n.y - y) < _clear_dist(graph, r, cfg, n.can_turn):
                bn.add(n.id)
    return frozenset(be), frozenset(bn)


def ahead_blocked(graph: RoadGraph, edge_id: str, s_from: float, s_to: float, others, cfg: PlanConfig = PlanConfig()) -> bool:
    """구간의 s_from → s_to 사이(가는 쪽)에 다른 로봇이 있는가. 내 뒤에 있는 로봇은 보지 않는다."""
    lo, hi = min(s_from, s_to), max(s_from, s_to)
    for x, y, r in _others(others, cfg):
        p = graph.project_on((x, y), edge_id)
        reach = _clear_dist(graph, r, cfg, False)
        if p.dist < reach and lo - EPS <= p.s <= hi + reach and (p.s - s_from) * (s_to - s_from) > 0:
            return True
    return False


def plan(graph: RoadGraph, pose, goal: str, goal_heading: float | None = None, others=None,
         cfg: PlanConfig = PlanConfig(), blocked_edges=(), blocked_nodes=()) -> Route | None:
    """pose (x, y, yaw) 에서 goal 교차점(, goal_heading 방향)까지의 가장 빠른 경로. 길이 없으면 None.

    others: 다른 로봇 {id: (x, y[, 반지름])}. blocked_*: 그 밖에 못 쓰는 구간·교차점 (예: 남이 예약한 것).
    """
    if goal not in graph.nodes:
        raise KeyError(f"목표 교차점이 지도에 없다: {goal}")
    occ_e, occ_n = occupancy(graph, others, cfg)
    be, bn = frozenset(occ_e | set(blocked_edges)), frozenset(occ_n | set(blocked_nodes))
    loc = locate(graph, pose, cfg)
    if loc is None or goal in bn:
        return None
    yaw = float(pose[2])
    gxy = graph.nodes[goal].xy
    v_top = max(e.v_max for e in graph.edges.values())

    def h(node_id: str) -> float:  # 직선 거리를 가장 빠른 속도로 가는 시간 = 실제보다 크지 않다
        return float(np.linalg.norm(graph.nodes[node_id].xy - gxy)) / v_top

    def key(node_id: str, heading: float):
        return node_id, round(wrap(heading), 5)

    tick = itertools.count()
    best, parent, heap = {}, {}, []

    def push(node_id, heading, g, prev, step):
        k = key(node_id, heading)
        if g < best.get(k, math.inf) - 1e-9:
            best[k] = g
            parent[k] = (prev, step)
            heapq.heappush(heap, (g + h(node_id), next(tick), g, node_id, wrap(heading)))

    def usable(e) -> bool:
        return e.kind not in cfg.exclude_kinds

    if loc.node is not None:
        if not graph.nodes[loc.node].can_turn:  # 돌 수 없는 자리: 차체가 구간과 거의 나란하면 그 방향으로 서 있다고 본다
            axes = [wrap(graph.heading(eid, loc.node) + k) for eid in graph.incident(loc.node) for k in (0.0, math.pi)]
            near = min(axes, key=lambda a: abs(wrap(yaw - a)), default=yaw)
            if abs(wrap(yaw - near)) <= cfg.align_tol:
                yaw = near
        push(loc.node, yaw, 0.0, None, None)
    else:
        e = graph.edges[loc.edge]
        if usable(e):
            length = graph.length(e.id)
            for end, s_end in ((e.b, length), (e.a, 0.0)):
                th = graph.heading(e.id, e.other(end))  # end 쪽으로 가는 방향
                if abs(wrap(yaw - th)) <= cfg.align_tol:
                    rev = False
                elif abs(wrap(yaw - th - math.pi)) <= cfg.align_tol and e.reverse_ok:
                    rev = True
                else:
                    continue
                if end in bn or ahead_blocked(graph, e.id, loc.s, s_end, others, cfg) or e.id in set(blocked_edges):
                    continue
                c = cfg.drive_time(abs(s_end - loc.s), e.v_max, rev)
                hd = wrap(th + math.pi) if rev else th
                push(end, hd, c, None, Step("drive", end, hd, e.id, None, rev, c))

    done = set()
    while heap:
        _, _, g, n, hd = heapq.heappop(heap)
        k = key(n, hd)
        if k in done or g > best[k] + 1e-9:
            continue
        done.add(k)
        if n == goal and (goal_heading is None or abs(wrap(hd - goal_heading)) < 1e-4):
            steps = []
            while parent[k][1] is not None:
                prev, step = parent[k]
                steps.append(step)
                if prev is None:
                    break
                k = prev
            return Route(steps[::-1], g, be, bn)
        node = graph.nodes[n]
        if node.can_turn:
            targets = {}  # 반올림한 값 → 정확한 값 (같은 방향을 두 번 넣지 않으려고)
            for eid in graph.incident(n):
                th = graph.heading(eid, n)
                targets.setdefault(round(th, 5), th)
                if graph.edges[eid].reverse_ok:
                    targets.setdefault(round(wrap(th + math.pi), 5), wrap(th + math.pi))
            if n == goal and goal_heading is not None:
                targets[round(wrap(goal_heading), 5)] = wrap(goal_heading)
            for _, t in sorted(targets.items()):
                ang = abs(wrap(t - hd))
                if ang > 1e-4:
                    c = cfg.turn_time(ang)
                    push(n, t, g + c, k, Step("turn", n, t, cost=c))
        for eid in graph.incident(n):
            e = graph.edges[eid]
            m = e.other(n)
            if not usable(e) or eid in be or m in bn:
                continue
            th = graph.heading(eid, n)
            if abs(wrap(hd - th)) < 1e-4:
                rev = False
            elif abs(wrap(hd - th - math.pi)) < 1e-4 and e.reverse_ok:
                rev = True
            else:
                continue
            c = cfg.drive_time(graph.length(eid), e.v_max, rev)
            push(m, hd, g + c, k, Step("drive", m, hd, eid, n, rev, c))
    return None


@dataclass
class Leg:
    """끊지 않고 한 번에 달리는 직선 (같은 방향으로 이어진 drive 를 묶은 것) 또는 제자리 회전 하나."""

    kind: str  # "drive" | "turn"
    heading: float
    node: str  # 끝나는 교차점
    edges: list = field(default_factory=list)
    nodes: list = field(default_factory=list)  # drive 가 지나가는 교차점 (도착 순서)
    frm: str | None = None
    reverse: bool = False


def legs(route: Route) -> list:
    """Route.steps → Leg 목록. 방향을 바꾸지 않고 이어지는 구간은 교차점에서 멈추지 않고 지나간다."""
    out: list = []
    for s in route.steps:
        if s.kind == "turn":
            out.append(Leg("turn", s.heading, s.node))
        elif out and out[-1].kind == "drive" and abs(wrap(out[-1].heading - s.heading)) < 1e-4 and out[-1].reverse == s.reverse:
            out[-1].edges.append(s.edge)
            out[-1].nodes.append(s.node)
            out[-1].node = s.node
        else:
            out.append(Leg("drive", s.heading, s.node, [s.edge], [s.node], s.frm, s.reverse))
    return out
