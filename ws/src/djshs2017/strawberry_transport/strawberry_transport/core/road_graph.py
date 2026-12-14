"""도로 지도: 적재 로봇이 다닐 수 있는 길을 교차점(Node)과 구간(Edge)으로 적은 것.

로봇은 구간의 중심선 위로만 다니고, 방향은 교차점에서만 제자리 회전으로 바꾼다.
좌표는 map 좌표계(= Isaac world)에서 base_link 가 지나는 자리다. 단위 m, rad.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np


def wrap(a: float) -> float:
    """각도를 (-π, π] 로."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class Node:
    id: str
    x: float
    y: float
    can_turn: bool = True  # 여기서 제자리 회전을 해도 되는가

    @property
    def xy(self) -> np.ndarray:
        return np.array([self.x, self.y])


@dataclass(frozen=True)
class Edge:
    id: str
    a: str
    b: str
    kind: str = "road"  # "aisle" (베드 사이 통로) | "road" | "dock" (도킹 제어기가 달리는 구간)
    v_max: float = 0.5
    reverse_ok: bool = True

    def other(self, node_id: str) -> str:
        if node_id == self.a:
            return self.b
        if node_id == self.b:
            return self.a
        raise KeyError(f"{node_id} 는 구간 {self.id} 의 끝이 아니다")


@dataclass(frozen=True)
class Keepout:
    """차체가 닿으면 안 되는 직사각형 (축 정렬)."""

    id: str
    xmin: float
    ymin: float
    xmax: float
    ymax: float
    allow_kinds: tuple = ()

    def distance(self, p) -> float:
        dx = max(self.xmin - p[0], 0.0, p[0] - self.xmax)
        dy = max(self.ymin - p[1], 0.0, p[1] - self.ymax)
        return math.hypot(dx, dy)


@dataclass(frozen=True)
class Footprint:
    length: float = 0.84
    width: float = 0.58

    @property
    def half_width(self) -> float:
        return self.width / 2.0

    @property
    def turn_radius(self) -> float:
        """제자리 회전할 때 차체가 쓸고 지나가는 원의 반지름."""
        return math.hypot(self.length, self.width) / 2.0


@dataclass(frozen=True)
class Projection:
    edge: str
    s: float  # 구간의 a 끝에서 잰 거리 (0 ~ 길이로 잘라 냄)
    dist: float  # 구간까지의 거리


class RoadGraph:
    def __init__(self, nodes, edges, keepouts=(), footprint: Footprint = Footprint(), frame_id: str = "map"):
        self.nodes = {n.id: n for n in nodes}
        self.edges = {e.id: e for e in edges}
        self.keepouts = tuple(keepouts)
        self.footprint = footprint
        self.frame_id = frame_id
        if len(self.nodes) != len(list(nodes)) or len(self.edges) != len(list(edges)):
            raise ValueError("교차점·구간 id 가 겹친다")
        if set(self.nodes) & set(self.edges):
            raise ValueError(f"교차점과 구간이 같은 id 를 쓴다: {sorted(set(self.nodes) & set(self.edges))}")
        self._adj: dict = {n: [] for n in self.nodes}
        for e in self.edges.values():
            if e.a not in self.nodes or e.b not in self.nodes or e.a == e.b:
                raise ValueError(f"구간 {e.id} 의 끝이 잘못됐다: {e.a}, {e.b}")
            if e.v_max <= 0 or self.length(e.id) <= 0:
                raise ValueError(f"구간 {e.id} 의 속도·길이는 0 보다 커야 한다")
            self._adj[e.a].append(e.id)
            self._adj[e.b].append(e.id)

    # ----- 기본 조회 -----
    def incident(self, node_id: str) -> list:
        """교차점에 붙은 구간 id 목록."""
        return list(self._adj[node_id])

    def length(self, edge_id: str) -> float:
        e = self.edges[edge_id]
        return float(np.linalg.norm(self.nodes[e.b].xy - self.nodes[e.a].xy))

    def heading(self, edge_id: str, frm: str) -> float:
        """frm 끝에서 반대쪽 끝을 보는 방향 [rad]."""
        e = self.edges[edge_id]
        d = self.nodes[e.other(frm)].xy - self.nodes[frm].xy
        return math.atan2(d[1], d[0])

    def project_on(self, xy, edge_id: str) -> Projection:
        e = self.edges[edge_id]
        a, b = self.nodes[e.a].xy, self.nodes[e.b].xy
        length = float(np.linalg.norm(b - a))
        s = float(np.clip(np.dot(np.asarray(xy, float) - a, (b - a) / length), 0.0, length))
        return Projection(edge_id, s, float(np.linalg.norm(a + (b - a) * s / length - np.asarray(xy, float))))

    def project(self, xy, exclude_kinds=()) -> Projection:
        """가장 가까운 구간과 그 위의 자리."""
        cands = [self.project_on(xy, e.id) for e in self.edges.values() if e.kind not in exclude_kinds]
        return min(cands, key=lambda p: (round(p.dist, 9), p.edge))

    def with_stop(self, node_id: str, edge_id: str, s: float, min_end: float = 0.2) -> "RoadGraph":
        """구간 edge_id 의 a 끝에서 s [m] 인 자리에 정지점(회전 불가 교차점)을 넣은 새 지도.

        구간은 '<edge_id>.a' (a 끝 ~ 정지점) 와 '<edge_id>.b' (정지점 ~ b 끝) 둘로 나뉜다. 통로 중간이 목적지일 때 쓴다.
        """
        e = self.edges[edge_id]
        length = self.length(edge_id)
        if not min_end <= s <= length - min_end:
            raise ValueError(f"정지점이 구간 {edge_id} 의 끝에 너무 가깝다: s {s:.3f} m (길이 {length:.3f} m, 끝에서 {min_end} m 이상)")
        a, b = self.nodes[e.a].xy, self.nodes[e.b].xy
        xy = a + (b - a) * s / length
        nodes = list(self.nodes.values()) + [Node(node_id, float(xy[0]), float(xy[1]), can_turn=False)]
        edges = [x for x in self.edges.values() if x.id != edge_id]
        edges += [Edge(f"{edge_id}.a", e.a, node_id, e.kind, e.v_max, e.reverse_ok),
                  Edge(f"{edge_id}.b", node_id, e.b, e.kind, e.v_max, e.reverse_ok)]
        return RoadGraph(nodes, edges, self.keepouts, self.footprint, self.frame_id)

    # ----- 지도 검사 -----
    def clearance_report(self, margin: float = 0.05, step: float = 0.02) -> list:
        """차체가 금지 구역에 margin 보다 가까워지는 곳을 글로 돌려준다 (빈 목록 = 문제 없음).

        구간 위에서는 차체 폭의 절반, 회전하는 교차점에서는 회전 반경만큼 떨어져 있어야 한다.
        """
        problems = []
        for e in self.edges.values():
            pts = self._swept_centerline(e.id, step)
            for k in self.keepouts:
                if e.kind in k.allow_kinds:
                    continue
                gap = min(k.distance(p) for p in pts) - self.footprint.half_width
                if gap < margin:
                    problems.append(f"구간 {e.id} ↔ {k.id}: 여유 {gap:+.3f} m < {margin:.3f} m")
        for nd in self.nodes.values():
            if not nd.can_turn:
                continue
            kinds = {self.edges[e].kind for e in self.incident(nd.id)}
            for k in self.keepouts:
                if kinds and kinds <= set(k.allow_kinds):
                    continue
                gap = k.distance(nd.xy) - self.footprint.turn_radius
                if gap < margin:
                    problems.append(f"교차점 {nd.id} 회전 ↔ {k.id}: 여유 {gap:+.3f} m < {margin:.3f} m")
        return problems

    def _swept_centerline(self, edge_id: str, step: float) -> np.ndarray:
        """구간을 달릴 때 차체 중심선이 지나는 점들. 양 끝에서는 차체 길이의 절반만큼 더 나간다."""
        e = self.edges[edge_id]
        a, b = self.nodes[e.a].xy, self.nodes[e.b].xy
        length = self.length(edge_id)
        half = self.footprint.length / 2.0
        n = max(2, int(math.ceil((length + 2 * half) / step)) + 1)
        return a + (np.linspace(-half, length + half, n) / length)[:, None] * (b - a)

    def min_clearance(self, edge_id: str, step: float = 0.02) -> float:
        """구간을 달릴 때 차체와 금지 구역 사이의 가장 작은 틈 [m] (구간 종류가 허용된 금지 구역은 뺀다)."""
        pts = self._swept_centerline(edge_id, step)
        ks = [k for k in self.keepouts if self.edges[edge_id].kind not in k.allow_kinds]
        return min((k.distance(p) for k in ks for p in pts), default=math.inf) - self.footprint.half_width

    # ----- 설정에서 만들기 -----
    @classmethod
    def from_config(cls, cfg: dict) -> "RoadGraph":
        cfg = cfg.get("road_graph", cfg)
        speed = {"aisle": 0.3, "road": 0.5, "dock": 0.25, **cfg.get("speed_m_s", {})}
        nodes, edges = [], []
        ais = cfg.get("aisles")
        if ais:
            ys, xw, xe = list(ais["y_m"]), float(ais["west_x_m"]), float(ais["east_x_m"])
            if ys != sorted(ys) or xw >= xe:
                raise ValueError("aisles.y_m 은 오름차순, west_x_m < east_x_m 이어야 한다")
            for i, y in enumerate(ys):
                nodes += [Node(f"W{i}", xw, float(y)), Node(f"E{i}", xe, float(y))]
                edges.append(Edge(f"aisle{i}", f"W{i}", f"E{i}", "aisle", speed["aisle"]))
                if i:
                    edges.append(Edge(f"west{i - 1}{i}", f"W{i - 1}", f"W{i}", "road", speed["road"]))
                    edges.append(Edge(f"east{i - 1}{i}", f"E{i - 1}", f"E{i}", "road", speed["road"]))
        for n in cfg.get("nodes", []):
            nodes.append(Node(str(n["id"]), float(n["x"]), float(n["y"]), bool(n.get("can_turn", True))))
        for e in cfg.get("edges", []):
            kind = e.get("kind", "road")
            edges.append(Edge(str(e["id"]), str(e["a"]), str(e["b"]), kind, float(e.get("v_max", speed[kind])),
                              bool(e.get("reverse_ok", True))))
        keep = [Keepout(str(k["id"]), float(k["x"][0]), float(k["y"][0]), float(k["x"][1]), float(k["y"][1]),
                        tuple(k.get("allow_kinds", ()))) for k in cfg.get("keepouts", [])]
        fp = cfg.get("footprint", {})
        return cls(nodes, edges, keep, Footprint(float(fp.get("length_m", 0.84)), float(fp.get("width_m", 0.58))),
                   cfg.get("frame_id", "map"))

    @classmethod
    def load(cls, path) -> "RoadGraph":
        import yaml

        return cls.from_config(yaml.safe_load(Path(path).read_text(encoding="utf-8")))
