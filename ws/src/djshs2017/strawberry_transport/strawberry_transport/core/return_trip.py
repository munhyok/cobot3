"""교환 뒤 복귀: 도킹 해제 → 수확 로봇 옆 통로 자리로 돌아간다 (flowchart LE20 ~ LE25, formation_controller.py 자리).

  1) 출발 전 확인 (LE20): 로봇 위에 빈 상자가 있다 · 잠금이 걸려 있다 · 벨트가 멈췄다
  2) 도킹 해제 (LE21): dock 구간과 접근점을 예약하고, 도킹 자리 D 에서 접근점 S 까지 직선 후진. 다 나오면 dock 구간을 돌려준다
  3) 복귀 (LE22 ~ LE23): 수확 로봇의 지금 좌표에서 복귀 자리를 구해, 지도에 정지점으로 넣고 경로 주행으로 간다.
     수확 로봇이 움직여 자리가 바뀌면 목표를 고쳐 다시 계획한다
  4) 도착 판정 (LE24): 자리·방향 오차, 상자 고정. 주행이 실패하면 정해진 횟수까지 다시 계획한다 (LE25 → RETURN_FAILED)

수확 로봇이 서 있는 통로는 지도에서 정지점 앞뒤 두 구간으로 나뉜다. 수확 로봇 쪽 반은 막힌 구간이 되고,
복귀 자리 쪽 반은 비어 있으므로 로봇은 자리 쪽 끝에서만 들어온다 (수확 로봇을 지나쳐 들어오는 길은 없다).
"""

from __future__ import annotations

import dataclasses
import enum
import math
from dataclasses import dataclass

import numpy as np

from . import route_planner as rp
from .path_follower import DriveLeg, FollowConfig
from .road_graph import RoadGraph, wrap
from .traffic import TrafficManager
from .transport import TransportConfig, TransportController

UNDOCK_NOT_READY = "UNDOCK_NOT_READY"
UNDOCK_FAILED = "UNDOCK_FAILED"
RETURN_FAILED = "RETURN_FAILED"
NO_RETURN_SLOT = "NO_RETURN_SLOT"
TRAFFIC_CONFLICT = "TRAFFIC_CONFLICT"
CRATE_LOST = "CRATE_LOST"

STOP_NODE = "G"  # 복귀 자리를 지도에 넣을 때 쓰는 정지점 id


class ReturnState(str, enum.Enum):
    IDLE = "IDLE"
    UNDOCKING = "UNDOCKING"
    RETURNING = "RETURNING"
    ARRIVED = "ARRIVED"
    FAILED = "FAILED"


@dataclass(frozen=True)
class ReturnConfig:
    gap: float = 1.0  # 수확 로봇 중심 ↔ 복귀 자리 [m] (⚠ 가정값. 차체 사이 틈이 남는 값으로 잡는다)
    min_end: float = 0.2  # 복귀 자리는 통로 끝 교차점에서 이만큼은 떨어져 있어야 한다 [m]
    snap_dist: float = 0.30  # 수확 로봇이 통로 중심선에서 이만큼 안에 있어야 그 통로에 있다고 본다 [m]
    slot_tol: float = 0.05  # 복귀 자리가 이만큼 넘게 바뀌면 목표를 고쳐 다시 계획한다 [m]
    max_retries: int = 3  # 주행 실패 뒤 다시 계획하는 횟수 (LE25)
    pos_tol: float = 0.03  # 도착 판정: 자리 오차 [m]
    yaw_tol: float = math.radians(2.0)  # 도착 판정: 방향 오차
    undock_wait_s: float = 30.0  # dock 구간 예약을 기다리는 기한
    undock_max_lateral: float = 0.03  # 도킹 해제 중 중심선에서 벗어나도 되는 한계 [m]

    def __post_init__(self):
        if min(self.gap, self.slot_tol, self.pos_tol, self.yaw_tol, self.undock_wait_s) <= 0 or self.max_retries < 0:
            raise ValueError("ReturnConfig 값이 잘못됐다")


def undock_problems(crate_on_deck: bool, locked: bool, belts_stopped: bool) -> list:
    """출발 전 확인 (LE20). 문제를 글로 돌려준다 (빈 목록 = 출발해도 된다)."""
    out = []
    if not crate_on_deck:
        out.append("로봇 위에 빈 상자가 없다")
    if not locked:
        out.append("상자 잠금이 걸려 있지 않다")
    if not belts_stopped:
        out.append("벨트가 멈추지 않았다")
    return out


@dataclass(frozen=True)
class Slot:
    edge: str  # 통로 구간 id
    s: float  # 그 구간의 a 끝에서 잰 거리 [m]
    x: float
    y: float

    @property
    def xy(self) -> np.ndarray:
        return np.array([self.x, self.y])


def slot_at(graph: RoadGraph, xy, cfg: ReturnConfig = ReturnConfig()) -> Slot | None:
    """좌표 xy 를 가장 가까운 통로 위의 자리로 바꾼다. 통로에서 멀거나 끝에 너무 가까우면 None."""
    aisles = [e.id for e in graph.edges.values() if e.kind == "aisle"]
    if not aisles:
        return None
    p = min((graph.project_on(xy, e) for e in aisles), key=lambda q: (round(q.dist, 9), q.edge))
    length = graph.length(p.edge)
    if p.dist > cfg.snap_dist or not cfg.min_end <= p.s <= length - cfg.min_end:
        return None
    e = graph.edges[p.edge]
    a, b = graph.nodes[e.a].xy, graph.nodes[e.b].xy
    q = a + (b - a) * p.s / length
    return Slot(p.edge, p.s, float(q[0]), float(q[1]))


def formation_slot(graph: RoadGraph, harvester_xy, side: int, cfg: ReturnConfig = ReturnConfig()) -> Slot | None:
    """수확 로봇 좌표 → 복귀 자리. side = +1 이면 통로의 b 끝(동쪽) 쪽, -1 이면 a 끝(서쪽) 쪽으로 gap 만큼 떨어진 점.

    수확 로봇이 통로 위에 없거나, 자리가 통로 밖으로 나가면 None.
    """
    aisles = [e.id for e in graph.edges.values() if e.kind == "aisle"]
    if not aisles or side not in (1, -1):
        return None
    p = min((graph.project_on(harvester_xy, e) for e in aisles), key=lambda q: (round(q.dist, 9), q.edge))
    if p.dist > cfg.snap_dist:
        return None
    e = graph.edges[p.edge]
    length = graph.length(p.edge)
    s = p.s + side * cfg.gap
    if not cfg.min_end <= s <= length - cfg.min_end:
        return None
    a, b = graph.nodes[e.a].xy, graph.nodes[e.b].xy
    q = a + (b - a) * s / length
    return Slot(p.edge, s, float(q[0]), float(q[1]))


class ReturnController:
    """한 주기(step)마다 자세·속도·다른 로봇 좌표·복귀 자리를 받고 (v, w) 를 돌려준다."""

    def __init__(self, robot_id: str, graph: RoadGraph, traffic: TrafficManager, dock_node: str = "D", approach_node: str = "S",
                 plan_cfg: rp.PlanConfig | None = None, follow_cfg: FollowConfig | None = None,
                 transport_cfg: TransportConfig | None = None, cfg: ReturnConfig | None = None, stop_node: str = STOP_NODE):
        """stop_node: 복귀 자리 정지점의 id. 로봇 여러 대가 장부 하나를 같이 쓰면 로봇마다 다른 이름을 준다."""
        self.robot_id = robot_id
        self.stop_node = stop_node
        self.base_graph = graph
        self.traffic = traffic
        base = plan_cfg or rp.PlanConfig()
        cfg = cfg or ReturnConfig()
        # 교차점 위에 있다고 보는 거리를 도착 판정보다 작게 잡는다 (자리가 조금 옮겨 갔을 때 '이미 도착' 으로 넘기지 않게)
        self.plan_cfg = dataclasses.replace(base, node_tol=min(base.node_tol, 0.5 * cfg.pos_tol))
        self.follow_cfg = follow_cfg or FollowConfig()
        self.transport_cfg = transport_cfg
        self.cfg = cfg
        self.dock_node, self.approach_node = dock_node, approach_node
        docks = [e for e in graph.incident(dock_node) if approach_node in (graph.edges[e].a, graph.edges[e].b)]
        if len(docks) != 1:
            raise ValueError(f"{dock_node} ↔ {approach_node} 를 잇는 구간이 하나가 아니다")
        self.dock_edge = docks[0]
        self.state = ReturnState.IDLE
        self.error_code = ""
        self.t = 0.0
        self.log: list = []  # (시각, 상태, 설명)
        self.retries = 0
        self.retargets = 0  # 복귀 자리가 바뀌어 목표를 고친 횟수
        self.undock_max_lateral = 0.0
        self.max_lateral_seen = 0.0
        self.slot: Slot | None = None
        self.graph: RoadGraph | None = None  # 정지점을 넣은 지도 (복귀 중에만)
        self.transport: TransportController | None = None
        self.heading: float | None = None
        self._motion: DriveLeg | None = None
        self._reserved = False
        self._n_tlog = 0

    # ----- 바깥에서 보는 것 -----
    @property
    def done(self) -> bool:
        return self.state in (ReturnState.ARRIVED, ReturnState.FAILED)

    @property
    def arrived(self) -> bool:
        return self.state is ReturnState.ARRIVED

    def start(self, heading: float, crate_on_deck: bool = True, locked: bool = True, belts_stopped: bool = True):
        """heading: 복귀 자리에 섰을 때의 차체 방향 [rad]. 나머지는 출발 전 확인 (LE20) 의 입력."""
        self.heading = wrap(float(heading))
        self.t, self.error_code, self.retries, self.retargets = 0.0, "", 0, 0
        self.slot = self.graph = self.transport = None
        problems = undock_problems(crate_on_deck, locked, belts_stopped)
        if problems:
            self._fail(UNDOCK_NOT_READY, " / ".join(problems))
            return
        d, s = self.base_graph.nodes[self.dock_node], self.base_graph.nodes[self.approach_node]
        self._motion = None
        self._reserved = False
        self._dock_xy, self._approach_xy = d.xy, s.xy
        self._go(ReturnState.UNDOCKING, f"{self.dock_node} → {self.approach_node} {float(np.linalg.norm(s.xy - d.xy)):.2f} m")

    # ----- 내부 -----
    def _go(self, state: ReturnState, note: str = ""):
        self.state = state
        self.log.append((round(self.t, 3), state.value, note))

    def _note(self, note: str):
        self.log.append((round(self.t, 3), self.state.value, note))

    def _fail(self, code: str, note: str = ""):
        self.error_code = code
        self._motion = None
        self._go(ReturnState.FAILED, f"{code} {note}".strip())

    def _blocked_behind(self, pose, others) -> bool:
        """도킹 해제로 나가는 쪽(접근점까지 + 여유)에 다른 로봇이 있는가."""
        m = self._motion
        rem = m.errors(pose)[0]
        here = np.asarray(pose[:2], float)
        for x, y, r in rp._others(others, self.plan_cfg):
            rel = np.array([x, y]) - here
            along = float(rel @ m.dir)
            lat = abs(float(m.dir[0] * rel[1] - m.dir[1] * rel[0]))
            # 접근점에서는 돌아야 하므로 회전 반경 기준으로 본다
            reach = rp._clear_dist(self.base_graph, r, self.plan_cfg, True)
            if lat < reach and 0.0 < along < rem + reach:
                return True
        return False

    def _step_undock(self, pose, speed, others, dt):
        if not self._reserved:
            grant = self.traffic.reserve(self.robot_id, [self.dock_node, self.dock_edge, self.approach_node], self.t, entered=False)
            if not grant.success:
                if self.t > self.cfg.undock_wait_s:
                    self._fail(TRAFFIC_CONFLICT, f"dock 구간을 {self.cfg.undock_wait_s:.0f} s 안에 예약하지 못했다 {grant.conflicts}")
                return 0.0, 0.0
            self.traffic.enter(self.robot_id, [self.dock_node, self.dock_edge, self.approach_node])
            self._reserved = True
            travel = math.atan2(*(self._approach_xy - self._dock_xy)[::-1])
            reverse = abs(wrap(float(pose[2]) - travel)) > math.pi / 2  # 차체가 교환대를 보고 있으면 뒤로 나온다
            v_max = self.base_graph.edges[self.dock_edge].v_max
            self._motion = DriveLeg(self._dock_xy, self._approach_xy, reverse, v_max, self.follow_cfg)
            self._deadline = self.t + 3.0 * self._motion.length / v_max + 10.0
            self._note(f"{'후진' if reverse else '전진'}으로 나온다 (제한 {v_max:.2f} m/s)")
        m = self._motion
        _, lat, _ = m.errors(pose)
        self.undock_max_lateral = max(self.undock_max_lateral, abs(lat))
        if abs(lat) > self.cfg.undock_max_lateral:
            self._fail(UNDOCK_FAILED, f"중심선에서 {1e3 * lat:+.0f} mm")
            return 0.0, 0.0
        if self.t > self._deadline:
            self._fail(UNDOCK_FAILED, "제한 시간을 넘겼다")
            return 0.0, 0.0
        if not m.stopping and self._blocked_behind(pose, others):
            self._deadline += dt
            return m.hold(speed)
        v, w = m.step(pose, speed, dt)
        if m.done:
            self._motion = None
            keep = {self.approach_node}  # 서 있는 접근점만 남기고 dock 구간·도킹 자리를 돌려준다
            self.traffic.release(self.robot_id, [s for s in self.traffic.held_by(self.robot_id) if s not in keep])
            self._go(ReturnState.RETURNING, f"{self.approach_node} 도착, dock 구간 반환")
            return 0.0, 0.0
        return v, w

    def _retarget(self, slot: Slot, why: str):
        """복귀 자리를 지도에 정지점으로 넣고 그곳으로 가는 주행을 새로 시작한다."""
        self.slot = slot
        self.graph = self.base_graph.with_stop(self.stop_node, slot.edge, slot.s, self.cfg.min_end)
        self.traffic.register(list(self.graph.nodes) + list(self.graph.edges))
        self.traffic.release(self.robot_id, list(self.traffic.held_by(self.robot_id)))  # 지금 자리는 새 주행이 다시 잡는다
        if self.transport is not None:
            self.max_lateral_seen = max(self.max_lateral_seen, self.transport.max_lateral_seen)
        self.transport = TransportController(self.robot_id, self.graph, self.traffic, self.plan_cfg, self.follow_cfg, self.transport_cfg)
        self.transport.start(self.stop_node, self.heading)
        self._n_tlog = 0
        self._note(f"{why}: 통로 {slot.edge} 의 ({slot.x:+.3f}, {slot.y:+.3f})")

    def _step_return(self, pose, speed, yaw_rate, others, slot, crate_ok, dt):
        if not crate_ok:
            self._fail(CRATE_LOST, "주행 중 상자 고정이 풀렸다")
            return 0.0, 0.0
        if slot is None:
            if self.slot is None:
                self._fail(NO_RETURN_SLOT, "복귀 자리를 정할 수 없다 (수확 로봇이 통로 위에 없거나 자리가 통로 밖이다)")
                return 0.0, 0.0
            slot = self.slot  # 좌표를 잠깐 못 받으면 마지막 자리를 그대로 쓴다
        if self.slot is None:
            self._retarget(slot, "복귀 자리")
        elif float(np.linalg.norm(slot.xy - self.slot.xy)) > self.cfg.slot_tol or slot.edge != self.slot.edge:
            if abs(speed) > self.follow_cfg.stop_speed:  # 달리던 중이면 먼저 세운 뒤에 목표를 바꾼다
                return 0.0, 0.0
            self.retargets += 1
            self._retarget(slot, f"복귀 자리가 바뀌었다 ({self.retargets}회째)")
        tc = self.transport
        v, w = tc.step(pose, speed, yaw_rate, others, dt)
        for _, state, note in tc.log[self._n_tlog:]:
            self._note(f"{state} {note}")
        self._n_tlog = len(tc.log)
        if tc.state.value == "FAILED":
            if self.retries >= self.cfg.max_retries:
                self._fail(RETURN_FAILED, f"{self.retries}회 다시 계획해도 실패 (마지막 오류 {tc.error_code})")
                return 0.0, 0.0
            if abs(speed) > self.follow_cfg.stop_speed:
                return 0.0, 0.0
            self.retries += 1
            self._retarget(self.slot, f"{tc.error_code} → 다시 계획 {self.retries}/{self.cfg.max_retries}")
            return 0.0, 0.0
        if tc.arrived:
            self.max_lateral_seen = max(self.max_lateral_seen, tc.max_lateral_seen)
            if float(np.linalg.norm(slot.xy - self.slot.xy)) > 0.5 * self.cfg.pos_tol:  # 오는 동안 자리가 조금 옮겨 갔다 → 마저 맞춘다
                self.retargets += 1
                self._retarget(slot, f"도착해 보니 자리가 옮겨 갔다 ({self.retargets}회째)")
                return 0.0, 0.0
            err = float(np.linalg.norm(np.asarray(pose[:2], float) - self.slot.xy))
            yerr = abs(wrap(float(pose[2]) - self.heading))
            if err > self.cfg.pos_tol or yerr > self.cfg.yaw_tol:  # LE24
                self._fail(RETURN_FAILED, f"자리 오차 {1e3 * err:.0f} mm, 방향 오차 {math.degrees(yerr):.2f}°")
            else:
                self._go(ReturnState.ARRIVED, f"복귀 자리 도착 (오차 {1e3 * err:.1f} mm, {math.degrees(yerr):.2f}°)")
            return 0.0, 0.0
        return v, w

    # ----- 한 주기 -----
    def step(self, pose, speed: float, yaw_rate: float, others, slot: Slot | None, dt: float, crate_ok: bool = True) -> tuple[float, float]:
        """pose (x, y, yaw), 실제 선속도·각속도, 다른 로봇 {id: (x, y[, 반지름])}, 지금의 복귀 자리 → (v, w)."""
        self.t += dt
        if self.state is ReturnState.UNDOCKING:
            return self._step_undock(pose, speed, others, dt)
        if self.state is ReturnState.RETURNING:
            return self._step_return(pose, speed, yaw_rate, others, slot, crate_ok, dt)
        return 0.0, 0.0
