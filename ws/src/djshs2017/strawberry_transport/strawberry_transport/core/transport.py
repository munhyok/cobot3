"""운반 주행 제어: 경로 계획 → 구간 예약 → 길 따라가기를 이어서 목표 교차점까지 간다
(flowchart LE4 ~ LE7, transport_controller.py + navigation_controller.py 자리).

한 주기(step)마다 로봇 자세·속도와 다른 로봇들의 좌표를 받고 (v, w) 를 돌려준다.
  PLANNING : 지금 좌표로 경로를 짠다. 남이 예약한 구간과 다른 로봇이 있는 구간은 피한다
  WAITING  : 길이 없거나, 멀리 도는 길뿐이거나, 다음 직선을 예약하지 못해 서 있다. 주기적으로 다시 계획한다 (기한을 넘기면 실패)
  TURNING  : 교차점에서 제자리 회전
  DRIVING  : 직선 주행. 앞에 다른 로봇이 들어오면 세우고, 오래 막히면 다시 계획한다
  ARRIVED  : 목표 교차점에 목표 방향으로 섰다 (교환대라면 여기서 도킹 제어기에 넘긴다)
직선 하나를 달리기 전에 그 직선의 구간·교차점을 전부 예약하고, 다 달리면 서 있는 교차점만 남기고 돌려준다.
"""

from __future__ import annotations

import enum
import math
from dataclasses import dataclass

import numpy as np

from . import route_planner as rp
from .path_follower import DriveLeg, FollowConfig, TurnInPlace
from .road_graph import RoadGraph, wrap
from .traffic import TrafficManager

PATH_BLOCKED = "PATH_BLOCKED"
TRAFFIC_CONFLICT = "TRAFFIC_CONFLICT"
PATH_DEVIATION = "PATH_DEVIATION"
OFF_ROAD = "OFF_ROAD"
NAV_TIMEOUT = "NAV_TIMEOUT"


class TransportState(str, enum.Enum):
    IDLE = "IDLE"
    PLANNING = "PLANNING"
    WAITING = "WAITING"
    TURNING = "TURNING"
    DRIVING = "DRIVING"
    ARRIVED = "ARRIVED"
    FAILED = "FAILED"


@dataclass(frozen=True)
class TransportConfig:
    replan_period_s: float = 1.0  # 서 있는 동안 다시 계획하는 간격
    wait_timeout_s: float = 60.0  # 길이 없거나 예약을 못 한 채 기다리는 기한 → PATH_BLOCKED / TRAFFIC_CONFLICT 로 실패
    hold_replan_s: float = 5.0  # 직선 중간에서 이만큼 막혀 있으면 그 자리에서 다시 계획한다
    detour_margin_s: float = 15.0  # 막힌 것이 없을 때보다 이만큼 넘게 오래 걸리는 길은 '멀리 도는 길' 로 본다
    detour_patience_s: float = 15.0  # 멀리 도는 길밖에 없으면 이만큼 기다려 본 뒤에 그 길로 간다
    max_lateral: float = 0.08  # 중심선에서 이만큼 벗어나면 세우고 실패 (통로 옆 여유 0.09 m 보다 작게) [m]
    leg_time_factor: float = 3.0  # 직선·회전 하나의 제한 시간 = 예상 시간 × 이 값 + leg_time_extra_s
    leg_time_extra_s: float = 10.0

    def __post_init__(self):
        if min(self.replan_period_s, self.wait_timeout_s, self.hold_replan_s, self.max_lateral) <= 0:
            raise ValueError("시간·거리 설정은 0 보다 커야 한다")


class TransportController:
    def __init__(self, robot_id: str, graph: RoadGraph, traffic: TrafficManager, plan_cfg: rp.PlanConfig | None = None,
                 follow_cfg: FollowConfig | None = None, cfg: TransportConfig | None = None):
        self.robot_id = robot_id
        self.graph = graph
        self.traffic = traffic
        self.plan_cfg = plan_cfg or rp.PlanConfig()
        self.follow_cfg = follow_cfg or FollowConfig()
        self.cfg = cfg or TransportConfig()
        self.state = TransportState.IDLE
        self.error_code = ""
        self.t = 0.0
        self.route: rp.Route | None = None
        self.legs: list = []
        self.leg_index = 0
        self.replans = 0
        self.max_lateral_seen = 0.0
        self.log: list = []  # (시각, 상태, 설명)
        self._motion = None
        self._wait_since = None
        self._hold_since = None
        self._next_plan_t = 0.0
        self._leg_deadline = math.inf
        self._wait_code = PATH_BLOCKED
        self._last_renew = 0.0

    # ----- 바깥에서 보는 것 -----
    @property
    def done(self) -> bool:
        return self.state in (TransportState.ARRIVED, TransportState.FAILED)

    @property
    def arrived(self) -> bool:
        return self.state is TransportState.ARRIVED

    @property
    def leg(self):
        return self.legs[self.leg_index] if self.leg_index < len(self.legs) else None

    def start(self, goal: str, goal_heading: float | None = None):
        if goal not in self.graph.nodes:
            raise KeyError(f"목표 교차점이 지도에 없다: {goal}")
        self.goal, self.goal_heading = goal, goal_heading
        self.error_code = ""
        self.t, self._wait_since, self._hold_since, self._next_plan_t = 0.0, None, None, 0.0
        self._go(TransportState.PLANNING, f"목표 {goal}")

    def cancel(self):
        """세우고 끝낸다. 지금 서 있는 곳의 예약은 남긴다 (다른 로봇이 들어오면 안 되므로)."""
        self._motion = None
        self._go(TransportState.IDLE, "취소")

    # ----- 내부 -----
    def _go(self, state: TransportState, note: str = ""):
        self.state = state
        self.log.append((round(self.t, 3), state.value, note))

    def _fail(self, code: str, note: str = ""):
        self.error_code = code
        self._motion = None
        self._go(TransportState.FAILED, f"{code} {note}".strip())

    def _occupy(self, pose) -> bool:
        """지금 서 있는 구간(또는 교차점)을 내 것으로 잡는다. 남의 것이면 False."""
        loc = rp.locate(self.graph, pose, self.plan_cfg)
        if loc is None:
            return False
        seg = [loc.node] if loc.node else [loc.edge]
        seg = [s for s in seg if s not in self.traffic.held_by(self.robot_id)]
        return not seg or self.traffic.reserve(self.robot_id, seg, self.t, entered=True).success

    def _leg_segments(self, leg) -> list:
        return list(leg.edges) + list(leg.nodes)

    def _plan(self, pose, others) -> bool:
        """경로를 새로 짜고 첫 직선까지 예약한다. 갈 수 있으면 True."""
        if rp.locate(self.graph, pose, self.plan_cfg) is None:
            self._fail(OFF_ROAD, f"도로에서 {self.plan_cfg.snap_dist:.2f} m 넘게 벗어나 있다")
            return False
        self._occupy(pose)
        taken = self.traffic.held_by_others(self.robot_id, self.t)
        edges_taken = [s for s in taken if s in self.graph.edges]
        nodes_taken = [s for s in taken if s in self.graph.nodes]
        route = rp.plan(self.graph, pose, self.goal, self.goal_heading, others, self.plan_cfg, edges_taken, nodes_taken)
        self.replans += 1
        if route is None:
            # 남의 예약만 빼고는 길이 있는가 → 있으면 '예약 충돌', 없으면 '길이 막힘'
            free = rp.plan(self.graph, pose, self.goal, self.goal_heading, others, self.plan_cfg)
            self._wait_code = TRAFFIC_CONFLICT if free is not None else PATH_BLOCKED
            return False
        # 멀리 돌아가는 길밖에 없으면 바로 가지 않고 잠깐 기다려 본다 (곧 풀릴 길을 두고 통로를 왕복하지 않게)
        ideal = rp.plan(self.graph, pose, self.goal, self.goal_heading, None, self.plan_cfg)
        waited = 0.0 if self._wait_since is None else self.t - self._wait_since
        if ideal is not None and route.cost > ideal.cost + self.cfg.detour_margin_s and waited < self.cfg.detour_patience_s:
            free = rp.plan(self.graph, pose, self.goal, self.goal_heading, others, self.plan_cfg)
            by_reservation = free is not None and free.cost <= ideal.cost + self.cfg.detour_margin_s
            self._wait_code = TRAFFIC_CONFLICT if by_reservation else PATH_BLOCKED
            return False
        self.route, self.legs, self.leg_index = route, rp.legs(route), 0
        return True

    def _begin_leg(self, pose, others) -> bool:
        """지금 leg 를 시작한다. 직선이면 먼저 예약한다. 예약하지 못하면 False (기다린다)."""
        leg = self.leg
        if leg is None:
            self._motion = None
            self._go(TransportState.ARRIVED, f"{self.goal} 도착")
            return True
        if leg.kind == "turn":
            self._motion = TurnInPlace(leg.heading, self.follow_cfg)
            est = self.plan_cfg.turn_time(abs(wrap(leg.heading - float(pose[2]))))
            self._leg_deadline = self.t + self.cfg.leg_time_factor * est + self.cfg.leg_time_extra_s
            self._go(TransportState.TURNING, f"{leg.node} 에서 {math.degrees(leg.heading):+.0f}°")
            return True
        grant = self.traffic.reserve(self.robot_id, self._leg_segments(leg), self.t)
        if not grant.success:
            self._wait_code = TRAFFIC_CONFLICT
            return False
        self.traffic.enter(self.robot_id, self._leg_segments(leg))
        end = self.graph.nodes[leg.node].xy
        if leg.frm is not None:
            p0 = self.graph.nodes[leg.frm].xy
        else:  # 구간 중간에서 출발: 지금 자리를 중심선에 내린 점에서 시작
            e = self.graph.edges[leg.edges[0]]
            a, b = self.graph.nodes[e.a].xy, self.graph.nodes[e.b].xy
            p0 = a + (b - a) * self.graph.project_on(pose[:2], e.id).s / self.graph.length(e.id)
        zones, dist, prev = [], 0.0, p0
        for eid, nid in zip(leg.edges, leg.nodes):
            dist += float(np.linalg.norm(self.graph.nodes[nid].xy - prev))
            prev = self.graph.nodes[nid].xy
            zones.append((dist, self.graph.edges[eid].v_max))
        self._motion = DriveLeg(p0, end, leg.reverse, cfg=self.follow_cfg, speed_zones=zones)
        est = dist / min(z[1] for z in zones)
        self._leg_deadline = self.t + self.cfg.leg_time_factor * est + self.cfg.leg_time_extra_s
        self._hold_since = None
        self._go(TransportState.DRIVING, f"{'후진' if leg.reverse else '전진'} {' → '.join(leg.edges)} → {leg.node}")
        return True

    def _finish_leg(self):
        leg = self.leg
        if leg.kind == "drive":  # 지나온 구간을 돌려주고, 서 있는 교차점만 남긴다
            keep = {leg.node}
            self.traffic.release(self.robot_id, [s for s in self.traffic.held_by(self.robot_id) if s not in keep])
        self.leg_index += 1
        self._motion = None

    def _ahead_blocked(self, pose, others) -> bool:
        """지금 달리는 직선의 앞쪽에 다른 로봇이 있는가."""
        m = self._motion
        rem = m.errors(pose)[0]
        here = np.asarray(pose[:2], float)
        for x, y, r in rp._others(others, self.plan_cfg):
            rel = np.array([x, y]) - here
            along = float(rel @ m.dir)
            lat = abs(float(m.dir[0] * rel[1] - m.dir[1] * rel[0]))
            reach = rp._clear_dist(self.graph, r, self.plan_cfg, False)
            if lat < reach and 0.0 < along < rem + reach:
                return True
        return False

    def _wait(self, note: str):
        if self.state is not TransportState.WAITING:
            self._wait_since = self.t if self._wait_since is None else self._wait_since
            self._go(TransportState.WAITING, f"{self._wait_code} {note}".strip())
        self._next_plan_t = self.t + self.cfg.replan_period_s

    # ----- 한 주기 -----
    def step(self, pose, speed: float, yaw_rate: float, others, dt: float) -> tuple[float, float]:
        """pose (x, y, yaw), 실제 선속도·각속도, 다른 로봇 {id: (x, y[, 반지름])} → (v, w)."""
        self.t += dt
        if self.state in (TransportState.IDLE, TransportState.ARRIVED, TransportState.FAILED):
            return 0.0, 0.0
        if self.t - self._last_renew > self.traffic.lease_s / 3.0:
            self.traffic.renew(self.robot_id, self.t)
            self._last_renew = self.t

        if self.state in (TransportState.PLANNING, TransportState.WAITING):
            if self.state is TransportState.WAITING:
                if self.t - self._wait_since > self.cfg.wait_timeout_s:
                    self._fail(self._wait_code, f"{self.cfg.wait_timeout_s:.0f} s 를 기다려도 풀리지 않았다")
                    return 0.0, 0.0
                if self.t < self._next_plan_t:
                    return 0.0, 0.0
            if not self._plan(pose, others):
                if self.state is not TransportState.FAILED:
                    self._wait("길 없음 또는 멀리 도는 길뿐")
                return 0.0, 0.0
            if not self._begin_leg(pose, others):
                self._wait("예약 실패")
                return 0.0, 0.0
            self._wait_since = None
            return 0.0, 0.0

        if self.t > self._leg_deadline:
            self._fail(NAV_TIMEOUT, f"{self.state.value} 가 제한 시간을 넘겼다")
            return 0.0, 0.0

        if self.state is TransportState.TURNING:
            v, w = self._motion.step(pose, yaw_rate, dt)
        else:  # DRIVING
            _, lat, _ = self._motion.errors(pose)
            self.max_lateral_seen = max(self.max_lateral_seen, abs(lat))
            if abs(lat) > self.cfg.max_lateral:
                self._fail(PATH_DEVIATION, f"중심선에서 {1e3 * lat:+.0f} mm")
                return 0.0, 0.0
            if not self._motion.stopping and self._ahead_blocked(pose, others):
                self._hold_since = self.t if self._hold_since is None else self._hold_since
                self._leg_deadline += dt
                if self.t - self._hold_since > self.cfg.hold_replan_s and abs(speed) < self.follow_cfg.stop_speed:
                    self._wait_code = PATH_BLOCKED
                    self._motion = None
                    self._wait_since = self._hold_since
                    self._go(TransportState.WAITING, "PATH_BLOCKED 직선 중간에서 다시 계획")
                    self._next_plan_t = self.t
                    return 0.0, 0.0
                return self._motion.hold(speed)
            self._hold_since = None
            v, w = self._motion.step(pose, speed, dt)

        if self._motion.done:
            self._finish_leg()
            if not self._begin_leg(pose, others):  # 다음 직선을 예약하지 못했다 → 이 교차점에서 기다리며 다시 계획
                self._wait("예약 실패")
            return 0.0, 0.0
        return v, w
