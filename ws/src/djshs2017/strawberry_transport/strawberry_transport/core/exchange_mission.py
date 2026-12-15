"""상자 교환 임무 한 번: 통로 → 접근점 → 도킹 → 상자 교환 → 도킹 해제 → 통로 복귀 (flowchart LE4 ~ LE25).

이미 있는 판단 코드 세 개를 차례로 돌린다. ROS·Isaac 없이 돈다 (nodes/transport_controller.py 가 이 클래스에 odom·cmd_vel 을 잇는다).

    TRANSPORT  TransportController   접근점에 목표 방향으로 서면 → DOCKING
    DOCKING    DockingController     dock 구간을 예약하고 접근. 오차 ±3 mm · ±0.5° 안에서 멈추면 → EXCHANGE
    EXCHANGE   exchange (꽂아 쓴다)  상자 인계가 끝나면 → RETURN. 지금은 FakeExchange 뿐 (컨베이어 노드가 생기면 바꾼다)
    RETURN     ReturnController      출발 전 확인 → 후진으로 도킹 해제 → 복귀 자리 도착 → DONE

한 주기(step)마다 자세·속도·다른 로봇 좌표·수확 로봇 좌표를 받고 (v, w) 를 돌려준다.
    자세가 pose_timeout_s 넘게 안 들어오면 (pose = None) 세우고 TF_INVALID 로 끝낸다.
    cancel(): 세우고 CANCELED 로 끝낸다. 상자 교환 중에는 교환이 끝난 뒤에 끝낸다 (상자가 반쯤 넘어간 채로 멈추지 않게).
복귀 자리: 출발할 때 섰던 통로 자리. 수확 로봇 좌표가 있으면 그 옆 자리 (출발할 때와 같은 쪽 · 같은 간격) 를 매 주기 다시 구한다.

ClockedTraffic: 제어기들은 예약 시각으로 저마다의 경과 시간(self.t)을 쓴다. 로봇 여러 대가 장부 하나를 같이 쓰려면
시각이 같은 시계여야 하므로, 장부에 넘어가는 시각을 임무의 공통 시계 값으로 바꿔 넣는다.
"""

from __future__ import annotations

import dataclasses
import enum
import math
from dataclasses import dataclass
from typing import Callable, Protocol

import numpy as np

from . import return_trip as rt
from . import route_planner as rp
from .docking import DECK_OFFSET, DockConfig, DockingController, DockState, dock_error, dock_frame
from .path_follower import FollowConfig
from .road_graph import RoadGraph
from .traffic import TRAFFIC_CONFLICT, TrafficManager
from .transport import TransportConfig, TransportController

TF_INVALID = "TF_INVALID"  # 자세가 끊겼다
EXCHANGE_FAILED = "EXCHANGE_FAILED"  # 교환 쪽이 오류 코드 없이 실패를 알렸다
CANCELED = "CANCELED"


class Phase(str, enum.Enum):
    IDLE = "IDLE"
    TRANSPORT = "TRANSPORT"
    DOCKING = "DOCKING"
    EXCHANGE = "EXCHANGE"
    RETURN = "RETURN"
    DONE = "DONE"
    FAILED = "FAILED"
    CANCELED = "CANCELED"


_PROGRESS = {Phase.IDLE: 0.0, Phase.TRANSPORT: 0.05, Phase.DOCKING: 0.45, Phase.EXCHANGE: 0.55, Phase.RETURN: 0.65,
             Phase.DONE: 1.0}


class ClockedTraffic:
    """TrafficManager 와 같은 이름의 함수들. 호출한 쪽이 준 시각 대신 clock() 을 쓴다."""

    def __init__(self, traffic: TrafficManager, clock: Callable[[], float]):
        self._t, self._clock = traffic, clock

    @property
    def lease_s(self) -> float:
        return self._t.lease_s

    def register(self, segment_ids):
        return self._t.register(segment_ids)

    def owner(self, segment_id, now=None):
        return self._t.owner(segment_id, None if now is None else self._clock())

    def held_by(self, robot_id):
        return self._t.held_by(robot_id)

    def held_by_others(self, robot_id, now=None):
        return self._t.held_by_others(robot_id, None if now is None else self._clock())

    def stale(self, now=None):
        return self._t.stale(self._clock())

    def reserve(self, robot_id, segment_ids, now=None, lease_s=None, entered=False):
        return self._t.reserve(robot_id, segment_ids, self._clock(), lease_s, entered)

    def enter(self, robot_id, segment_ids):
        return self._t.enter(robot_id, segment_ids)

    def renew(self, robot_id, now=None, lease_s=None):
        return self._t.renew(robot_id, self._clock(), lease_s)

    def release(self, robot_id, segment_ids=None):
        return self._t.release(robot_id, segment_ids)


class Exchange(Protocol):
    """상자 인계 (찬 상자를 내리고 빈 상자를 받는다). 임무가 도킹을 끝낸 뒤 start → 매 주기 step."""

    done: bool
    success: bool
    error_code: str
    new_crate_id: str
    crate_on_deck: bool  # 아래 셋은 도킹 해제 전 확인 (LE20) 에 쓴다
    locked: bool
    belts_stopped: bool

    def start(self, robot_id: str, crate_id: str) -> None: ...

    def step(self, dt: float) -> None: ...


class FakeExchange:
    """정해진 시간만 보내고 새 상자를 받은 것으로 한다. fail_code 를 주면 그 코드로 실패한다 (시험용)."""

    def __init__(self, duration_s: float = 3.0, fail_code: str = "", new_id: Callable[[str], str] | None = None):
        self.duration_s, self.fail_code = float(duration_s), fail_code
        self._new_id = new_id or (lambda old: f"{old}-next" if old else "crate-next")
        self.done = self.success = False
        self.error_code = self.new_crate_id = ""
        self.crate_on_deck = self.locked = self.belts_stopped = False
        self._t = 0.0
        self.count = 0  # 끝낸 교환 횟수 (새 상자 id 를 겹치지 않게)

    def start(self, robot_id: str, crate_id: str) -> None:
        self.done = self.success = False
        self.error_code = self.new_crate_id = ""
        self.crate_on_deck = self.locked = self.belts_stopped = False
        self._t, self._old = 0.0, crate_id

    def step(self, dt: float) -> None:
        if self.done:
            return
        self._t += dt
        if self._t < self.duration_s:
            return
        self.done, self.belts_stopped = True, True
        if self.fail_code:
            self.error_code = self.fail_code
            return
        self.count += 1
        self.success = self.crate_on_deck = self.locked = True
        self.new_crate_id = self._new_id(self._old)


@dataclass(frozen=True)
class MissionConfig:
    approach_node: str = "S"  # 도킹 접근점 (여기서 도킹 자리를 보고 선다)
    dock_node: str = "D"  # 도킹했을 때 base_link 가 서는 자리
    deck_offset: tuple = DECK_OFFSET  # base_link → 로봇의 도킹 지점
    pose_timeout_s: float = 0.5  # 자세가 이만큼 끊기면 실패
    dock_wait_s: float = 30.0  # dock 구간 예약을 기다리는 기한
    return_gap_min: float = 0.3  # 수확 로봇과 이보다 가까이서 출발했으면 간격을 믿지 않고 출발 자리로 돌아간다 [m]

    def __post_init__(self):
        if min(self.pose_timeout_s, self.dock_wait_s) <= 0:
            raise ValueError("MissionConfig 값이 잘못됐다")


class ExchangeMission:
    def __init__(self, robot_id: str, graph: RoadGraph, traffic: TrafficManager, exchange: Exchange,
                 clock: Callable[[], float] | None = None, cfg: MissionConfig | None = None,
                 dock_cfg: DockConfig | None = None, plan_cfg: rp.PlanConfig | None = None,
                 follow_cfg: FollowConfig | None = None, transport_cfg: TransportConfig | None = None,
                 return_cfg: rt.ReturnConfig | None = None):
        """clock: 장부에 쓰는 공통 시계 [s] (로봇 여러 대가 장부 하나를 쓸 때 같은 것을 준다). None 이면 임무 경과 시간."""
        self.robot_id, self.graph, self.exchange = robot_id, graph, exchange
        self.cfg = cfg or MissionConfig()
        self.dock_cfg, self.plan_cfg, self.follow_cfg = dock_cfg, plan_cfg, follow_cfg
        self.transport_cfg, self.return_cfg = transport_cfg, return_cfg or rt.ReturnConfig()
        self.traffic = ClockedTraffic(traffic, clock or (lambda: self.t))
        c = self.cfg
        for n in (c.approach_node, c.dock_node):
            if n not in graph.nodes:
                raise KeyError(f"교차점이 지도에 없다: {n}")
        docks = [e for e in graph.incident(c.dock_node) if c.approach_node in (graph.edges[e].a, graph.edges[e].b)]
        if len(docks) != 1:
            raise ValueError(f"{c.dock_node} ↔ {c.approach_node} 를 잇는 구간이 하나가 아니다")
        self.dock_edge = docks[0]
        self.stop_node = f"{rt.STOP_NODE}.{robot_id}"  # 복귀 자리 정지점. 로봇마다 달라야 장부에서 서로 막지 않는다
        d, s = graph.nodes[c.dock_node], graph.nodes[c.approach_node]
        self.dock_pos, self.dock_yaw_deg = dock_frame(d.xy, s.xy, c.deck_offset)
        self.dock_heading = math.radians(self.dock_yaw_deg)
        self.phase = Phase.IDLE
        self.error_code = ""
        self.t = 0.0
        self.log: list = []  # (시각, 단계, 상태, 설명)
        self.transport: TransportController | None = None
        self.docking: DockingController | None = None
        self.returning: rt.ReturnController | None = None
        self.dock_err: np.ndarray | None = None  # 가장 최근 도킹 오차 (ex, ey, eyaw). 접근점에 선 뒤부터
        self.docked = False
        self.crate_id = self.new_crate_id = ""
        self.distance = 0.0  # 달린 거리 [m]
        self.start_pose: np.ndarray | None = None
        self.start_slot: rt.Slot | None = None
        self._side = 0  # 수확 로봇 옆 자리의 방향 (0 = 수확 로봇 없이 출발 → 출발 자리로 돌아간다)
        self._pose_lost = 0.0
        self._cancel = False
        self._dock_wait = 0.0
        self._n_sub = 0

    # ----- 바깥에서 보는 것 -----
    @property
    def done(self) -> bool:
        return self.phase in (Phase.DONE, Phase.FAILED, Phase.CANCELED)

    @property
    def success(self) -> bool:
        return self.phase is Phase.DONE

    @property
    def state(self) -> str:
        """지금 단계 안의 상태 (피드백의 current_state)."""
        sub = {Phase.TRANSPORT: self.transport, Phase.DOCKING: self.docking, Phase.RETURN: self.returning}.get(self.phase)
        if self.phase is Phase.DOCKING and self.docking is not None and self.docking.state is DockState.IDLE:
            return "WAIT_DOCK_LANE"
        if sub is not None:
            return sub.state.value
        return "EXCHANGING" if self.phase is Phase.EXCHANGE else self.phase.value

    @property
    def retry_count(self) -> int:
        return (self.docking.retry_count if self.docking else 0) + (self.returning.retries if self.returning else 0)

    @property
    def progress(self) -> float:
        if self.phase in (Phase.FAILED, Phase.CANCELED):
            return self._last_progress
        p = _PROGRESS[self.phase]
        if self.phase is Phase.TRANSPORT and self.transport is not None and self.transport.legs:
            p += 0.40 * min(self.transport.leg_index / len(self.transport.legs), 1.0)
        if self.phase is Phase.RETURN and self.returning is not None:
            tc = self.returning.transport
            if tc is not None:
                p += 0.05 + (0.30 * min(tc.leg_index / len(tc.legs), 1.0) if tc.legs else 0.0)
        return float(p)

    _last_progress = 0.0

    # ----- 시작 · 취소 -----
    def start(self, pose, crate_id: str = "", harvester_xy=None) -> bool:
        """pose: 지금 자세 (x, y, yaw). 통로 위에 서 있어야 한다 (돌아올 자리가 그곳이다). 못 시작하면 False (error_code)."""
        self.t, self.error_code, self.log = 0.0, "", []
        self.dock_err, self.docked, self.distance = None, False, 0.0
        self.crate_id, self.new_crate_id = crate_id, ""
        self._pose_lost, self._cancel, self._dock_wait, self._n_sub = 0.0, False, 0.0, 0
        self.docking = self.returning = None
        self.start_pose = np.array(pose, float)
        self.start_slot = rt.slot_at(self.graph, self.start_pose[:2], self.return_cfg)
        if self.start_slot is None:
            self._fail(rt.NO_RETURN_SLOT, "출발 자리가 통로 위가 아니라서 돌아올 자리를 정할 수 없다")
            return False
        self._side, self._rcfg = 0, self.return_cfg
        if harvester_xy is not None:  # 수확 로봇 옆 자리: 출발할 때와 같은 쪽 · 같은 간격
            hp = self.graph.project_on(harvester_xy, self.start_slot.edge)
            gap = abs(self.start_slot.s - hp.s)
            if hp.dist <= self.return_cfg.snap_dist and gap >= self.cfg.return_gap_min:
                self._side = 1 if self.start_slot.s > hp.s else -1
                self._rcfg = dataclasses.replace(self.return_cfg, gap=gap)
        self.traffic.release(self.robot_id)  # 지난 임무가 남긴 자리 예약. 지금 선 자리는 새 주행이 다시 잡는다
        self.transport = TransportController(self.robot_id, self.graph, self.traffic, self.plan_cfg, self.follow_cfg,
                                             self.transport_cfg)
        self.transport.start(self.cfg.approach_node, self.dock_heading)
        self._go(Phase.TRANSPORT, f"목표 {self.cfg.approach_node}")
        return True

    def cancel(self):
        self._cancel = True

    # ----- 내부 -----
    def _go(self, phase: Phase, note: str = ""):
        if phase in (Phase.FAILED, Phase.CANCELED):
            self._last_progress = self.progress
        self.phase = phase
        self._n_sub = 0
        self.log.append((round(self.t, 3), phase.value, self.state, note))

    def _fail(self, code: str, note: str = ""):
        self.error_code = code
        self._go(Phase.FAILED, f"{code} {note}".strip())

    def _pull_log(self, sub):
        """아래 제어기의 기록을 임무 기록으로 옮긴다."""
        for t, state, note in sub.log[self._n_sub:]:
            self.log.append((round(self.t, 3), self.phase.value, state, note))
        self._n_sub = len(sub.log)

    def _slot(self, harvester_xy) -> rt.Slot | None:
        if self._side and harvester_xy is not None:
            return rt.formation_slot(self.graph, harvester_xy, self._side, self._rcfg)
        return self.start_slot

    def _stop_here(self):
        for sub in (self.transport, self.returning.transport if self.returning else None):
            if sub is not None and not sub.done:
                sub.cancel()

    # ----- 한 주기 -----
    def step(self, pose, speed: float, yaw_rate: float, others, harvester_xy, dt: float) -> tuple[float, float]:
        """pose (x, y, yaw) 또는 None(끊김), 실제 선속도·각속도, 다른 로봇 {id: (x, y[, 반지름])}, 수확 로봇 (x, y) 또는 None."""
        if self.done or self.phase is Phase.IDLE:
            return 0.0, 0.0
        self.t += dt
        if pose is None:
            self._pose_lost += dt
            if self._pose_lost > self.cfg.pose_timeout_s:
                self._stop_here()
                self._fail(TF_INVALID, f"자세가 {self._pose_lost:.1f} s 동안 들어오지 않음")
            return 0.0, 0.0
        self._pose_lost = 0.0
        self.distance += abs(speed) * dt
        if self._cancel and self.phase is not Phase.EXCHANGE:
            self._stop_here()
            self.error_code = CANCELED
            self._go(Phase.CANCELED, "취소")
            return 0.0, 0.0
        if self.phase is Phase.TRANSPORT:
            return self._step_transport(pose, speed, yaw_rate, others, dt)
        if self.phase is Phase.DOCKING:
            return self._step_docking(pose, speed, dt)
        if self.phase is Phase.EXCHANGE:
            return self._step_exchange(pose, dt)
        return self._step_return(pose, speed, yaw_rate, others, harvester_xy, dt)

    def _step_transport(self, pose, speed, yaw_rate, others, dt):
        tc = self.transport
        v, w = tc.step(pose, speed, yaw_rate, others, dt)
        self._pull_log(tc)
        if tc.state.value == "FAILED":
            self._fail(tc.error_code)
            return 0.0, 0.0
        if tc.arrived:
            self.docking = DockingController(self.dock_cfg)
            self._dock_wait = 0.0
            self._go(Phase.DOCKING, f"{self.cfg.approach_node} → {self.cfg.dock_node}")
            return 0.0, 0.0
        return v, w

    def _step_docking(self, pose, speed, dt):
        c, dc = self.cfg, self.docking
        self.dock_err = dock_error(pose, self.dock_pos, self.dock_yaw_deg, c.deck_offset)
        if dc.state is DockState.IDLE:  # dock 구간을 얻어야 들어간다
            segs = [c.approach_node, self.dock_edge, c.dock_node]
            if not self.traffic.reserve(self.robot_id, segs, entered=True).success:
                self._dock_wait += dt
                if self._dock_wait > c.dock_wait_s:
                    self._fail(TRAFFIC_CONFLICT, f"dock 구간을 {c.dock_wait_s:.0f} s 동안 얻지 못함")
                return 0.0, 0.0
            dc.start()
            self.log.append((round(self.t, 3), self.phase.value, dc.state.value, f"오차 x {1e3 * self.dock_err[0]:+.0f} mm"))
        self.traffic.renew(self.robot_id)
        last = dc.state
        v, w = dc.step(self.dock_err, abs(speed), dt)
        if dc.state is not last:
            e = self.dock_err
            self.log.append((round(self.t, 3), self.phase.value, dc.state.value,
                             f"재시도 {dc.retry_count}, 오차 x {1e3 * e[0]:+.1f} mm y {1e3 * e[1]:+.1f} mm yaw {math.degrees(e[2]):+.2f}°"))
        if dc.state is DockState.FAILED:
            self._fail(dc.error_code)
            return 0.0, 0.0
        if dc.docked:
            self.docked = True
            self.exchange.start(self.robot_id, self.crate_id)
            self._go(Phase.EXCHANGE, f"상자 {self.crate_id or '?'} 인계")
            return 0.0, 0.0
        return v, w

    def _step_exchange(self, pose, dt):
        ex = self.exchange
        self.dock_err = dock_error(pose, self.dock_pos, self.dock_yaw_deg, self.cfg.deck_offset)
        self.traffic.renew(self.robot_id)
        ex.step(dt)
        if not ex.done:
            return 0.0, 0.0
        if not ex.success:
            self._fail(ex.error_code or EXCHANGE_FAILED)
            return 0.0, 0.0
        self.new_crate_id = ex.new_crate_id
        if self._cancel:  # 교환은 끝냈다. 도킹한 채로 멈춘다
            self.error_code = CANCELED
            self._go(Phase.CANCELED, f"취소 (새 상자 {self.new_crate_id} 를 받고 도킹한 채)")
            return 0.0, 0.0
        self.returning = rt.ReturnController(self.robot_id, self.graph, self.traffic, self.cfg.dock_node,
                                             self.cfg.approach_node, self.plan_cfg, self.follow_cfg, self.transport_cfg,
                                             self._rcfg, stop_node=self.stop_node)
        self._go(Phase.RETURN, f"새 상자 {self.new_crate_id}")
        self.returning.start(float(self.start_pose[2]), ex.crate_on_deck, ex.locked, ex.belts_stopped)
        self._pull_log(self.returning)
        if self.returning.state is rt.ReturnState.FAILED:
            self._fail(self.returning.error_code)
        return 0.0, 0.0

    def _step_return(self, pose, speed, yaw_rate, others, harvester_xy, dt):
        rc = self.returning
        v, w = rc.step(pose, speed, yaw_rate, others, self._slot(harvester_xy), dt, crate_ok=True)
        self._pull_log(rc)
        if rc.state is rt.ReturnState.UNDOCKING:
            self.dock_err = dock_error(pose, self.dock_pos, self.dock_yaw_deg, self.cfg.deck_offset)
        else:
            self.docked = False
        if rc.state is rt.ReturnState.FAILED:
            self._fail(rc.error_code)
            return 0.0, 0.0
        if rc.arrived:
            self._go(Phase.DONE, "복귀 자리 도착")
            return 0.0, 0.0
        return v, w
