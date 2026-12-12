"""Y자 교환대의 교환 순서(상태머신)와, Isaac 없이 그 순서를 돌려 보는 벨트 속도장 시뮬레이터.

    ExchangeController : 상자 위치(센서 값)를 보고 벨트 속도·잠금을 정한다. Isaac/ROS 와 무관한 순수 로직.
                         Isaac 에서는 물리에서 읽은 상자 자세를 그대로 넣으면 된다.
    BeltFieldSim       : 상자 발자국 아래 벨트 속도의 평균으로 상자를 움직이는 단순 운동학 모델.
                         (마찰·충돌은 없다. 형상과 순서가 맞는지 확인하는 용도)

교환 순서
    OUT_STEM   덱·줄기·패드 +X          찬 상자를 분기점 J 까지
    OUT_BRANCH 패드·가지 A = A 방향      가지 A 의 빈자리까지 → 거기 세움
    IN_BRANCH  B 공급·패드 = B 에서 J 로  빈 상자 1개를 J 까지
    IN_STEM    패드·줄기·덱 -X           로봇 덱의 스토퍼까지
    SEATING    덱 -X 로 잠깐 더 밀기      스토퍼에 붙인 뒤 위치·yaw 오차 확인
    RESEAT     (오차 초과) 10 cm 뺐다가 다시 넣기, seat_retries 회까지
    LOCKED     잠금 → 로봇 출발 가능
    REFILL     B 저장·공급 벨트로 다음 빈 상자를 공급 대기 위치까지
    DONE / ERROR(A_FULL, B_EMPTY, SEAT, TIMEOUT)
"""

from __future__ import annotations

import enum
from dataclasses import dataclass, field

import numpy as np

from y_station_layout import YStationLayout


class State(str, enum.Enum):
    IDLE = "IDLE"
    OUT_STEM = "OUT_STEM"
    OUT_BRANCH = "OUT_BRANCH"
    IN_BRANCH = "IN_BRANCH"
    IN_STEM = "IN_STEM"
    SEATING = "SEATING"
    RESEAT = "RESEAT"
    LOCKED = "LOCKED"
    REFILL = "REFILL"
    DONE = "DONE"
    ERROR = "ERROR"


@dataclass
class Command:
    belts: dict  # 벨트 이름 → 표면 속도 (vx, vy) [m/s], 교환대 좌표계. 없는 벨트는 정지
    lock: bool  # 로봇 위 상자 잠금 (True = 잠금)
    state: State
    robot_may_leave: bool = False
    error: str | None = None


@dataclass
class ExchangeController:
    layout: YStationLayout
    a_stored: list = field(default_factory=list)  # 가지 A 에 쌓인 찬 상자 id (0 = 맨 끝)
    b_queue: list = field(default_factory=list)  # 가지 B 의 빈 상자 id (0 = 공급 대기)
    state: State = State.IDLE
    timeout_s: float = 40.0

    def __post_init__(self):
        self.full_id = None  # 지금 내보내는 찬 상자
        self.empty_id = None  # 지금 들여오는 빈 상자
        self.on_robot = None  # 로봇 위에 잠긴 상자
        self.error = None
        self._t = 0.0  # 현재 상태에서 지난 시간
        self._tries = 0

    # ----- 외부에서 부르는 것 -----
    def start(self, full_id) -> bool:
        """로봇이 찬 상자(full_id)를 싣고 도킹을 마쳤을 때 부른다."""
        L = self.layout
        if len(self.a_stored) >= L.a_capacity:
            return self._fail("A_FULL")  # 찬 상자 놓을 자리 없음 → 작업자가 비워야 함
        if not self.b_queue:
            return self._fail("B_EMPTY")  # 줄 빈 상자 없음
        self.full_id, self.empty_id, self.on_robot = full_id, None, None
        self._tries = 0
        self._go(State.OUT_STEM)
        return True

    def step(self, poses: dict, dt: float) -> Command:
        """poses: 상자 id → (x, y, yaw_deg), 교환대 좌표계. 반환: 이번 스텝의 벨트 명령."""
        L, c = self.layout, self.layout.cfg
        v = c.belt_speed
        px, nx = (v, 0.0), (-v, 0.0)
        to_a = tuple(v * L.u_a)
        from_b = tuple(-v * L.u_b)
        self._t += dt
        belts: dict = {}
        s = self.state

        if s in (State.OUT_STEM, State.OUT_BRANCH, State.IN_BRANCH, State.IN_STEM, State.RESEAT, State.REFILL) and self._t > self.timeout_s:
            self._fail("TIMEOUT")
            s = self.state

        if s is State.OUT_STEM:
            belts = {"deck": px, "stem": px, "pad": px}
            if poses[self.full_id][0] >= L.J[0]:
                self._go(State.OUT_BRANCH)
        elif s is State.OUT_BRANCH:
            belts = {"pad": to_a, "a_out": to_a}
            target = L.a_park_s(len(self.a_stored))
            if L.branch_s("A", poses[self.full_id]) >= target - 0.003:
                self.a_stored.append(self.full_id)
                self.empty_id = self.b_queue.pop(0)
                self._go(State.IN_BRANCH)
        elif s is State.IN_BRANCH:
            belts = {"b_feed": from_b, "pad": from_b}
            if L.branch_s("B", poses[self.empty_id]) <= 0.0:
                self._go(State.IN_STEM)
        elif s is State.IN_STEM:
            belts = {"pad": nx, "stem": nx, "deck": nx}
            if poses[self.empty_id][0] <= L.rest_x + c.seat_tol_xy:
                self._go(State.SEATING)
        elif s is State.SEATING:
            belts = {"deck": nx}  # 스토퍼에 밀어붙임
            if self._t >= c.seat_dwell_s:
                x, y, yaw = poses[self.empty_id]
                ok = abs(x - L.rest_x) <= c.seat_tol_xy and abs(y) <= c.seat_tol_xy and abs(yaw) <= c.seat_tol_yaw_deg
                if ok:
                    self.on_robot = self.empty_id
                    self._go(State.LOCKED)
                elif self._tries >= c.seat_retries:
                    self._fail("SEAT")
                else:
                    self._tries += 1
                    self._go(State.RESEAT)
        elif s is State.RESEAT:
            belts = {"deck": px, "stem": px}  # 깔때기 밖으로 10 cm 뺐다가 다시 넣는다
            if poses[self.empty_id][0] >= L.rest_x + 0.10:
                self._go(State.IN_STEM)
        elif s is State.LOCKED:
            self._go(State.REFILL if self.b_queue else State.DONE)
        elif s is State.REFILL:
            belts = {"b_store": from_b, "b_feed": from_b}
            if L.branch_s("B", poses[self.b_queue[0]]) <= L.s_feed + 0.003:
                self._go(State.DONE)

        locked = self.state in (State.LOCKED, State.REFILL, State.DONE) or self.state is State.IDLE
        return Command(belts, locked, self.state, robot_may_leave=self.on_robot is not None and locked, error=self.error)

    # ----- 내부 -----
    def _go(self, s: State):
        self.state, self._t = s, 0.0

    def _fail(self, reason: str) -> bool:
        self.error = reason
        self._go(State.ERROR)
        return False


# ===========================================================================
# 벨트 속도장 시뮬레이터 (형상·순서 검증용)
# ===========================================================================
@dataclass
class BeltFieldSim:
    layout: YStationLayout
    crates: dict = field(default_factory=dict)  # id → np.array([x, y])  (yaw 는 항상 0)
    n_sample: int = 5

    def __post_init__(self):
        cx, cy, _ = self.layout.cfg.crate
        g = np.linspace(-0.5, 0.5, self.n_sample) * 0.98
        self._offsets = np.array([[a * cx, b * cy] for a in g for b in g])
        self._order = ["pad", "deck", "stem", "a_out", "b_feed", "b_store"]  # 겹치면 앞쪽 벨트가 우선

    def poses(self) -> dict:
        return {k: (float(p[0]), float(p[1]), 0.0) for k, p in self.crates.items()}

    def crate_velocity(self, pos, belt_vel: dict) -> np.ndarray:
        """발자국 표본점마다 그 아래 벨트 속도를 구해 평균 (벨트가 없거나 멈춘 곳은 0)."""
        pts = np.asarray(pos, float) + self._offsets
        vel = np.zeros_like(pts)
        taken = np.zeros(len(pts), bool)
        for name in self._order:
            m = self.layout.belts[name].contains(pts) & ~taken
            vel[m] = belt_vel.get(name, (0.0, 0.0))
            taken |= m
        return vel.mean(axis=0)

    def step(self, belt_vel: dict, dt: float, locked_id=None):
        L = self.layout
        for cid, p in self.crates.items():
            if cid == locked_id:
                continue
            p += self.crate_velocity(p, belt_vel) * dt
            if p[0] < 0 and abs(p[1]) < L.cfg.lane_width:  # 로봇 덱: 스토퍼
                p[0] = max(p[0], L.rest_x)
        # 가지 A: 끝 막이와 먼저 온 상자에 막힘 (끝에서부터 차례로)
        in_a = sorted((cid for cid, p in self.crates.items() if L.branch_s("A", p) > L.s_b0 and abs(L.branch_lateral("A", p)) < L.branch_width / 2),
                      key=lambda cid: -L.branch_s("A", self.crates[cid]))
        for k, cid in enumerate(in_a):
            s = L.branch_s("A", self.crates[cid])
            cap = L.a_park_s(k)
            if s > cap:
                self.crates[cid] = L.branch_point("A", cap, L.branch_lateral("A", self.crates[cid]))


def run_exchange(layout: YStationLayout, ctrl: ExchangeController, sim: BeltFieldSim, full_id, dt: float = 0.01,
                 max_s: float = 120.0, on_step=None) -> dict:
    """교환 1회를 끝까지 돌린다. 반환: 걸린 시간, 상태 이력, 통로 이탈 여부."""
    if not ctrl.start(full_id):
        return {"ok": False, "error": ctrl.error, "time_s": 0.0, "states": [ctrl.state.value], "max_outside": 0}
    t, states, outside = 0.0, [ctrl.state.value], 0
    while t < max_s:
        cmd = ctrl.step(sim.poses(), dt)
        if cmd.state.value != states[-1]:
            states.append(cmd.state.value)
        if cmd.state in (State.DONE, State.ERROR):
            break
        sim.step(cmd.belts, dt, locked_id=ctrl.on_robot if cmd.lock else None)
        for p in sim.crates.values():
            outside = max(outside, int((~layout.inside_corridor(layout.crate_corners(p))).sum()))
        if on_step:
            on_step(t, cmd, sim)
        t += dt
    return {"ok": ctrl.state is State.DONE, "error": ctrl.error, "time_s": t, "states": states, "max_outside": outside}


def initial_crates(layout: YStationLayout, n_empty: int | None = None) -> tuple[dict, list]:
    """처음 상태: 로봇 위 찬 상자 'full_0' + 가지 B 대기열의 빈 상자들. 반환: (상자 위치, B 대기열 id)."""
    n = layout.cfg.n_empty if n_empty is None else n_empty
    n = min(n, layout.b_capacity)
    crates = {"full_0": np.array([layout.rest_x, 0.0])}
    queue = []
    for k in range(n):
        cid = f"empty_{k}"
        crates[cid] = layout.branch_point("B", layout.b_queue_s(k)).copy()
        queue.append(cid)
    return crates, queue
