"""Y자 교환대의 교환 순서(상태머신)와, Isaac 없이 그 순서를 돌려 보는 벨트 속도장 시뮬레이터.

    ExchangeController : 상자 자세(센서 값)를 보고 벨트 속도·잠금을 정한다. Isaac/ROS 와 무관한 순수 로직.
                         Isaac 에서는 물리에서 읽은 상자 자세를 그대로 넣으면 된다.
    BeltFieldSim       : 상자 발자국 아래 벨트 속도의 평균으로 상자를 움직이는 단순 운동학 모델.
                         (마찰·충돌은 없다. 형상과 순서가 맞는지 확인하는 용도)

벨트 명령 형식 (교환대 좌표계)
    (vx, vy)       : 직선 벨트. 표면 속도 [m/s]
    (vx, vy, w)    : 분기 패드. 표면 속도장 v(p) = (vx, vy) + w·ẑ × (p - J)  [w: rad/s]
                     → 회전 중심 C 에 대한 원호 이송은 (vx, vy) = w·ẑ × (J - C) 로 만든다 (곡선 컨베이어)

교환 순서
    OUT_STEM   덱·줄기·패드 +X            찬 상자를 분기점 J 까지
    OUT_BRANCH 패드 = A 쪽 원호 → A 방향    원호를 돌아 가지 A 의 빈자리까지 → 거기 세움
    IN_BRANCH  B 공급·패드 = B 방향 → 원호  빈 상자 1개를 원호로 되돌려 J 까지
    IN_STEM    패드·줄기·덱 -X             로봇 덱의 스토퍼까지
    SEATING    덱 -X 로 잠깐 더 밀기        스토퍼에 붙인 뒤 위치·yaw 오차 확인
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
    belts: dict  # 벨트 이름 → (vx, vy) 또는 패드 (vx, vy, w). 없는 벨트는 정지
    lock: bool  # 로봇 위 상자 잠금 (True = 잠금)
    state: State
    robot_may_leave: bool = False
    error: str | None = None


def field_velocity(cmd, pts: np.ndarray, ref) -> np.ndarray:
    """벨트 명령 → 점들에서의 표면 속도. ref = 각속도 기준점 (패드는 J)."""
    v = np.tile(np.asarray(cmd[:2], float), (len(pts), 1))
    if len(cmd) > 2 and cmd[2]:
        d = pts - np.asarray(ref, float)
        v += cmd[2] * np.stack([-d[:, 1], d[:, 0]], axis=1)
    return v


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

    def pad_arc(self, branch: str, forward: bool) -> tuple:
        """패드 원호 명령. forward = J → 가지 쪽, False = 가지 → J 쪽."""
        L, v = self.layout, self.layout.cfg.belt_speed
        direction = 1.0 if forward else -1.0
        w = direction * L.sign(branch) * v / L.cfg.curve_radius  # A(-Y)로 나갈 때 시계 방향
        return (direction * v, 0.0, w)  # J 에서의 속도 = ±v·x̂

    def step(self, poses: dict, dt: float) -> Command:
        """poses: 상자 id → (x, y, yaw_deg), 교환대 좌표계. 반환: 이번 스텝의 벨트 명령."""
        L, c = self.layout, self.layout.cfg
        v = c.belt_speed
        px, nx = (v, 0.0), (-v, 0.0)
        to_a = tuple(v * L.branch_dir("A"))
        from_b = tuple(-v * L.branch_dir("B"))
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
            ps = L.path_s("A", poses[self.full_id])
            belts = {"pad": self.pad_arc("A", True) if ps < L.arc_len else to_a, "a_out": to_a}
            if ps >= L.a_park_s(len(self.a_stored)) - 0.003:
                self.a_stored.append(self.full_id)
                self.empty_id = self.b_queue.pop(0)
                self._go(State.IN_BRANCH)
        elif s is State.IN_BRANCH:
            ps = L.path_s("B", poses[self.empty_id])
            belts = {"b_feed": from_b, "pad": from_b if ps > L.arc_len else self.pad_arc("B", False)}
            if ps <= 0.0:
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
            if L.path_s("B", poses[self.b_queue[0]]) <= L.s_feed + 0.003:
                self._go(State.DONE)

        locked = self.state in (State.LOCKED, State.REFILL, State.DONE, State.IDLE)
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
    crates: dict = field(default_factory=dict)  # id → np.array([x, y, yaw_rad])
    n_sample: int = 5

    def __post_init__(self):
        cx, cy, _ = self.layout.cfg.crate
        g = np.linspace(-0.5, 0.5, self.n_sample) * 0.98
        self._offsets = np.array([[a * cx, b * cy] for a in g for b in g])
        self._order = ["pad", "deck", "stem", "a_out", "b_feed", "b_store"]  # 겹치면 앞쪽 벨트가 우선

    def poses(self) -> dict:
        return {k: (float(p[0]), float(p[1]), float(np.rad2deg(p[2]))) for k, p in self.crates.items()}

    def crate_twist(self, state, belt_cmd: dict) -> np.ndarray:
        """상자 (vx, vy, yaw 속도). 발자국 표본점마다 그 아래 벨트의 속도·각속도를 구해 평균."""
        a = state[2]
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        pts = np.asarray(state[:2], float) + self._offsets @ R.T
        vel = np.zeros_like(pts)
        omg = np.zeros(len(pts))
        taken = np.zeros(len(pts), bool)
        for name in self._order:
            belt = self.layout.belts[name]
            m = belt.contains(pts) & ~taken
            cmd = belt_cmd.get(name)
            if cmd is not None and m.any():
                vel[m] = field_velocity(cmd, pts[m], belt.center)
                omg[m] = cmd[2] if len(cmd) > 2 else 0.0
            taken |= m
        return np.array([*vel.mean(axis=0), omg.mean()])

    def step(self, belt_cmd: dict, dt: float, locked_id=None):
        L = self.layout
        for cid, p in self.crates.items():
            if cid == locked_id:
                continue
            p += self.crate_twist(p, belt_cmd) * dt
            if p[0] < 0 and abs(p[1]) < L.cfg.lane_width:  # 로봇 덱: 스토퍼
                p[0] = max(p[0], L.rest_x)
            if p[0] < L.pad_x0:  # 줄기·덱: 양쪽 가이드가 상자를 벨트 방향으로 바로잡는다 (단순 근사)
                p[2] -= p[2] * min(1.0, 5.0 * dt)
        # 가지 A: 끝 막이와 먼저 온 상자에 막힘 (끝에서부터 차례로)
        coords = {cid: L.path_coords("A", p) for cid, p in self.crates.items()}
        in_a = sorted((cid for cid, (s, lat) in coords.items() if s > L.s_b0 and abs(lat) < L.cfg.lane_width / 2), key=lambda cid: -coords[cid][0])
        for k, cid in enumerate(in_a):
            s, lat = coords[cid]
            if s > L.a_park_s(k):
                self.crates[cid][:2] = L.path_point("A", L.a_park_s(k), lat)


def run_exchange(layout: YStationLayout, ctrl: ExchangeController, sim: BeltFieldSim, full_id, dt: float = 0.01,
                 max_s: float = 120.0, on_step=None) -> dict:
    """교환 1회를 끝까지 돌린다. 반환: 걸린 시간, 상태 이력, 통로 이탈·방향 어긋남."""
    if not ctrl.start(full_id):
        return {"ok": False, "error": ctrl.error, "time_s": 0.0, "states": [ctrl.state.value], "max_outside": 0, "max_misalign_deg": 0.0}
    t, states, outside, misalign = 0.0, [ctrl.state.value], 0, 0.0
    while t < max_s:
        cmd = ctrl.step(sim.poses(), dt)
        if cmd.state.value != states[-1]:
            states.append(cmd.state.value)
        if cmd.state in (State.DONE, State.ERROR):
            break
        sim.step(cmd.belts, dt, locked_id=ctrl.on_robot if cmd.lock else None)
        for p in sim.crates.values():
            yaw = float(np.rad2deg(p[2]))
            outside = max(outside, int((~layout.inside_corridor(layout.crate_corners(p, yaw))).sum()))
            misalign = max(misalign, belt_misalign_deg(layout, p))
        if on_step:
            on_step(t, cmd, sim)
        t += dt
    return {"ok": ctrl.state is State.DONE, "error": ctrl.error, "time_s": t, "states": states, "max_outside": outside, "max_misalign_deg": misalign}


def belt_misalign_deg(layout: YStationLayout, state) -> float:
    """상자 방향과 그 위치의 벨트 방향 차이 [deg]. 줄기 0, 가지 ±각도, 원호 위는 접선 방향.

    분기점 근처는 두 가지의 원호가 겹치므로 둘 중 가까운 쪽 방향과 비교한다.
    """
    yaw = float(np.rad2deg(state[2]))
    if state[0] <= layout.J[0]:
        return abs(yaw)
    return min(abs(yaw - layout.path_yaw_deg(b, layout.path_s(b, state))) for b in "AB")


def initial_crates(layout: YStationLayout, n_empty: int | None = None) -> tuple[dict, list]:
    """처음 상태: 로봇 위 찬 상자 'full_0' + 가지 B 대기열의 빈 상자들 (가지 방향으로 나란히).

    반환: (상자 id → [x, y, yaw_rad], B 대기열 id)
    """
    n = layout.cfg.n_empty if n_empty is None else n_empty
    n = min(n, layout.b_capacity)
    crates = {"full_0": np.array([layout.rest_x, 0.0, 0.0])}
    queue = []
    for k in range(n):
        cid = f"empty_{k}"
        x, y, yaw = layout.spot("B", layout.b_queue_s(k))
        crates[cid] = np.array([x, y, np.deg2rad(yaw)])
        queue.append(cid)
    return crates, queue
