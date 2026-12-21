"""적재 로봇의 교환대 도킹 제어 (numpy 만, Isaac·ROS 불필요). 2026-12-14 에 world/y_station/docking.py 에서 옮겨 왔다.

flowchart 4.4 의 LE10 ~ LE15 (docking_controller.py 자리):
    LE10 정지·도킹 접근 및 상대 오차 보정   → APPROACH
    LE11 오차·정지 모두 만족? (X/Y ±3 mm, yaw ±0.5°) → SETTLE 에서 판정 → DOCKED
    LE12 재시도 3회 미만이면               → RETREAT
    LE15 접근 반대로 0.3 m 이동 후 다시 접근 → APPROACH
    3회를 다 쓰면 FAILED (DOCKING_FAILED)

입력은 도킹 오차 (ex, ey, eyaw) 와 로봇 속도, 출력은 차동구동 명령 (v, w) 뿐이다.
    도킹 오차 = 교환대 좌표계에서 본 로봇 '도킹 지점' 의 자세 (deck_point). 도킹 지점은 base_link 에서 DECK_OFFSET 만큼 앞이다.
    정확히 도킹하면 (0, 0, 0), 교환대에서 멀수록 ex 가 음수다. 접근은 +X 방향 전진이다.
ROS 에서는 nodes/transport_controller.py 가 odom 에서 자세·속도를 읽어 넣고 (v, w) 를 cmd_vel 로 낸다.
world/y_station/docking.py 는 이 파일을 다시 내보내고, 덱 치수(DeckModuleSpec)로 오차를 구하는 dock_error 만 따로 둔다.
"""

from __future__ import annotations

import enum
import math
from dataclasses import dataclass

import numpy as np


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


DECK_OFFSET = (0.395515, 0.0)  # base_link 원점 → 로봇의 '도킹 지점' (덱 앞 끝에서 dock_gap 만큼 앞). 차체 좌표 [m]
#   MiR250 + 덱 모듈 값: 차체 길이 0.800 / 2 − 차체 중심 치우침 0.004485 (world/y_station/mir_deck_conveyor.mir_base_xy 와 같다)


def deck_point(base_xy_yaw, deck_offset=DECK_OFFSET) -> np.ndarray:
    """base_link 의 월드 자세 (x, y, yaw) → 로봇에 붙은 도킹 지점의 월드 자세 (x, y, yaw)."""
    x, y, yaw = (float(v) for v in base_xy_yaw)
    ox, oy = deck_offset
    return np.array([x + math.cos(yaw) * ox - math.sin(yaw) * oy, y + math.sin(yaw) * ox + math.cos(yaw) * oy, yaw])


def dock_error(base_xy_yaw, dock_pos, dock_yaw_deg: float, deck_offset=DECK_OFFSET) -> np.ndarray:
    """MiR250 base_link 의 월드 자세 (x, y, yaw[rad]) → 도킹 오차 (ex, ey [m], eyaw [rad])."""
    dx, dy, dyaw = deck_point(base_xy_yaw, deck_offset)
    a = math.radians(dock_yaw_deg)
    px, py = dx - dock_pos[0], dy - dock_pos[1]
    return np.array([math.cos(a) * px + math.sin(a) * py, -math.sin(a) * px + math.cos(a) * py, wrap(dyaw - a)])


def dock_frame(dock_base_xy, approach_xy, deck_offset=DECK_OFFSET) -> tuple[np.ndarray, float]:
    """도로 지도의 도킹 자리(base_link 가 서는 곳)와 접근점 → 교환대 좌표계 (도킹 지점 위치, 접근 방향 [deg]).

    접근 방향 = 접근점에서 도킹 자리를 보는 방향. 정확히 도킹하면 dock_error 가 (0, 0, 0) 이 된다.
    """
    d, s = np.asarray(dock_base_xy, float), np.asarray(approach_xy, float)
    yaw = math.atan2(d[1] - s[1], d[0] - s[0])
    return deck_point((d[0], d[1], yaw), deck_offset)[:2], math.degrees(yaw)


def wheel_speeds(v: float, w: float, wheel_radius: float, wheel_base: float) -> tuple[float, float]:
    """차동구동 (v [m/s], w [rad/s]) → (왼쪽, 오른쪽) 바퀴 각속도 [rad/s]."""
    return (v - w * wheel_base / 2) / wheel_radius, (v + w * wheel_base / 2) / wheel_radius


@dataclass
class DockConfig:
    tol_xy: float = 0.003  # LE11 설계값: X/Y ±0.003 m
    tol_yaw: float = math.radians(0.5)  # LE11 설계값: yaw ±0.008727 rad
    v_max: float = 0.25  # 접근 속도 [m/s]
    v_creep: float = 0.006  # 마지막 구간 최저 속도. 구동이 0.2 s 늦게 따라와도 멈추는 동안 1.2 mm 만 더 간다
    k_v: float = 1.5  # 남은 거리 → 속도 [1/s]
    k_lat: float = 3.0  # 옆 오차 → 목표 방향 [rad/m]
    k_head: float = 2.5  # 방향 오차 → 회전 속도 [1/s]
    slope_max: float = 0.35  # 옆 오차를 줄이려고 트는 방향의 상한 [rad]
    w_max: float = 0.6  # [rad/s]
    align_dist: float = 0.25  # 남은 거리가 이보다 짧으면 옆 오차 보정을 줄이고 방향을 교환대 축에 맞춘다
    stop_ahead: float = 0.0008  # 남은 거리가 이 이하면 멈춘다 (감속 중에 더 나아가는 만큼)
    stop_speed: float = 0.003  # 이 속도 미만이면 정지로 본다 [m/s]
    settle_s: float = 0.4  # 정지가 이만큼 이어져야 오차를 판정한다
    retreat: float = 0.30  # LE15: 접근 반대로 물러나는 거리
    max_retries: int = 3  # LE12: 재도킹 최대 횟수
    timeout_s: float = 60.0  # 한 번의 접근·후퇴 제한 시간


def line_cmd(ex: float, ey: float, eyaw: float, x_goal: float, cfg: DockConfig, align: bool = True) -> tuple[float, float]:
    """교환대 X 축을 따라 ex → x_goal 로 가는 (v, w). 앞으로도 뒤로도 간다.

    옆 오차(ey)는 목표 방향을 축 쪽으로 틀어 줄인다. 후진할 때는 트는 방향이 반대다.
    align = True 면 목표에 가까워질수록 보정을 줄여 방향이 축과 나란하게 끝난다 (도킹). False 는 빠져나갈 때.
    """
    rem = x_goal - ex
    direction = 1.0 if rem >= 0 else -1.0
    dist = abs(rem)
    v = direction * min(cfg.v_max, max(cfg.v_creep, cfg.k_v * dist))
    blend = min(1.0, dist / cfg.align_dist) if align else 1.0
    target = -direction * blend * max(-cfg.slope_max, min(cfg.slope_max, math.atan(cfg.k_lat * ey)))
    err = wrap(target - eyaw)
    w = max(-cfg.w_max, min(cfg.w_max, cfg.k_head * err))
    return v * max(0.0, math.cos(err)), w


class DockState(str, enum.Enum):
    IDLE = "IDLE"
    APPROACH = "APPROACH"
    SETTLE = "SETTLE"
    RETREAT = "RETREAT"
    DOCKED = "DOCKED"
    FAILED = "FAILED"


class DockingController:
    """도킹 접근 → 정지 → 오차 판정 → (재도킹) 을 스스로 진행한다. 매 제어 주기에 step() 을 부른다."""

    def __init__(self, cfg: DockConfig | None = None):
        self.cfg = cfg or DockConfig()
        self.state = DockState.IDLE
        self.retry_count = 0
        self.error_code = ""
        self.final_error = None  # 마지막 판정 때의 (ex, ey, eyaw)
        self._still = 0.0
        self._t = 0.0

    @property
    def done(self) -> bool:
        return self.state in (DockState.DOCKED, DockState.FAILED)

    @property
    def docked(self) -> bool:
        return self.state is DockState.DOCKED

    def start(self):
        self.state, self.retry_count, self.error_code, self.final_error = DockState.APPROACH, 0, "", None
        self._still = self._t = 0.0

    def within(self, err) -> bool:
        c = self.cfg
        return abs(err[0]) <= c.tol_xy and abs(err[1]) <= c.tol_xy and abs(err[2]) <= c.tol_yaw

    def _go(self, s: DockState):
        self.state, self._still, self._t = s, 0.0, 0.0

    def step(self, err, speed: float, dt: float) -> tuple[float, float]:
        """err = dock_error(), speed = 로봇 선속도 크기 [m/s]. 반환 (v, w)."""
        c = self.cfg
        ex, ey, eyaw = (float(v) for v in err)
        if self.done or self.state is DockState.IDLE:
            return 0.0, 0.0
        self._t += dt
        if self._t > c.timeout_s and self.state is not DockState.SETTLE:
            self.state, self.error_code, self.final_error = DockState.FAILED, "DOCKING_TIMEOUT", (ex, ey, eyaw)
            return 0.0, 0.0
        if self.state is DockState.APPROACH:
            if ex >= -c.stop_ahead:
                self._go(DockState.SETTLE)
                return 0.0, 0.0
            return line_cmd(ex, ey, eyaw, 0.0, c)
        if self.state is DockState.RETREAT:
            if ex <= -c.retreat:
                self._go(DockState.APPROACH)
                return 0.0, 0.0
            return line_cmd(ex, ey, eyaw, -c.retreat - 0.02, c, align=False)
        # SETTLE: 명령 0 을 준 것만으로 정지라고 보지 않는다. 실제 속도가 떨어진 뒤에 오차를 본다
        self._still = self._still + dt if speed < c.stop_speed else 0.0
        if self._still >= c.settle_s:
            self.final_error = (ex, ey, eyaw)
            if self.within(err):
                self.state = DockState.DOCKED
            elif self.retry_count < c.max_retries:
                self.retry_count += 1
                self._go(DockState.RETREAT)
            else:
                self.state, self.error_code = DockState.FAILED, "DOCKING_FAILED"
        return 0.0, 0.0


class DiffDriveModel:
    """Isaac 없이 돌려 보는 차동구동 로봇 (도킹 오차 좌표). 속도는 1차 지연으로 명령을 따라간다."""

    def __init__(self, err0, tau: float = 0.05):
        self.err = np.array(err0, float)
        self.v = self.w = 0.0
        self.tau = tau

    def step(self, v_cmd: float, w_cmd: float, dt: float):
        a = min(1.0, dt / self.tau)
        self.v += a * (v_cmd - self.v)
        self.w += a * (w_cmd - self.w)
        self.err[0] += self.v * math.cos(self.err[2]) * dt
        self.err[1] += self.v * math.sin(self.err[2]) * dt
        self.err[2] = wrap(self.err[2] + self.w * dt)


def run_docking(err0, cfg: DockConfig | None = None, dt: float = 1 / 120, max_s: float = 120.0, tau: float = 0.05):
    """모델로 도킹을 끝까지 돌린다. 반환 (제어기, 모델, 걸린 시간)."""
    ctrl, model = DockingController(cfg), DiffDriveModel(err0, tau)
    ctrl.start()
    t = 0.0
    while not ctrl.done and t < max_s:
        v, w = ctrl.step(model.err, abs(model.v), dt)
        model.step(v, w, dt)
        t += dt
    return ctrl, model, t
