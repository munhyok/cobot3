"""길 따라가기: 직선 하나를 따라가는 DriveLeg 와 제자리 회전 TurnInPlace (navigation_controller.py 의 주행 부분).

입력은 로봇 자세 (x, y, yaw) 와 실제 속도, 출력은 (v, w) 뿐이다. 센서를 쓰지 않는다.
시뮬레이션에서는 base_link 의 자세를 그대로 넣고, 실제 시스템에서는 TF (map ← base_link) · odom · cmd_vel 이 된다.
"명령 0 = 정지" 가 아니다: 실제 속도가 떨어진 것을 본 뒤에 끝났다고 한다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .road_graph import wrap


@dataclass(frozen=True)
class FollowConfig:
    # 직선
    k_v: float = 1.0  # 남은 거리 → 속도 [1/s]
    v_creep: float = 0.02  # 끝에서의 최저 속도 [m/s]
    accel: float = 0.5  # 가속 한계 [m/s²]
    k_lat: float = 2.5  # 옆 오차 → 틀 각도 (atan(k_lat · 오차))
    slope_max: float = 0.35  # 중심선으로 돌아올 때 트는 각도 한계 [rad]
    k_head: float = 2.5  # 방향 오차 → 각속도 [1/s]
    w_max: float = 0.6  # 직선 주행 중 각속도 한계 [rad/s]
    align_dist: float = 0.30  # 끝에서 이 거리 안이면 옆 보정을 줄여 방향을 선과 나란하게 맞춘다 [m]
    stop_ahead: float = 0.004  # 목표 이만큼 앞에서 명령을 0 으로 [m]
    zone_lead: float = 0.05  # 더 느린 구간은 이만큼 앞에서 이미 그 속도가 되게 줄인다 [m]
    # 제자리 회전
    k_turn: float = 2.0
    w_turn_max: float = 0.6  # [rad/s]
    w_turn_min: float = 0.03
    alpha: float = 1.2  # 각가속 한계 [rad/s²]
    yaw_tol: float = math.radians(0.5)
    # 정지 판정
    stop_speed: float = 0.005  # [m/s]
    stop_rate: float = 0.01  # [rad/s]
    settle_s: float = 0.2

    def __post_init__(self):
        if min(self.k_v, self.accel, self.k_head, self.k_turn, self.alpha, self.settle_s) <= 0:
            raise ValueError("이득·가속 한계·정지 시간은 0 보다 커야 한다")
        if min(self.v_creep, self.w_turn_min) <= 0:
            raise ValueError("v_creep, w_turn_min 은 0 보다 커야 한다")


class DriveLeg:
    """p0 → p1 직선을 따라간다. reverse = 차체가 진행 방향의 반대를 보고 뒤로 간다.

    speed_zones: [(p0 에서 잰 끝 거리, 제한 속도)] 를 거리 순서로. 구간마다 제한 속도가 다를 때 쓴다.
    """

    def __init__(self, p0, p1, reverse: bool = False, v_max: float = 0.5, cfg: FollowConfig | None = None, speed_zones=None):
        self.p0, self.p1 = np.asarray(p0, float)[:2], np.asarray(p1, float)[:2]
        self.length = float(np.linalg.norm(self.p1 - self.p0))
        if self.length <= 0:
            raise ValueError("직선의 길이가 0 이다")
        self.dir = (self.p1 - self.p0) / self.length
        self.travel = math.atan2(self.dir[1], self.dir[0])
        self.reverse = reverse
        self.cfg = cfg or FollowConfig()
        self.zones = sorted(speed_zones) if speed_zones else [(self.length, v_max)]
        self.v_cmd = 0.0
        self.stopping = False
        self.done = False
        self._still = 0.0

    def errors(self, pose) -> tuple[float, float, float]:
        """(남은 거리, 옆 오차: 진행 방향의 왼쪽이 +, 방향 오차) [m, m, rad]."""
        rel = np.asarray(pose[:2], float) - self.p0
        along = float(rel @ self.dir)
        lat = float(self.dir[0] * rel[1] - self.dir[1] * rel[0])
        body = self.travel + (math.pi if self.reverse else 0.0)
        return self.length - along, lat, wrap(float(pose[2]) - body)

    def limit(self, rem: float) -> float:
        """지금 자리와, 감속해서 지킬 수 있는 다음 구간의 제한 속도."""
        along = self.length - rem
        v, start = self.zones[-1][1], 0.0
        for end, vz in self.zones:
            if along <= end:
                v = vz
                break
        for end, vz in self.zones:  # 앞에 더 느린 구간이 있으면 그 시작점까지의 거리에 맞춰 미리 줄인다
            if start > along:
                v = min(v, vz + self.cfg.k_v * max(0.0, start - along - self.cfg.zone_lead))
            start = end
        return v

    def hold(self, speed: float) -> tuple[float, float]:
        """잠깐 세운다 (앞이 막혔을 때). 다시 step 을 부르면 이어서 간다."""
        self.v_cmd = 0.0
        return 0.0, 0.0

    def step(self, pose, speed: float, dt: float) -> tuple[float, float]:
        c = self.cfg
        rem, lat, herr = self.errors(pose)
        if self.stopping or rem <= c.stop_ahead:
            self.stopping = True
            self.v_cmd = 0.0
            self._still = self._still + dt if abs(speed) < c.stop_speed else 0.0
            self.done = self._still >= c.settle_s
            return 0.0, 0.0
        v_des = min(self.limit(rem), max(c.v_creep, c.k_v * rem))
        self.v_cmd = min(v_des, self.v_cmd + c.accel * dt)
        blend = min(1.0, rem / c.align_dist)
        target = -blend * max(-c.slope_max, min(c.slope_max, math.atan(c.k_lat * lat)))
        err = wrap(target - herr)
        w = max(-c.w_max, min(c.w_max, c.k_head * err))
        v = self.v_cmd * max(0.0, math.cos(err))
        return (-v if self.reverse else v), w


class TurnInPlace:
    """제자리에서 target [rad] 방향으로 돈다 (가까운 쪽으로)."""

    def __init__(self, target: float, cfg: FollowConfig | None = None):
        self.target = wrap(target)
        self.cfg = cfg or FollowConfig()
        self.w_cmd = 0.0
        self.done = False
        self._still = 0.0

    def error(self, pose) -> float:
        return wrap(self.target - float(pose[2]))

    def step(self, pose, yaw_rate: float, dt: float) -> tuple[float, float]:
        c = self.cfg
        err = self.error(pose)
        if abs(err) <= c.yaw_tol:
            self.w_cmd = 0.0
            self._still = self._still + dt if abs(yaw_rate) < c.stop_rate else 0.0
            self.done = self._still >= c.settle_s
            return 0.0, 0.0
        self._still = 0.0
        w_des = math.copysign(min(c.w_turn_max, max(c.w_turn_min, c.k_turn * abs(err))), err)
        step = c.alpha * dt
        self.w_cmd = max(self.w_cmd - step, min(self.w_cmd + step, w_des))
        return 0.0, self.w_cmd


class DiffDriveModel:
    """Isaac 없이 돌려 보는 차동 구동 모델. 속도가 명령을 시간 상수 tau 로 따라간다."""

    def __init__(self, pose, tau: float = 0.05):
        self.pose = np.array(pose, float)
        self.v = 0.0
        self.w = 0.0
        self.tau = tau

    def step(self, v_cmd: float, w_cmd: float, dt: float):
        a = min(1.0, dt / self.tau)
        self.v += a * (v_cmd - self.v)
        self.w += a * (w_cmd - self.w)
        self.pose[0] += self.v * math.cos(self.pose[2]) * dt
        self.pose[1] += self.v * math.sin(self.pose[2]) * dt
        self.pose[2] = wrap(self.pose[2] + self.w * dt)
