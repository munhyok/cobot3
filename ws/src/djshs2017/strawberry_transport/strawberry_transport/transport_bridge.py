"""transport_controller 노드에서 ROS 가 필요 없는 부분 (test/test_transport_bridge.py 가 단독으로 돌린다).

    yaw_of        쿼터니언 → yaw
    OdomHolder    가장 최근 자세·속도. max_age 넘게 안 오면 없는 것으로 본다
    state_text    임무 → "<단계>/<상태>" (피드백 · RobotStatus 의 state)
    result_fields 임무 → ExchangeResult 에 넣을 값 (dict)
    CrateIds      가짜 교환이 주는 새 상자 id (로봇마다 겹치지 않게)
"""

from __future__ import annotations

import math

import numpy as np

from .core.exchange_mission import CANCELED, ExchangeMission, Phase

GOAL_REJECTED = "GOAL_REJECTED"
STOP_SPEED = 0.003  # [m/s] 이 미만이면 정지 (DockConfig.stop_speed 와 같다)
STOP_YAW_RATE = 0.01  # [rad/s]


def yaw_of(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class OdomHolder:
    def __init__(self, max_age: float = 0.3):
        self.max_age = float(max_age)
        self._pose = None
        self._v = self._w = 0.0
        self._t = -math.inf

    def update(self, now: float, x: float, y: float, yaw: float, v: float, w: float) -> None:
        if not all(math.isfinite(a) for a in (x, y, yaw, v, w)):
            return  # 깨진 값은 안 온 것으로 친다
        self._pose, self._v, self._w, self._t = np.array([x, y, yaw], float), float(v), float(w), float(now)

    def fresh(self, now: float) -> bool:
        return self._pose is not None and 0.0 <= now - self._t <= self.max_age

    def pose(self, now: float):
        """(x, y, yaw) 또는 None (안 왔거나 오래됐다)."""
        return self._pose.copy() if self.fresh(now) else None

    def twist(self, now: float) -> tuple[float, float]:
        return (self._v, self._w) if self.fresh(now) else (0.0, 0.0)

    def stopped(self, now: float) -> bool:
        return self.fresh(now) and abs(self._v) < STOP_SPEED and abs(self._w) < STOP_YAW_RATE

    @property
    def last_pose(self):
        """오래됐어도 마지막으로 받은 자세 (결과 기록용). 받은 적이 없으면 None."""
        return None if self._pose is None else self._pose.copy()


def state_text(mission: ExchangeMission | None) -> str:
    if mission is None or mission.phase is Phase.IDLE:
        return "IDLE"
    phase, state = mission.phase.value, mission.state
    return phase if state == phase else f"{phase}/{state}"


def final_phase(mission: ExchangeMission) -> str:
    """끝났을 때 어느 단계였나 (FAILED · CANCELED 로 바뀌기 직전의 단계)."""
    if mission.phase is Phase.DONE:
        return Phase.DONE.value
    for _, phase, _, _ in reversed(mission.log):
        if phase not in (Phase.FAILED.value, Phase.CANCELED.value):
            return phase
    return Phase.IDLE.value


def result_fields(mission: ExchangeMission) -> dict:
    e = mission.dock_err
    status = "DONE" if mission.success else (CANCELED if mission.phase is Phase.CANCELED else "FAILED")
    return {
        "crate_id": mission.crate_id,
        "new_crate_id": mission.new_crate_id,
        "success": bool(mission.success),
        "status": status,
        "error_code": mission.error_code,
        "duration_sec": float(mission.t),
        "travel_distance_m": float(mission.distance),
        "retry_count": int(min(mission.retry_count, 255)),
        "docking_measurement_valid": e is not None,
        "docking_error_x_m": float(e[0]) if e is not None else 0.0,
        "docking_error_y_m": float(e[1]) if e is not None else 0.0,
        "docking_error_yaw_rad": float(e[2]) if e is not None else 0.0,
        "final_transfer_phase": final_phase(mission),
    }


class CrateIds:
    def __init__(self):
        self._n: dict = {}

    def next(self, robot_id: str) -> str:
        self._n[robot_id] = self._n.get(robot_id, 0) + 1
        return f"{robot_id}-crate-{self._n[robot_id]:03d}"
