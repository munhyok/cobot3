"""place_controller 노드가 쓰는 ROS 없는 부분 (rclpy 없이 테스트 가능).

    stage_of / StageTracker : PlaceSequence의 단계 이름 → 액션 피드백의 current_stage, 진행률
    commit_state            : 놓기 결과 → ReserveSlot COMMIT의 final_slot_state
    result_fields           : PlaceOutcome → PlaceResult.msg에 넣을 값 (dict)
    PoseHolder              : 최신 상자 자세 보관. 오래됐으면 없는 것으로 본다
    LastPlaced              : 상자마다 직전에 놓은 구역 (다음 측정에서 확인할 구역)
    RequestIds              : 서비스 요청 번호 (task_id + 종류 + 차례)
    TimedExecutor           : 가짜 팔 실행기 (경로의 마지막 값으로 바꾸고 시간만 보낸다). 단계 알림·취소 포함
"""

from __future__ import annotations

import threading
import time
from typing import Any, Callable, Sequence

import numpy as np

from .core.error_codes import PLACEMENT_UNCERTAIN
from .core.place_sequence import PLACED, PlaceOutcome

# 액션 피드백 단계 (순서 = 진행 순서)
STAGES = ("RETREAT", "TO_SHOOT", "MEASURE", "RESERVE", "TRANSFER", "DESCEND", "RELEASE", "ASCEND", "COMMIT")
_STEP_TO_STAGE = {
    "RETREAT": "RETREAT", "TO_SHOOT": "TO_SHOOT", "SHOOT_TURN": "TO_SHOOT", "SHOOT_SETTLE": "TO_SHOOT", "MEASURE": "MEASURE",
    "MEASURE_FAIL": "MEASURE", "RESERVE": "RESERVE", "PLAN_FAIL": "RESERVE", "TRANSFER": "TRANSFER",
    "SETTLE": "TRANSFER", "DESCEND_FAST": "DESCEND", "DESCEND_SLOW": "DESCEND", "RELEASE": "RELEASE",
    "ASCEND": "ASCEND", "OPEN_FULL": "ASCEND", "COMMIT": "COMMIT",
}
CANCELED = "CANCELED"
FAILED = "FAILED"
GOAL_REJECTED = "GOAL_REJECTED"


def stage_of(step: str) -> str:
    """단계 이름("RESERVE:3", "PLAN_FAIL:ARM_IK_FAILED", "FAIL:TRANSFER" 포함) → 피드백 단계. 모르면 ""."""
    name = step.split(":", 1)
    key = name[1] if name[0] == "FAIL" and len(name) > 1 else name[0]
    return _STEP_TO_STAGE.get(key, "")


def progress_of(stage: str) -> float:
    return (STAGES.index(stage) + 1) / len(STAGES) if stage in STAGES else 0.0


class StageTracker:
    """단계가 바뀔 때만 callback(stage, progress)을 부른다. 진행률은 뒤로 가지 않는다 (다시 예약해도)."""

    def __init__(self, callback: Callable[[str, float], None]) -> None:
        self._cb, self.stage, self.progress = callback, "", 0.0

    def enter(self, step: str) -> None:
        stage = stage_of(step)
        if not stage or stage == self.stage:
            return
        self.stage = stage
        self.progress = max(self.progress, progress_of(stage))
        self._cb(stage, self.progress)


def commit_state(result: str) -> str:
    """그리퍼를 벌린 뒤에는 딸기가 손에 없다 → 장부에는 OCCUPIED. 실제로 안 들어갔으면 다음 측정이 바로잡는다."""
    if result in (PLACED, PLACEMENT_UNCERTAIN):
        return "OCCUPIED"
    raise ValueError(f"확정할 수 없는 결과: {result!r}")


def result_fields(out: PlaceOutcome, drop_height: float | None = None, duration: float = 0.0,
                  canceled: bool = False) -> dict[str, Any]:
    """PlaceResult.msg 값. 이 딸기가 상자에 들어갔는지는 다음 측정에서 확인되므로 inside_known은 항상 False."""
    if out.opened:
        status = PLACED if out.success else PLACEMENT_UNCERTAIN
        slot_state = "OCCUPIED"
    else:
        status = CANCELED if canceled else FAILED
        slot_state = "RELEASED" if out.zone_id >= 0 else ""
    steps = set(out.steps)
    descended = any(s in steps or f"FAIL:{s}" in steps for s in ("DESCEND_FAST", "DESCEND_SLOW", "RELEASE"))
    arm_clear = "ASCEND" in steps or not descended
    return {
        "task_id": out.task_id, "slot_index": int(out.zone_id), "success": bool(out.success), "status": status,
        "error_code": out.error_code, "inside_crate": False, "inside_known": False, "quality_status": "UNKNOWN",
        "drop_height_valid": bool(out.opened and drop_height is not None),
        "drop_height_m": float(drop_height) if (out.opened and drop_height is not None) else 0.0,
        "contact_force_valid": False, "contact_force_n": 0.0, "arm_clear": bool(arm_clear),
        "slot_state": slot_state, "duration_sec": float(duration), "blind": bool(out.blind),
        "holding_berry": bool(out.holding_berry), "message": out.message,
    }


class PoseHolder:
    """최신 자세(4×4)와 받은 시각. get(now)는 max_age보다 오래됐으면 None."""

    def __init__(self, max_age: float = 0.5) -> None:
        self.max_age = float(max_age)
        self._pose: np.ndarray | None = None
        self._stamp = 0.0
        self._lock = threading.Lock()

    def update(self, stamp: float, pose: np.ndarray) -> None:
        with self._lock:
            self._pose, self._stamp = np.asarray(pose, dtype=float).copy(), float(stamp)

    def get(self, now: float) -> np.ndarray | None:
        with self._lock:
            if self._pose is None or now - self._stamp > self.max_age or now < self._stamp - self.max_age:
                return None
            return self._pose.copy()


class LastPlaced:
    """로봇의 지금 상자에 직전에 놓은 구역 (다음 측정에서 확인할 구역). 확인이 끝나면 clear한다."""

    def __init__(self) -> None:
        self._zone: dict[tuple[str, str], int] = {}

    def set(self, robot: str, crate_id: str, zone_id: int) -> None:
        self._zone = {k: v for k, v in self._zone.items() if k[0] != robot}  # 로봇마다 지금 상자 하나만
        self._zone[(robot, crate_id)] = int(zone_id)

    def peek(self, robot: str, crate_id: str) -> int:
        return self._zone.get((robot, crate_id), -1)

    def clear(self, robot: str, crate_id: str) -> None:
        self._zone.pop((robot, crate_id), None)


class RequestIds:
    """request_id = "<task_id>/<종류><차례>". 같은 작업 안에서 겹치지 않는다 (서비스 쪽 멱등 처리용)."""

    def __init__(self, task_id: str) -> None:
        self.task_id, self._n = task_id, 0

    def next(self, kind: str) -> str:
        self._n += 1
        return f"{self.task_id}/{kind}{self._n}"



class TimedExecutor:
    """가짜 팔 실행기 (ArmExecutor). 팔을 움직이지 않고 관절 값만 경로의 마지막 값으로 바꾼다.

    time_scale: 구간 시간에 곱하는 값 (0 = 기다리지 않음). on_segment(q): 구간이 끝날 때마다 불린다.
    cancel(): 진행 중인 구간부터 실패(False)로 끝난다 → PlaceSequence가 멈춤 처리를 한다.
    """

    def __init__(self, q_start: Sequence[float], time_scale: float = 1.0,
                 on_segment: Callable[[np.ndarray], None] | None = None,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        self.q = np.asarray(q_start, dtype=float).copy()
        self.time_scale, self.on_segment, self._sleep = float(time_scale), on_segment, sleep
        self.finger: float | None = None
        self.stopped = 0
        self._cancel = threading.Event()

    def cancel(self) -> None:
        self._cancel.set()

    def reset(self) -> None:
        self._cancel.clear()

    @property
    def canceled(self) -> bool:
        return self._cancel.is_set()

    def _spend(self, seconds: float) -> bool:
        left = max(float(seconds), 0.0) * self.time_scale
        while left > 0 and not self._cancel.is_set():
            dt = min(left, 0.05)
            self._sleep(dt)
            left -= dt
        return not self._cancel.is_set()

    def current_joints(self) -> np.ndarray:
        return self.q

    def _move(self, q_path: Sequence[np.ndarray], duration: float) -> bool:
        if not self._spend(duration):
            return False
        self.q = np.asarray(q_path[-1], dtype=float).copy()
        if self.on_segment is not None:
            self.on_segment(self.q)
        return True

    def move_joints(self, q_path: Sequence[np.ndarray], duration: float) -> bool:
        return self._move(q_path, duration)

    def move_linear(self, q_path: Sequence[np.ndarray], duration: float, tcp_speed: float) -> bool:
        return self._move(q_path, duration)

    def gripper(self, mode: str, finger_joint: float | None) -> bool:
        if self._cancel.is_set():
            return False
        self.finger = finger_joint if mode == "release" else 0.0
        return True

    def wait(self, seconds: float) -> None:
        self._spend(seconds)

    def stop(self) -> None:
        self.stopped += 1
