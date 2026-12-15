"""놓기 순서 제어 (ROS 없이 도는 상태 기계). 노드(place_controller)는 이 클래스에 서비스·실행기만 꽂는다.

    PlaceSequence(arm, services, executor, ...).run(task_id) → PlaceOutcome

순서 (2026-12-12: 손목 카메라로 재고, 채움 비율이 낮은 구역에 놓는다)
    1. 상자 자세 확인                         실패 → TF_INVALID (팔은 움직이지 않음)
    2. RETREAT → TO_SHOOT → SHOOT_SETTLE      촬영 자세에 멈춤
    3. 측정 (services.measure)                상자 높이맵을 새로 재고, 직전에 놓은 딸기도 이때 확인된다
                                              실패 → measure_retries번 다시. 계속 실패하면 측정 없이 예약(allow_blind)
    4. 구역 예약 (services.reserve)           실패 → 예약 쪽 오류 코드 그대로 (CRATE_FULL 등)
    5. 경로 계획 (plan_place)                 IK·충돌 실패 → 예약 풀기(닿지 않음 표시) → 다시 예약 (최대 max_replans번)
    6. TRANSFER → SETTLE 실행
    7. 상자 자세 다시 확인                    무효 또는 pose_tol 넘게 달라짐 → 딸기를 쥔 채 멈춤, 예약 풀기, TF_INVALID
    8. DESCEND_FAST → DESCEND_SLOW → RELEASE  RELEASE(손가락을 조금 벌림) 이후에는 되돌릴 수 없음 (opened = True)
    9. ASCEND → OPEN_FULL
   10. 장부 반영 (services.commit "PLACED")   이 딸기가 실제로 들어갔는지는 다음 딸기의 3번 측정에서 확인된다

규칙
    - 그리퍼를 벌리기 전의 실패: 딸기를 쥔 채 멈추고 예약을 푼다 (holding_berry = True). 위쪽 제어가 다시 시도할 수 있다.
    - 그리퍼를 벌린 뒤의 실패: 다시 놓지 않는다. PLACEMENT_UNCERTAIN으로 반영한다.
    - 같은 task_id로 다시 부르면: 이미 벌렸던 작업은 앞 결과를 그대로 돌려준다 (딸기를 두 번 놓지 않음).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Protocol, Sequence

import numpy as np

from .arm_kinematics import ArmModel, rotation_angle_deg
from .collision_world import CollisionWorld
from .error_codes import ARM_IK_FAILED, MOTION_FAILED, PLACEMENT_UNCERTAIN, RESERVE_FAILED, TF_INVALID
from .place_path import (GRIPPER, JOINT, LINEAR, RELEASE, SETTLE, WAIT, PlaceParams, PlacePlan, PlanError, Segment,
                         plan_approach, plan_place)
from .reachability import ShootParams

PLACED = "PLACED"


@dataclass(frozen=True)
class Reservation:
    """services.reserve 응답 (ReserveSlot.srv). place_point = (구역 중심 x, y, 구역 최고 높이), 상자 좌표.

    grasp_height: 놓을 때 파지 위치(패드 중심) 높이. blind: 측정 없이 고른 구역.
    """

    success: bool
    token: str = ""
    zone_id: int = -1
    place_point: tuple[float, float, float] = (0.0, 0.0, 0.0)
    grasp_height: float = 0.0
    open_axis_yaw: float = 0.0
    blind: bool = False
    error_code: str = ""
    message: str = ""


@dataclass(frozen=True)
class Measurement:
    """services.measure 응답. success = 높이맵을 새로 얻었는가."""

    success: bool
    error_code: str = ""
    message: str = ""


class PlaceServices(Protocol):
    def crate_pose(self) -> np.ndarray | None:
        """팔 베이스 → 상자 (4×4). 믿을 수 없으면 None."""

    def measure(self, task_id: str) -> Measurement:
        """촬영 자세에 멈춘 상태에서 상자를 잰다 (구역 장부의 높이맵 갱신 + 직전에 놓은 딸기 확인까지 맡는다)."""

    def reserve(self, task_id: str, allow_blind: bool) -> Reservation: ...

    def release(self, token: str, unreachable: bool) -> None:
        """예약 풀기. unreachable = True면 이 정차 위치에서 그 구역을 후보에서 뺀다."""

    def commit(self, token: str, result: str) -> None: ...


class ArmExecutor(Protocol):
    def current_joints(self) -> Sequence[float]: ...

    def move_joints(self, q_path: Sequence[np.ndarray], duration: float) -> bool: ...

    def move_linear(self, q_path: Sequence[np.ndarray], duration: float, tcp_speed: float) -> bool: ...

    def gripper(self, mode: str, finger_joint: float | None) -> bool:
        """mode: "release"(finger_joint 각도까지만 벌림) / "open"(완전 개방)."""

    def wait(self, seconds: float) -> None: ...

    def stop(self) -> None: ...


@dataclass(frozen=True)
class PlaceOutcome:
    success: bool
    task_id: str
    error_code: str = ""
    message: str = ""
    zone_id: int = -1
    opened: bool = False  # 그리퍼를 벌렸는가 (True면 딸기는 손에 없다)
    holding_berry: bool = True
    placement_result: str = ""
    replans: int = 0
    blind: bool = False  # 측정 없이 놓았는가
    steps: tuple[str, ...] = ()


@dataclass
class _Run:
    task_id: str
    steps: list[str] = field(default_factory=list)
    replans: int = 0
    zone_id: int = -1
    blind: bool = False


class PlaceSequence:
    def __init__(self, arm: ArmModel, services: PlaceServices, executor: ArmExecutor,
                 params: PlaceParams | None = None, world_factory: Any = None, max_replans: int = 2,
                 pose_tol: float = 0.010, pose_rot_tol_deg: float = 2.0, shoot: ShootParams | None = None,
                 measure_retries: int = 1, on_step: Any = None) -> None:
        """world_factory(t_arm_crate) → CollisionWorld | None (상자 자세마다 충돌 세계를 만든다).

        on_step(name): 구간 실행·측정·예약·확정을 시작할 때마다 불린다 (노드의 진행 상황 알림용).
        """
        self.arm, self.services, self.executor = arm, services, executor
        self.params = params or PlaceParams()
        self.shoot = shoot or ShootParams()
        self.world_factory = world_factory
        self.max_replans, self.pose_tol, self.pose_rot_tol_deg = max_replans, pose_tol, pose_rot_tol_deg
        self.measure_retries = measure_retries
        self.on_step = on_step
        self._opened: dict[str, PlaceOutcome] = {}

    # ------------------------------------------------------------------
    def _outcome(self, run: _Run, ok: bool, code: str = "", message: str = "", **kw: Any) -> PlaceOutcome:
        return PlaceOutcome(ok, run.task_id, code, message, run.zone_id, replans=run.replans, blind=run.blind,
                            steps=tuple(run.steps), **kw)

    def _notify(self, name: str) -> None:
        if self.on_step is not None:
            self.on_step(name)

    def _execute(self, seg: Segment) -> bool:
        self._notify(seg.name)
        if seg.kind == LINEAR:
            return bool(self.executor.move_linear(seg.q_path, seg.duration, seg.tcp_speed))
        if seg.kind == JOINT:
            return bool(self.executor.move_joints(seg.q_path, seg.duration))
        if seg.kind == GRIPPER:
            ok = bool(self.executor.gripper(seg.gripper, seg.finger_joint))
            self.executor.wait(seg.duration)
            return ok
        if seg.kind == WAIT:
            self.executor.wait(seg.duration)
            return True
        raise ValueError(f"모르는 구간 종류: {seg.kind}")

    def _pose_moved(self, a: np.ndarray, b: np.ndarray) -> bool:
        return (float(np.linalg.norm(a[:3, 3] - b[:3, 3])) > self.pose_tol
                or rotation_angle_deg(a[:3, :3], b[:3, :3]) > self.pose_rot_tol_deg)

    def _joints(self) -> np.ndarray:
        return np.asarray(self.executor.current_joints(), dtype=float)

    def _measure(self, run: _Run) -> bool:
        """측정 성공 여부. 실패가 이어지면 False → 측정 없이 예약한다."""
        for _ in range(self.measure_retries + 1):
            self._notify("MEASURE")
            try:
                m = self.services.measure(run.task_id)
            except Exception as e:  # noqa: BLE001  (측정 실패는 놓기 실패가 아님)
                m = Measurement(False, "MEASURE_ERROR", str(e))
            if m.success:
                run.steps.append("MEASURE")
                return True
            run.steps.append(f"MEASURE_FAIL:{m.error_code}")
        return False

    def _plan(self, run: _Run, pose: np.ndarray, world: CollisionWorld | None,
              measured: bool) -> tuple[Reservation, PlacePlan] | PlaceOutcome:
        last = ""
        while True:
            self._notify("RESERVE")
            res = self.services.reserve(run.task_id, not measured)
            if not res.success:
                code = res.error_code or RESERVE_FAILED
                if run.replans and last:  # 닿는 구역이 더 없음
                    code, res = ARM_IK_FAILED, Reservation(False, message=last)
                return self._outcome(run, False, code, res.message or "구역 예약 실패")
            run.zone_id, run.blind = res.zone_id, res.blind
            run.steps.append(f"RESERVE:{res.zone_id}")
            try:
                return res, plan_place(self.arm, pose, res.place_point[:2], res.grasp_height, self._joints(),
                                       res.open_axis_yaw, self.params, world)
            except PlanError as e:
                last = f"구역 {res.zone_id}: {e.message}"
                run.steps.append(f"PLAN_FAIL:{e.code}")
                self.services.release(res.token, True)
                if run.replans >= self.max_replans:
                    return self._outcome(run, False, e.code, last)
                run.replans += 1

    # ------------------------------------------------------------------
    def run(self, task_id: str) -> PlaceOutcome:
        if task_id in self._opened:
            return self._opened[task_id]
        run = _Run(task_id)

        pose = self.services.crate_pose()
        if pose is None:
            return self._outcome(run, False, TF_INVALID, "상자 자세 없음")
        pose = np.asarray(pose, dtype=float)
        world: CollisionWorld | None = self.world_factory(pose) if self.world_factory else None

        # 촬영 자세까지
        try:
            approach = plan_approach(self.arm, pose, self._joints(), self.shoot, self.params, world)
        except PlanError as e:
            run.steps.append(f"PLAN_FAIL:{e.code}")
            return self._outcome(run, False, e.code, e.message)
        for seg in approach.segments:
            if not self._execute(seg):
                self.executor.stop()
                run.steps.append(f"FAIL:{seg.name}")
                return self._outcome(run, False, MOTION_FAILED, f"{seg.name} 실행 실패")
            run.steps.append(seg.name)

        measured = self._measure(run)
        planned = self._plan(run, pose, world, measured)
        if isinstance(planned, PlaceOutcome):
            return planned
        res, plan = planned

        opened = False
        for seg in plan.segments:
            if not self._execute(seg):
                self.executor.stop()
                run.steps.append(f"FAIL:{seg.name}")
                if not opened:
                    self.services.release(res.token, False)
                    return self._outcome(run, False, MOTION_FAILED, f"{seg.name} 실행 실패")
                return self._finish(run, res, PLACEMENT_UNCERTAIN, f"{seg.name} 실행 실패 (그리퍼는 이미 벌림)")
            run.steps.append(seg.name)
            if seg.name == SETTLE:  # 내려가기 직전 상자 자세 다시 확인
                now = self.services.crate_pose()
                if now is None or self._pose_moved(pose, np.asarray(now, dtype=float)):
                    self.executor.stop()
                    self.services.release(res.token, False)
                    return self._outcome(run, False, TF_INVALID, "대기 중 상자 자세가 무효이거나 달라짐")
            if seg.name == RELEASE:
                opened = True
        return self._finish(run, res, PLACED)

    def _finish(self, run: _Run, res: Reservation, result: str, message: str = "") -> PlaceOutcome:
        """그리퍼를 벌린 뒤의 마무리: 장부에 반영하고 결과를 기억한다."""
        self._notify("COMMIT")
        self.services.commit(res.token, result)
        run.steps.append(f"COMMIT:{result}")
        ok = result != PLACEMENT_UNCERTAIN
        out = self._outcome(run, ok, "" if ok else PLACEMENT_UNCERTAIN, message, opened=True,
                            holding_berry=False, placement_result=result)
        self._opened[run.task_id] = out
        return out
