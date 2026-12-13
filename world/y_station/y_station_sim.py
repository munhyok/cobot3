"""Y자 교환대의 상자 인계 제어(conveyor_controller 로직)와, Isaac 없이 그것을 돌려 보는 운동학 시뮬레이터.

기준 문서: docs/flowchart/strawberry_robot_flowchart_main_1.md
    4.4  LE16 "찬 상자 배출 → 빈 상자 수령·고정" (ControlConveyor.action, UNLOAD_FULL → LOAD_EMPTY)
         LE17 인계 센서·상자 ID 확인 / LE18~19 잼 복구(최대 1회, 기본 비활성) / LE20 빈 상자·잠금·정지 확인
    5.x  ConveyorStatus.msg (transfer_phase), ControlConveyor.action
    5.5.4 듀얼 컨베이어·잠금 제어 (단계별 로봇 측/스테이션 측 벨트와 인터록)

    ExchangeController  : ControlConveyor 액션 서버가 할 일. Goal(operation, crate_id) 을 받아 벨트·피벗·잠금을
                          순서 제어하고 ConveyorStatus 를 만든다. Isaac/ROS 와 무관한 순수 로직.
    TransferCoordinator : 상위 조정기(transport_controller)가 LE16 에서 하는 일. UNLOAD_FULL 결과를 본 뒤 LOAD_EMPTY 요청.
    BeltFieldSim        : 상자 발자국 아래 벨트 속도의 평균으로 상자를 움직이는 단순 운동학 모델 (마찰·충돌 없음).

벨트 명령: 벨트 이름 → 그 벨트 로컬 +X 방향 속도 [m/s]. 없는 벨트는 정지.
    deck·stem·pivot : + = 로봇에서 교환대 안쪽으로 (OUT),  - = 로봇 쪽으로 (IN)
    a_out·b_*       : + = 피벗에서 멀어지는 쪽
피벗 명령: 목표 각도 [deg] (0 = 줄기, -각도 = 가지 A, +각도 = 가지 B). 실제 각도는 센서 값으로 step() 에 넣는다.

단계 (5.5.4 의 5 단계를 피벗 동작까지 나눈 것)
    UNLOAD_FULL  : UNLOCK → OUT_TO_PIVOT → PIVOT_TO_A → OUT_TO_A → VERIFY_FULL      (phase UNLOADING → FULL_RECEIVED)
    LOAD_EMPTY   : PIVOT_TO_B → IN_TO_PIVOT → PIVOT_TO_STEM → IN_TO_ROBOT → SEATING → VERIFY_LOCK
                                                                                    (phase LOADING_EMPTY → EMPTY_LOCKED)
    그 뒤 REFILL : 스테이션이 혼자 가지 B 의 다음 빈 상자를 공급 대기 위치로 당긴다 (인계 경계 밖)
    인터록       : 피벗은 벨트가 멈추고 상자가 피벗 가운데 있거나 피벗이 비었을 때만 돈다. 피벗이 도는 동안 모든 벨트 정지.

오류 (flowchart 오류 코드)
    EMPTY_CRATE_NONE   빈 상자 없음 → 찬 상자를 배출하지 않는다 (LE9)
    WAIT_STATION       찬 상자 놓을 자리 없음
    DOCKING_UNSAFE     도킹 완료 인터록 없음
    CONVEYOR_JAM       단계 시간 초과·수신 확인 실패 → 양측 벨트 정지, 부분 인계 상태 보존
    CRATE_LOCK_FAILED  정위치 오차 초과·잠금 확인 실패
    GOAL_REJECTED      상자 ID 불일치·순서 위반·복구 불가 (flowchart 에 없는 코드. 팀 합의 필요)
"""

from __future__ import annotations

import enum
import itertools
from dataclasses import dataclass, field

import numpy as np

from y_station_layout import YStationLayout


# ============================================================
# 1. 인터페이스 형식 (strawberry_msgs 와 같은 필드)
# ============================================================
class Op(enum.IntEnum):
    """ControlConveyor.action Goal.operation."""

    UNLOAD_FULL = 0
    LOAD_EMPTY = 1
    RECOVER_ONCE = 2


class Phase(str, enum.Enum):
    """ConveyorStatus.transfer_phase."""

    IDLE = "IDLE"
    UNLOADING = "UNLOADING"
    FULL_RECEIVED = "FULL_RECEIVED"
    LOADING_EMPTY = "LOADING_EMPTY"
    EMPTY_LOCKED = "EMPTY_LOCKED"
    FAULT = "FAULT"


class Step(str, enum.Enum):
    """서버 내부 세부 단계 (ControlConveyor Feedback.current_phase)."""

    IDLE = "IDLE"
    UNLOCK = "UNLOCK"
    OUT_TO_PIVOT = "OUT_TO_PIVOT"
    PIVOT_TO_A = "PIVOT_TO_A"
    OUT_TO_A = "OUT_TO_A"
    VERIFY_FULL = "VERIFY_FULL"
    PIVOT_TO_B = "PIVOT_TO_B"
    IN_TO_PIVOT = "IN_TO_PIVOT"
    PIVOT_TO_STEM = "PIVOT_TO_STEM"
    IN_TO_ROBOT = "IN_TO_ROBOT"
    SEATING = "SEATING"
    VERIFY_LOCK = "VERIFY_LOCK"
    RECOVER = "RECOVER"
    REFILL = "REFILL"


UNLOAD_STEPS = [Step.UNLOCK, Step.OUT_TO_PIVOT, Step.PIVOT_TO_A, Step.OUT_TO_A, Step.VERIFY_FULL]
LOAD_STEPS = [Step.PIVOT_TO_B, Step.IN_TO_PIVOT, Step.PIVOT_TO_STEM, Step.IN_TO_ROBOT, Step.SEATING, Step.VERIFY_LOCK]
# 복구(역회전) 뒤 다시 시작할 단계. 확인 단계에서 실패했으면 그 앞의 이송 단계부터 다시 한다
RESUME_STEP = {Step.VERIFY_FULL: Step.OUT_TO_A, Step.SEATING: Step.IN_TO_ROBOT, Step.VERIFY_LOCK: Step.IN_TO_ROBOT,
               Step.UNLOCK: Step.OUT_TO_PIVOT}


@dataclass
class ConveyorStatus:
    """ConveyorStatus.msg (meta 제외)."""

    robot_id: str = ""
    station_id: str = ""
    stopped: bool = True
    transfer_in_progress: bool = False
    jam_detected: bool = False
    full_crate_on_robot: bool = False
    full_crate_received_at_station: bool = False
    empty_crate_on_robot: bool = False
    crate_locked: bool = False
    sensed_crate_id: str = ""
    transfer_phase: str = Phase.IDLE.value


@dataclass
class Result:
    """ControlConveyor.action Result."""

    success: bool
    error_code: str
    final_status: ConveyorStatus


@dataclass
class Command:
    """이번 스텝의 구동 명령 + 상태."""

    belts: dict  # 벨트 이름 → 속도 [m/s]
    pivot_yaw_deg: float  # 피벗 목표 각도
    lock: bool  # 로봇 위 상자 잠금
    lock_id: str | None  # 잠글 상자 id (lock 이 False 면 None)
    step: Step
    status: ConveyorStatus
    result: Result | None = None  # 실행 중이면 None


# ============================================================
# 2. 인계 제어 (ControlConveyor 서버 로직)
# ============================================================
@dataclass
class ExchangeController:
    layout: YStationLayout
    on_robot: str | None = None  # 로봇 위 상자 id (처음엔 찬 상자)
    a_stored: list = field(default_factory=list)  # 가지 A 에 쌓인 찬 상자 id (0 = 맨 끝)
    b_queue: list = field(default_factory=list)  # 가지 B 의 빈 상자 id (0 = 공급 대기)
    robot_id: str = "robot_a"
    station_id: str = "station_1"
    docked: bool = True  # 도킹 완료 인터록 (docking_controller 가 준다. 단독 실행에서는 True)

    def __post_init__(self):
        self.phase = Phase.IDLE
        self.step_name = Step.IDLE
        self.locked = self.on_robot is not None
        self.lock_id = self.on_robot  # 잠겨 있는 상자
        self.result: Result | None = None
        self.error: str | None = None
        self.full_ids: set = set()  # 찬 상자로 선언된 id (UNLOAD_FULL 의 crate_id)
        self._op: Op | None = None
        self._crate: str | None = None  # 지금 옮기는 상자
        self._cmd_id = ""
        self._done_cmds: dict = {}  # command_id → Result (같은 명령 재실행 방지)
        self._t = 0.0  # 현재 단계에서 지난 시간
        self._t_goal = 0.0
        self._timeout = self.layout.cfg.goal_timeout_s
        self._pivot_target = 0.0
        self._pivot_actual = 0.0
        self._turning = False
        self._still_t = 0.0  # 벨트·피벗 명령이 0 인 채로 지난 시간
        self._stopped = True
        self._prev_poses: dict = {}
        self._last_belts: dict = {}
        self._fault = None  # (op, phase, step, belts): 복구 때 이어서 할 것
        self._recover_used = 0
        self._refill = False
        self._jam = False

    # ----- Goal -----
    @property
    def active(self) -> bool:
        return self._op is not None

    @property
    def busy(self) -> bool:
        return self.active or self._refill

    def send_goal(self, operation, crate_id: str, command_id: str = "", timeout_sec: float | None = None) -> bool:
        """ControlConveyor Goal. 받아들이면 True (완료가 아니다). 거절하면 False 이고 result 에 이유가 있다."""
        L = self.layout
        if command_id and command_id in self._done_cmds:  # 이미 끝낸 인계 명령은 다시 실행하지 않는다
            self.result = self._done_cmds[command_id]
            return True
        if self.busy:
            return self._reject("GOAL_REJECTED")
        op = Op(operation)
        if op is Op.UNLOAD_FULL:
            if self.phase not in (Phase.IDLE, Phase.EMPTY_LOCKED):
                return self._reject("GOAL_REJECTED")
            if not self.docked:
                return self._reject("DOCKING_UNSAFE")
            if not self.locked:
                return self._reject("CRATE_LOCK_FAILED")  # 인계 전 찬 상자는 고정돼 있어야 한다
            if crate_id != self.on_robot:
                return self._reject("GOAL_REJECTED")
            if not self.b_queue:
                return self._reject("EMPTY_CRATE_NONE")  # 빈 상자가 없으면 찬 상자를 먼저 배출하지 않는다 (LE9)
            if len(self.a_stored) >= L.a_capacity:
                return self._reject("WAIT_STATION")
            self.full_ids.add(crate_id)
            self.phase = Phase.UNLOADING
            self._go(Step.UNLOCK)
        elif op is Op.LOAD_EMPTY:
            if self.phase is not Phase.FULL_RECEIVED:  # 앞 단계(찬 상자 수신 확인) 완료가 조건
                return self._reject("GOAL_REJECTED")
            if not self.b_queue:
                return self._reject("EMPTY_CRATE_NONE")
            if crate_id != self.b_queue[0]:  # 예약된 빈 상자 ID
                return self._reject("GOAL_REJECTED")
            self.phase = Phase.LOADING_EMPTY
            self._go(Step.PIVOT_TO_B)
        else:  # RECOVER_ONCE: 안전 조건과 최대 1회 사용 이력
            if not (L.cfg.recover_enabled and self._recover_used < 1 and self.phase is Phase.FAULT and self._fault):
                return self._reject("GOAL_REJECTED")
            self._recover_used += 1
            crate_id = self._crate
            self._go(Step.RECOVER)
        self._op, self._crate, self._cmd_id = op, crate_id, command_id
        self.result, self.error, self._jam = None, None, False
        self._t_goal = 0.0
        self._timeout = timeout_sec if timeout_sec else L.cfg.goal_timeout_s
        return True

    # ----- 주기 실행 -----
    def step(self, poses: dict, dt: float, pivot_yaw_deg: float = 0.0) -> Command:
        """poses: 상자 id → (x, y, yaw_deg) 교환대 좌표계. pivot_yaw_deg: 피벗 실제 각도. 반환: 이번 스텝의 명령."""
        c = self.layout.cfg
        self._pivot_actual = float(pivot_yaw_deg)
        self._update_stopped(poses, dt)
        belts: dict = {}
        if self.active:
            self._t += dt
            self._t_goal += dt
            if self._t > c.step_timeout_s or self._t_goal > self._timeout:
                self._fail("CONVEYOR_JAM")
            else:
                belts = self._run_step(poses)
        elif self._refill:
            belts = self._run_refill(poses)
        if not self.active and not self._refill:
            self.step_name = Step.IDLE
        if abs(self._pivot_actual - self._pivot_target) > c.pivot_tol_deg:
            belts = {}  # 인터록: 피벗이 도는 동안 모든 벨트 정지
        self._last_belts = belts
        return Command(belts, self._pivot_target, self.locked, self.lock_id, self.step_name, self.status(poses), self.result)

    def _run_step(self, poses: dict) -> dict:
        L, c = self.layout, self.layout.cfg
        v = c.belt_speed
        s = self.step_name
        pose = poses[self._crate]
        ang_a, ang_b = L.branch_yaw_deg("A"), L.branch_yaw_deg("B")

        if s is Step.UNLOCK:  # 찬 상자 배출 준비: 가이드(피벗 0°) 확인 후 잠금 해제
            self._pivot_target = 0.0
            if self._pivot_at(0.0):
                self.locked, self.lock_id = False, None
                if self._t >= c.unlock_dwell_s:
                    self._go(Step.OUT_TO_PIVOT)
        elif s is Step.OUT_TO_PIVOT:  # 로봇 OUT / 스테이션 IN
            if pose[0] >= L.P[0]:
                self._go(Step.PIVOT_TO_A)
            else:
                return {"deck": v, "stem": v, "pivot": v}
        elif s is Step.PIVOT_TO_A:
            if self._turn(ang_a, pose, poses):
                self._go(Step.OUT_TO_A)
        elif s is Step.OUT_TO_A:
            if L.path_s("A", pose) >= L.a_park_s(len(self.a_stored)) - 0.003:
                self._go(Step.VERIFY_FULL)
            else:
                return {"pivot": v, "a_out": v}
        elif s is Step.VERIFY_FULL:  # 정지 / 정지: 로봇 측 부재 + 스테이션 측 수신 + 상자 ID
            if self._t >= c.verify_dwell_s and self._stopped:
                ps, lat = L.path_coords("A", pose)
                received = abs(ps - L.a_park_s(len(self.a_stored))) <= c.park_tol and abs(lat) <= c.lane_width / 2
                if received and self._robot_crate(poses) is None:
                    self.a_stored.append(self._crate)
                    self.on_robot = None
                    self.phase = Phase.FULL_RECEIVED
                    self._finish()
                else:
                    self._fail("CONVEYOR_JAM")
        elif s is Step.PIVOT_TO_B:
            if self._turn(ang_b, None, poses):
                self._go(Step.IN_TO_PIVOT)
        elif s is Step.IN_TO_PIVOT:  # 스테이션 OUT (가지 B → 피벗)
            if L.path_s("B", pose) <= 0.0:
                self._go(Step.PIVOT_TO_STEM)
            else:
                return {"b_feed": -v, "pivot": -v}
        elif s is Step.PIVOT_TO_STEM:
            if self._turn(0.0, pose, poses):
                self._go(Step.IN_TO_ROBOT)
        elif s is Step.IN_TO_ROBOT:  # 로봇 IN / 스테이션 OUT
            if pose[0] <= L.rest_x + c.seat_tol_xy:
                self._go(Step.SEATING)
            else:
                return {"pivot": -v, "stem": -v, "deck": -v}
        elif s is Step.SEATING:  # 스토퍼에 밀어붙인 뒤 정위치 확인 → 잠금
            if self._t < c.seat_dwell_s:
                return {"deck": -v}
            if self._seated(pose):
                self.locked, self.lock_id = True, self._crate
                self._go(Step.VERIFY_LOCK)
            else:
                self._fail("CRATE_LOCK_FAILED")
        elif s is Step.VERIFY_LOCK:  # 고정·종료: 빈 상자 존재, 잠금, 벨트 정지 (LE20)
            if self._t >= c.verify_dwell_s and self._stopped:
                if self.locked and self._seated(pose) and self._robot_crate(poses) == self._crate:
                    self.b_queue.pop(0)
                    self.on_robot = self._crate
                    self.phase = Phase.EMPTY_LOCKED
                    self._refill = bool(self.b_queue)
                    self._finish()
                else:
                    self._fail("CRATE_LOCK_FAILED")
        elif s is Step.RECOVER:  # 벨트 정지 후 제한 역회전 → 멈춘 단계부터 다시 (LE19)
            op, phase, step, fbelts = self._fault
            if self._t < c.stop_settle_s:
                return {}
            if self._t < c.stop_settle_s + c.recover_reverse_s:
                return {n: -sp for n, sp in fbelts.items()}
            if self._stopped:
                self._op, self.phase, self._fault = op, phase, None
                self._go(RESUME_STEP.get(step, step))
        return {}

    def _run_refill(self, poses: dict) -> dict:
        """다음 빈 상자를 공급 대기 위치로. 가지 B 안에서만 움직이므로 로봇은 기다리지 않고 떠나도 된다."""
        L, v = self.layout, self.layout.cfg.belt_speed
        self.step_name = Step.REFILL
        if not self.b_queue or L.path_s("B", poses[self.b_queue[0]]) <= L.s_feed + 0.003:
            self._refill = False
            return {}
        return {"b_store": -v, "b_feed": -v}

    # ----- 판정 -----
    def _pivot_at(self, target: float) -> bool:
        return abs(self._pivot_actual - target) <= self.layout.cfg.pivot_tol_deg

    def _turn(self, target: float, carried, poses: dict) -> bool:
        """피벗을 target 으로. 벨트가 멈춘 뒤에만 돌리고, 싣고 돌 상자는 가운데, 아니면 피벗이 비어 있어야 한다."""
        L, c = self.layout, self.layout.cfg
        if not self._turning:
            if not self._stopped:
                return False
            near = [cid for cid, p in poses.items() if np.hypot(p[0] - L.P[0], p[1] - L.P[1]) < L.table_r]
            if carried is not None:
                ok = near == [self._crate] and np.hypot(carried[0] - L.P[0], carried[1] - L.P[1]) <= c.center_tol
            else:
                ok = not near
            if not ok:
                self._fail("CONVEYOR_JAM")
                return False
            self._turning, self._pivot_target = True, float(target)
        if self._pivot_at(target) and self._stopped:
            self._turning = False
            return True
        return False

    def _seated(self, pose) -> bool:
        L, c = self.layout, self.layout.cfg
        return abs(pose[0] - L.rest_x) <= c.seat_tol_xy and abs(pose[1]) <= c.seat_tol_xy and abs(pose[2]) <= c.seat_tol_yaw_deg

    def _robot_crate(self, poses: dict):
        """로봇 위에 온전히 올라와 있는 상자 id (인계 경계 x = 0 에 걸친 상자는 세지 않는다)."""
        half = self.layout.cfg.crate[0] / 2
        for cid, p in poses.items():
            if p[0] + half <= 0.0 and abs(p[1]) <= self.layout.cfg.lane_width / 2:
                return cid
        return None

    def _straddling(self, poses: dict) -> bool:
        half = self.layout.cfg.crate[0] / 2
        return any(p[0] - half < 0.0 < p[0] + half and abs(p[1]) <= self.layout.cfg.lane_width for p in poses.values())

    def _update_stopped(self, poses: dict, dt: float):
        """'정지' = 벨트·피벗 명령이 0 인 채로 stop_settle_s 가 지났고, 상자도 실제로 멈췄다."""
        c = self.layout.cfg
        moving_cmd = any(self._last_belts.values()) or not self._pivot_at(self._pivot_target)
        self._still_t = 0.0 if moving_cmd else self._still_t + dt
        speed = 0.0
        for cid, p in poses.items():
            q = self._prev_poses.get(cid)
            if q is not None and dt > 0:
                speed = max(speed, float(np.hypot(p[0] - q[0], p[1] - q[1])) / dt)
        self._prev_poses = dict(poses)
        self._stopped = self._still_t >= c.stop_settle_s and speed < c.stop_speed

    def status(self, poses: dict) -> ConveyorStatus:
        on = self._robot_crate(poses)
        return ConveyorStatus(
            robot_id=self.robot_id,
            station_id=self.station_id,
            stopped=self._stopped,
            transfer_in_progress=self.active or self._straddling(poses),
            jam_detected=self._jam,
            full_crate_on_robot=on is not None and on in self.full_ids,
            full_crate_received_at_station=self.phase in (Phase.FULL_RECEIVED, Phase.LOADING_EMPTY, Phase.EMPTY_LOCKED)
            and bool(self.a_stored),
            empty_crate_on_robot=on is not None and on not in self.full_ids,
            crate_locked=self.locked,
            sensed_crate_id=on or "",
            transfer_phase=self.phase.value,
        )

    # ----- 내부 -----
    def _go(self, s: Step):
        self.step_name, self._t, self._turning = s, 0.0, False

    def _end(self, success: bool, code: str):
        self._op = None
        self.result = Result(success, code, self.status(self._prev_poses))
        if success and self._cmd_id:
            self._done_cmds[self._cmd_id] = self.result

    def _finish(self):
        self._end(True, "")

    def _fail(self, code: str):
        """양측 벨트 정지, 피벗 정지, 잠금은 그대로 (부분 인계 상태 보존). 주행 허가는 상위가 막는다."""
        self.error = code
        op = self._op if self._op is not Op.RECOVER_ONCE else (self._fault or (None,))[0]
        if self.step_name is not Step.RECOVER:
            self._fault = (op, self.phase, self.step_name, dict(self._last_belts))
        self.phase = Phase.FAULT
        self._jam = code == "CONVEYOR_JAM"
        self._pivot_target = self._pivot_actual
        self._turning = False
        self._end(False, code)

    def _reject(self, code: str) -> bool:
        self.error = code
        self.result = Result(False, code, self.status(self._prev_poses))
        return False


# ============================================================
# 3. 상위 조정 (transport_controller 의 LE16: UNLOAD_FULL 완료 확인 → LOAD_EMPTY)
# ============================================================
@dataclass
class TransferCoordinator:
    ctrl: ExchangeController
    mission_id: str = "mission"

    def __post_init__(self):
        self.done = False
        self.ok = False
        self.error: str | None = None
        self._stage = 0

    def start(self, full_id: str) -> bool:
        self.done, self.ok, self.error, self._stage = False, False, None, 1
        if not self.ctrl.send_goal(Op.UNLOAD_FULL, full_id, f"{self.mission_id}/unload"):
            return self._stop(False)
        return True

    def update(self):
        """ctrl.step() 뒤에 매 스텝 부른다."""
        c = self.ctrl
        if self.done or c.active:
            return
        if c.result is not None and not c.result.success:
            self._stop(False)
        elif self._stage == 1:  # 찬 상자 수신 확인이 끝난 뒤에만 빈 상자를 요청한다
            st = c.result.final_status
            if c.phase is Phase.FULL_RECEIVED and st.full_crate_received_at_station and not st.full_crate_on_robot:
                self._stage = 2
                if not c.send_goal(Op.LOAD_EMPTY, c.b_queue[0], f"{self.mission_id}/load"):
                    self._stop(False)
            else:
                self._stop(False)
        elif self._stage == 2 and not c.busy:  # REFILL 까지 끝나면 다음 교환을 받을 수 있다
            st = c.result.final_status
            self._stop(c.phase is Phase.EMPTY_LOCKED and st.empty_crate_on_robot and st.crate_locked)

    def _stop(self, ok: bool) -> bool:
        self.done, self.ok = True, ok
        self.error = None if ok else (self.ctrl.error or "TRANSFER_INCOMPLETE")
        return ok


# ============================================================
# 4. 운동학 시뮬레이터 (형상·순서 검증용)
# ============================================================
@dataclass
class BeltFieldSim:
    layout: YStationLayout
    crates: dict = field(default_factory=dict)  # id → np.array([x, y, yaw_rad])
    pivot_yaw_deg: float = 0.0  # 피벗 실제 각도
    n_sample: int = 5

    def __post_init__(self):
        cx, cy, _ = self.layout.cfg.crate
        g = np.linspace(-0.5, 0.5, self.n_sample) * 0.98
        self._offsets = np.array([[a * cx, b * cy] for a in g for b in g])
        self._order = ["pivot", "deck", "stem", "a_out", "b_feed", "b_store"]  # 겹치면 앞쪽 벨트가 우선
        self.pivot_rate = 0.0  # [rad/s] 이번 스텝의 피벗 각속도

    def poses(self) -> dict:
        return {k: (float(p[0]), float(p[1]), float(np.rad2deg(p[2]))) for k, p in self.crates.items()}

    def crate_twist(self, state, belt_cmd: dict) -> np.ndarray:
        """상자 (vx, vy, yaw 속도). 발자국 표본점마다 그 아래 벨트의 속도를 구해 평균. 피벗 위의 점은 피벗과 같이 돈다."""
        L = self.layout
        a = state[2]
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        pts = np.asarray(state[:2], float) + self._offsets @ R.T
        vel = np.zeros_like(pts)
        omg = np.zeros(len(pts))
        taken = np.zeros(len(pts), bool)
        for name in self._order:
            belt = L.pivot_belt(self.pivot_yaw_deg) if name == "pivot" else L.belts[name]
            m = belt.contains(pts) & ~taken
            if m.any():
                vel[m] = belt_cmd.get(name, 0.0) * belt.axis
                if name == "pivot" and self.pivot_rate:
                    d = pts[m] - L.P
                    vel[m] += self.pivot_rate * np.stack([-d[:, 1], d[:, 0]], axis=1)
                    omg[m] = self.pivot_rate
            taken |= m
        return np.array([*vel.mean(axis=0), omg.mean()])

    def step(self, belt_cmd: dict, dt: float, pivot_target_deg: float = 0.0, locked_id=None):
        L, c = self.layout, self.layout.cfg
        d_yaw = float(np.clip(pivot_target_deg - self.pivot_yaw_deg, -c.pivot_rate_deg_s * dt, c.pivot_rate_deg_s * dt))
        self.pivot_rate = np.deg2rad(d_yaw) / dt
        for cid, p in self.crates.items():
            if cid == locked_id:
                continue
            p += self.crate_twist(p, belt_cmd) * dt
            if p[0] < 0 and abs(p[1]) < c.lane_width:  # 로봇 덱: 스토퍼
                p[0] = max(p[0], L.rest_x)
            if p[0] < L.stem_x1:  # 줄기·덱: 양쪽 가이드가 상자를 벨트 방향으로 바로잡는다 (단순 근사)
                p[2] -= p[2] * min(1.0, 5.0 * dt)
        self.pivot_yaw_deg += d_yaw
        # 가지 A: 끝 막이와 먼저 온 상자에 막힘 (끝에서부터 차례로)
        coords = {cid: L.path_coords("A", p) for cid, p in self.crates.items()}
        in_a = sorted((cid for cid, (s, lat) in coords.items() if s > L.s_b0 and abs(lat) < c.lane_width / 2), key=lambda cid: -coords[cid][0])
        for k, cid in enumerate(in_a):
            s, lat = coords[cid]
            if s > L.a_park_s(k):
                self.crates[cid][:2] = L.path_point("A", L.a_park_s(k), lat)


_MISSION_SEQ = itertools.count()


def control_dt(physics_dt: float, rendering_dt: float, render: bool) -> float:
    """Isaac 의 world.step 한 번에 물리가 실제로 나아가는 시간 [s].

    render=False 면 물리 한 칸, render=True 면 렌더 주기만큼(물리 여러 칸) 나아간다. 제어기·피벗·시계에 이 값을 써야
    GUI 와 headless 의 타이밍이 같아진다.
    """
    if not render:
        return float(physics_dt)
    return float(physics_dt) * max(1, int(round(rendering_dt / physics_dt)))


def run_exchange(layout: YStationLayout, ctrl: ExchangeController, sim: BeltFieldSim, full_id, dt: float = 0.01,
                 max_s: float = 120.0, on_step=None, sensor=None, mission_id: str | None = None) -> dict:
    """교환 1회(UNLOAD_FULL → LOAD_EMPTY → REFILL)를 끝까지 돌린다.

    sensor(poses) → poses 로 센서 값을 바꿔 넣을 수 있다 (고장 주입).
    반환: 성공 여부, 걸린 시간, 단계·phase 이력, 통로 이탈, 방향 어긋남, 인터록 위반(피벗이 도는데 벨트가 돈 스텝 수).
    """
    coord = TransferCoordinator(ctrl, mission_id or f"mission_{next(_MISSION_SEQ)}")
    out = {"ok": False, "error": None, "time_s": 0.0, "steps": [], "phases": [ctrl.phase.value], "max_outside": 0,
           "max_misalign_deg": 0.0, "interlock_violations": 0}
    if not coord.start(full_id):
        out["error"] = coord.error
        return out
    t = 0.0
    while t < max_s and not coord.done:
        poses = sim.poses()
        cmd = ctrl.step(sensor(poses) if sensor else poses, dt, sim.pivot_yaw_deg)
        if cmd.step is not Step.IDLE and (not out["steps"] or out["steps"][-1] != cmd.step.value):
            out["steps"].append(cmd.step.value)
        if out["phases"][-1] != ctrl.phase.value:
            out["phases"].append(ctrl.phase.value)
        coord.update()
        sim.step(cmd.belts, dt, cmd.pivot_yaw_deg, locked_id=cmd.lock_id)
        if sim.pivot_rate and any(cmd.belts.values()):
            out["interlock_violations"] += 1
        for p in sim.crates.values():
            yaw = float(np.rad2deg(p[2]))
            out["max_outside"] = max(out["max_outside"], int((~layout.inside_corridor(layout.crate_corners(p, yaw))).sum()))
            out["max_misalign_deg"] = max(out["max_misalign_deg"], belt_misalign_deg(layout, p, sim.pivot_yaw_deg))
        if on_step:
            on_step(t, cmd, sim)
        t += dt
    out.update(ok=coord.ok, error=coord.error if coord.done else "TIMEOUT", time_s=t)
    return out


def belt_misalign_deg(layout: YStationLayout, state, pivot_yaw_deg: float = 0.0) -> float:
    """상자 방향과 그 위치의 벨트 방향 차이 [deg]. 피벗 위는 피벗 각도, 줄기·덱은 0, 가지는 ±각도."""
    yaw = float(np.rad2deg(state[2]))
    if np.linalg.norm(np.asarray(state[:2]) - layout.P) < layout.cfg.pivot_len / 2:
        return abs(yaw - pivot_yaw_deg)
    if state[0] <= layout.P[0]:
        return abs(yaw)
    return min(abs(yaw - layout.branch_yaw_deg(b)) for b in "AB")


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
