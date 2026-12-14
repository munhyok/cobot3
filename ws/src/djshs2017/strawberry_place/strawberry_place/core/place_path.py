"""놓기 경로 계획 (numpy만 사용). 2026-12-12: 손목 카메라 촬영 자세와 "조금만 벌려 놓기"를 넣어 두 단계로 나눔.

    plan_approach(arm, t_arm_crate, q_start, ...)             → ApproachPlan : 자른 뒤 자세 → 촬영 자세
    plan_place(arm, t_arm_crate, xy, grasp_height, q_start, ...) → PlacePlan : 촬영 자세 → 놓기 → 올라오기

구역은 촬영 자세에서 잰 뒤에 정해지므로, 촬영 자세까지(1단계)와 그 뒤(2단계)를 따로 계획한다.

1단계 구간
    RETREAT       손끝 반대 방향으로 retreat 만큼 직선 후퇴 (줄기·잎에서 빼기)
    TO_SHOOT      촬영 자세로 관절 이동 (손목 카메라가 상자 바닥 중심을 비스듬히 내려다보는 자세)
    SHOOT_SETTLE  shoot_settle 초 기다림 (흔들림 가라앉기). 이 뒤에 측정(5프레임 묶음)을 한다
2단계 구간
    TRANSFER      구역 위 대기 자세로 관절 이동 (속도 비율 joint_speed_scale, 가속 제한)
    SETTLE        settle 초 기다림 (딸기 흔들림 가라앉기 + 이때 상자 자세 다시 확인)
    DESCEND_FAST  놓는 높이 + slow_zone 까지 직선 하강
    DESCEND_SLOW  마지막 slow_zone 은 천천히 (줄기를 쥐고 있어 딸기가 먼저 닿아 눕는다)
    RELEASE       손가락을 놓는 각도(약 10° 벌림)까지만 연다 + release_wait
    ASCEND        벌린 채 대기 높이로 직선 상승
    OPEN_FULL     상자 위에서 완전히 연다 (다음 수확 준비)

높이는 모두 "파지 위치(패드 중심)의 상자 바닥 기준 높이"다 (팔 설정의 TCP = 파지 위치).
    대기 z_hover = 상자 깊이 + 매달린 딸기 길이(berry_bottom) + hover_clearance
    놓기 z_rel   = 예약 응답의 grasp_height = 구역 최고 높이 + max(30 mm, 니퍼 팁 32 mm + 여유 10 mm)

2026-12-13 기울여 놓기 (상자를 세로로 실어 먼 열이 수직 자세로 닿지 않을 때)
    손끝을 팔에서 먼 쪽으로, 손가락 축 둘레로만 기울인다. 대기 자세에서 놓을 때까지 기울기는 그대로, 하강은 수직.
    파지점은 berry_bottom × berry_follow × sin(기울기) 만큼 팔 쪽으로 당긴다 (딸기 끝이 먼 벽 쪽으로 치우치는 것 보정).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Sequence

import numpy as np

from .arm_kinematics import ArmModel, ik_path, interpolate_line, solve_ik
from .collision_world import CollisionWorld, plant_box
from .error_codes import ARM_IK_FAILED, PATH_BLOCKED
from .reachability import (BERRY_FOLLOW, TILT_OPTIONS, ShootParams, camera_height, default_seeds, shoot_grasp_poses,
                           tilt_direction, tool_tilt_pose)

RETREAT, TO_SHOOT, SHOOT_SETTLE = "RETREAT", "TO_SHOOT", "SHOOT_SETTLE"
SHOOT_TURN = "SHOOT_TURN"  # 촬영 자세로 바로 가면 식물 쪽으로 부풀 때: 1번 관절만 먼저 돌리는 구간 (TO_SHOOT 앞)
TRANSFER, SETTLE = "TRANSFER", "SETTLE"
DESCEND_FAST, DESCEND_SLOW, RELEASE, ASCEND, OPEN_FULL = "DESCEND_FAST", "DESCEND_SLOW", "RELEASE", "ASCEND", "OPEN_FULL"
LINEAR, JOINT, WAIT, GRIPPER = "linear", "joint", "wait", "gripper"
GRIP_RELEASE, GRIP_OPEN = "release", "open"  # 그리퍼 명령: 놓는 각도까지만 / 완전 개방


class PlanError(Exception):
    def __init__(self, code: str, message: str) -> None:
        super().__init__(f"{code}: {message}")
        self.code, self.message = code, message


@dataclass(frozen=True)
class PlaceParams:
    crate_depth: float = 0.077  # 림 윗면 높이 (strawberry_crate/config/crate_type.yaml과 같은 값)
    berry_bottom: float = 0.065  # 파지 위치 아래로 매달린 딸기 끝까지 (꼭지까지 15~20 + 딸기 길이 30~45 mm)
    hover_clearance: float = 0.030  # 대기 높이에서 딸기 끝과 상자 윗면 사이
    retreat: float = 0.120
    retreat_speed: float = 0.10  # m/s
    plant_clearance: float | None = 0.050  # 자른 점에서 이만큼 물러난 면 너머는 금지 (후퇴 뒤 이동에 적용). None = 검사 안 함
    descend_speed: float = 0.15
    slow_speed: float = 0.03
    slow_zone: float = 0.060  # 딸기가 닿기 시작하는 높이부터 천천히 (매달린 길이만큼)
    ascend_speed: float = 0.15
    shoot_settle: float = 0.3  # s
    settle: float = 0.5
    release_wait: float = 0.3
    open_wait: float = 0.2
    joint_speed_scale: float = 0.30  # 관절 최대 속도 대비
    tcp_accel: float = 0.5  # m/s² (딸기 흔들림 제한)
    line_step: float = 0.01  # 직선 구간 IK 간격
    joint_step: float = math.radians(3.0)  # 관절 이동 충돌 검사 간격
    release_finger_joint: float = 0.99  # 놓는 각도 (rad). strawberry_crate/config/gripper_rg2.yaml과 같은 값
    yaw_options: tuple[float, ...] = (0.0, math.pi)
    tilt_options: tuple[float, ...] = TILT_OPTIONS  # 시도할 기울기 (rad, 작은 각부터). (0.0,)이면 수직만
    berry_follow: float = BERRY_FOLLOW  # 기울였을 때 딸기가 공구 축을 따라가는 비율 0 ~ 1 (⚠ 가정값. 0 = 보정 없음)

    def __post_init__(self) -> None:
        for name, value in vars(self).items():
            if name not in ("yaw_options", "tilt_options", "berry_follow") and value is not None and not value > 0:
                raise ValueError(f"{name}는 양수: {value}")
        if not self.yaw_options or not self.tilt_options or any(not 0 <= t < math.pi / 2 for t in self.tilt_options):
            raise ValueError("yaw_options, tilt_options는 하나 이상이고 기울기는 0 이상 90° 미만")
        if not 0 <= self.berry_follow <= 1:
            raise ValueError(f"berry_follow는 0 ~ 1: {self.berry_follow}")

    @property
    def tilt_shift(self) -> float:
        """기울였을 때 파지점을 팔 쪽으로 당기는 기준 길이 (× sin 기울기) — 딸기 끝이 구역 중심 쪽에 오도록."""
        return self.berry_bottom * self.berry_follow

    @property
    def z_hover(self) -> float:
        return self.crate_depth + self.berry_bottom + self.hover_clearance


@dataclass(frozen=True)
class Segment:
    name: str
    kind: str  # linear / joint / wait / gripper
    q_path: tuple[np.ndarray, ...] = ()  # 끝 관절각까지의 경유 관절각 (시작점 제외)
    duration: float = 0.0  # s
    tcp_speed: float = 0.0  # linear 구간 속도 (m/s)
    gripper: str = ""  # gripper 구간: GRIP_RELEASE / GRIP_OPEN
    finger_joint: float | None = None  # GRIP_RELEASE일 때 목표 각도 (rad)

    @property
    def q_end(self) -> np.ndarray | None:
        return self.q_path[-1] if self.q_path else None


@dataclass(frozen=True)
class ApproachPlan:
    segments: tuple[Segment, ...]
    q_shoot: np.ndarray
    t_crate_cam: np.ndarray  # 계획한 촬영 자세의 카메라 (상자 기준). 실제 측정은 FK로 구한 자세를 쓴다
    info: dict = field(default_factory=dict)

    def segment(self, name: str) -> Segment:
        return next(s for s in self.segments if s.name == name)

    @property
    def duration(self) -> float:
        return sum(s.duration for s in self.segments)


@dataclass(frozen=True)
class PlacePlan:
    segments: tuple[Segment, ...]
    yaw: float
    z_hover: float
    z_release: float
    info: dict = field(default_factory=dict)
    tilt: float = 0.0  # 손끝을 팔에서 먼 쪽으로 기울인 각 (rad). 0 = 수직

    def segment(self, name: str) -> Segment:
        return next(s for s in self.segments if s.name == name)

    @property
    def duration(self) -> float:
        return sum(s.duration for s in self.segments)


def _line_time(distance: float, speed: float, accel: float) -> float:
    """사다리꼴 속도 (가속 accel, 최고 speed)로 distance를 가는 시간."""
    if distance <= 0:
        return 0.0
    if distance < speed * speed / accel:
        return 2.0 * math.sqrt(distance / accel)
    return distance / speed + speed / accel


def _joint_path(q0: np.ndarray, q1: np.ndarray, step: float) -> tuple[np.ndarray, ...]:
    n = max(1, int(math.ceil(float(np.max(np.abs(q1 - q0))) / step)))
    return tuple(q0 + (q1 - q0) * (k / n) for k in range(1, n + 1))


def _joint_move(arm: ArmModel, name: str, q0: np.ndarray, q1: np.ndarray, p: PlaceParams) -> Segment:
    """관절 이동: 관절 속도 제한과 TCP 가속 제한 중 느린 쪽으로 시간을 잡는다."""
    dq = np.abs(q1 - q0)
    t_joint = float(np.max(dq / (p.joint_speed_scale * arm.velocity)))
    tcp_dist = float(np.linalg.norm(arm.fk(q1)[:3, 3] - arm.fk(q0)[:3, 3]))
    t_accel = 2.0 * math.sqrt(tcp_dist / p.tcp_accel)
    return Segment(name, JOINT, _joint_path(q0, q1, p.joint_step), max(t_joint, t_accel, 0.5))


def _linear(arm: ArmModel, name: str, start_pose: np.ndarray, q_start: np.ndarray, end_position: np.ndarray,
            speed: float, p: PlaceParams) -> Segment:
    poses = interpolate_line(start_pose, end_position, p.line_step)
    path = ik_path(arm, poses, q_start)
    if path is None:
        raise PlanError(ARM_IK_FAILED, f"{name}: 직선 경로 IK 실패")
    dist = float(np.linalg.norm(np.asarray(end_position) - start_pose[:3, 3]))
    return Segment(name, LINEAR, tuple(path), _line_time(dist, speed, p.tcp_accel), speed)


def _require_free(world: CollisionWorld | None, seg: Segment, with_berry: bool,
                  tool_margin: float | None = None, released: bool = False) -> None:
    if world is None:
        return
    ok, hits = world.path_free(seg.q_path, with_berry, tool_margin, released)
    if not ok:
        h = max(hits, key=lambda v: v.penetration)
        raise PlanError(PATH_BLOCKED, f"{seg.name}: {h.part} ↔ {h.box} ({h.penetration * 1000:.0f} mm)")


def plan_approach(arm: ArmModel, t_arm_crate: np.ndarray, q_start: Sequence[float],
                  shoot: ShootParams | None = None, params: PlaceParams | None = None,
                  world: CollisionWorld | None = None) -> ApproachPlan:
    """q_start: 자른 직후 관절각 (딸기를 쥔 상태). 촬영 자세 후보 중 닿고 부딪히지 않는 첫 번째를 쓴다."""
    p = params or PlaceParams()
    shoot = shoot or ShootParams()
    q0 = np.asarray(q_start, dtype=float)
    start = arm.fk(q0)
    seg_retreat = _linear(arm, RETREAT, start, q0, start[:3, 3] - p.retreat * start[:3, 2], p.retreat_speed, p)
    _require_free(world, seg_retreat, with_berry=True)
    q_ret = seg_retreat.q_end
    # 후퇴 뒤 이동은 식물 쪽 금지 영역도 피한다 (상자 충돌 세계가 없어도 이 검사는 한다).
    # 딸기 구는 빼고 본다: 공구 모델의 딸기는 손끝 방향으로 매달린 것(놓을 때 자세)이라, 손이 수평인 이 구간에서는
    # 실제(아래로 늘어짐)와 달리 식물 쪽으로 65 mm 튀어나온 것으로 계산된다.
    plants: CollisionWorld | None = None
    # 손끝이 옆을 볼 때(수평에서 45° 안)만 건다: 놓다가 취소돼 상자 위에서 다시 시작하는 경우에는 자른 자세가 아니다.
    if p.plant_clearance is not None and abs(float(start[2, 2])) < 0.7:
        plant = [plant_box(start, p.plant_clearance)]
        # 여유는 plant_clearance 하나로만 둔다 (충돌 세계의 margin을 또 더하면 이중으로 물러난다)
        plants = CollisionWorld(arm, plant, world.tool if world is not None else None, margin=0.0)

    last = PlanError(ARM_IK_FAILED, "촬영 자세 후보가 없음")
    for k, (grasp_pose, cam) in enumerate(shoot_grasp_poses(t_arm_crate, shoot)):
        # 씨앗 순서: 상자 쪽을 보는 팔꿈치-위 자세가 먼저, 자른 직후 관절각(q_ret)은 마지막.
        # q_ret을 먼저 쓰면 옆을 보고 수평으로 뻗은 자세에서 출발해 팔이 뒤로 꺾인 해(J1 ≈ 180°)로 수렴하고,
        # 그 자세에서는 이어지는 놓기(TRANSFER)가 팔 쪽 벽에 걸린다 (2026-12-14, test_isaac_place_logic).
        r = solve_ik(arm, grasp_pose, [*default_seeds(grasp_pose), q_ret])
        if not r.success:
            last = PlanError(ARM_IK_FAILED, f"촬영 자세 IK 실패 (위치 오차 {r.position_error * 1000:.0f} mm)")
            continue
        # 1) 바로 가기  2) 1번 관절만 먼저 돌리고 나서 나머지 (팔을 펴면서 베드 정면을 지나면 손이 식물 쪽으로 부푼다.
        #    먼저 돌면 손은 후퇴 끝의 반지름을 유지한 채 베드에서 멀어진다)
        q_turn = q_ret.copy()
        q_turn[0] = r.q[0]
        options = [(_joint_move(arm, TO_SHOOT, q_ret, r.q, p),)]
        if abs(q_turn[0] - q_ret[0]) > 1e-3:
            options.append((_joint_move(arm, SHOOT_TURN, q_ret, q_turn, p), _joint_move(arm, TO_SHOOT, q_turn, r.q, p)))
        for n, segs in enumerate(options):
            try:
                for seg in segs:
                    _require_free(world, seg, with_berry=True)
                    _require_free(plants, seg, with_berry=False)
            except PlanError as e:
                last = e
                continue
            segments = (seg_retreat, *segs, Segment(SHOOT_SETTLE, WAIT, duration=p.shoot_settle))
            return ApproachPlan(segments, r.q, cam, {"candidate": k, "turn_first": n == 1})
    raise last


def plan_place(arm: ArmModel, t_arm_crate: np.ndarray, xy: Sequence[float], grasp_height: float,
               q_start: Sequence[float], open_axis_yaw: float = 0.0, params: PlaceParams | None = None,
               world: CollisionWorld | None = None, yaw: float | None = None,
               tilt: float | None = None) -> PlacePlan:
    """xy: 상자 좌표의 구역 중심. grasp_height: 놓을 때 파지 위치 높이 (예약 응답). q_start: 촬영 자세 관절각.

    open_axis_yaw: 손가락이 벌어지는 상자 축 방향 (x축 = 0, y축 = π/2). yaw·tilt를 주면 그 값만 쓴다(도달 표 결과).
    기울기는 작은 각부터 시도해 처음 계획되는 각을 쓴다. 같은 기울기에서 두 yaw가 다 되면
        수직(0°): 촬영 자세에서 덜 움직이는 쪽,  기울였을 때: 손목 카메라가 위로 가는 쪽.
    world를 주면 모든 구간을 충돌 검사한다. 실패하면 PlanError(ARM_IK_FAILED / PATH_BLOCKED).
    """
    p = params or PlaceParams()
    q0 = np.asarray(q_start, dtype=float)
    x, y = float(xy[0]), float(xy[1])
    z_rel = float(grasp_height)
    if not 0 < z_rel < p.z_hover:
        raise PlanError(PATH_BLOCKED, f"파지 높이 {z_rel:.3f} m가 범위(0 ~ 대기 높이 {p.z_hover:.3f} m) 밖")
    yaws = [yaw] if yaw is not None else [open_axis_yaw + e for e in p.yaw_options]
    tilts = [tilt] if tilt is not None else sorted(p.tilt_options)
    away = tilt_direction(t_arm_crate, open_axis_yaw)

    last: PlanError | None = None
    for tl in tilts:
        if tl > 0 and away is None:
            last = last or PlanError(ARM_IK_FAILED, "이 배치에서는 기울일 수 없음 (팔이 손가락 축 방향에 있음)")
            break
        best: PlacePlan | None = None
        for yw in yaws:
            try:
                plan = _plan_yaw(arm, t_arm_crate, (x, y), z_rel, yw, tl, away, q0, p, world)
            except PlanError as e:
                last = e
                continue
            if best is None or _better(plan, best):
                best = plan
        if best is not None:
            return best
    raise last or PlanError(ARM_IK_FAILED, "놓기 자세를 찾지 못함")


def _better(a: PlacePlan, b: PlacePlan) -> bool:
    if a.tilt > 0 and abs(a.info["camera_up"] - b.info["camera_up"]) > 1e-3:
        return a.info["camera_up"] > b.info["camera_up"]
    return a.info["transfer_angle"] < b.info["transfer_angle"]


def _plan_yaw(arm: ArmModel, t_arm_crate: np.ndarray, xy: tuple[float, float], z_rel: float, yaw: float,
              tilt: float, away: np.ndarray | None, q0: np.ndarray, p: PlaceParams,
              world: CollisionWorld | None) -> PlacePlan:
    hover = tool_tilt_pose(t_arm_crate, xy, p.z_hover, yaw, tilt, away, p.tilt_shift)
    r = solve_ik(arm, hover, [q0, *default_seeds(hover)])
    if not r.success:
        raise PlanError(ARM_IK_FAILED, f"대기 자세 IK 실패 (위치 오차 {r.position_error * 1000:.0f} mm)")
    q_hover = r.q

    seg_transfer = _joint_move(arm, TRANSFER, q0, q_hover, p)
    _require_free(world, seg_transfer, with_berry=True)

    # 하강 (빠르게 → 마지막은 천천히). 딸기는 일부러 바닥·더미에 먼저 닿게 하므로 딸기 구는 빼고 검사한다.
    up = t_arm_crate[:3, 2]
    p_rel = tool_tilt_pose(t_arm_crate, xy, z_rel, yaw, tilt, away, p.tilt_shift)[:3, 3]
    p_slow = p_rel + up * min(p.slow_zone, p.z_hover - z_rel)
    seg_fast = _linear(arm, DESCEND_FAST, hover, q_hover, p_slow, p.descend_speed, p)
    mid = hover.copy()
    mid[:3, 3] = p_slow
    seg_slow = _linear(arm, DESCEND_SLOW, mid, seg_fast.q_end if seg_fast.q_path else q_hover, p_rel, p.slow_speed, p)
    for s in (seg_fast, seg_slow):
        _require_free(world, s, with_berry=False, tool_margin=0.003)

    # 상승 (손가락을 놓는 폭으로 벌린 채, 딸기 없음)
    low = hover.copy()
    low[:3, 3] = p_rel
    seg_up = _linear(arm, ASCEND, low, seg_slow.q_end, hover[:3, 3], p.ascend_speed, p)
    if world is not None:  # 벌리는 순간의 자세도 검사
        _require_free(world, Segment(RELEASE, GRIPPER, (seg_slow.q_end,)), False, 0.003, released=True)
    _require_free(world, seg_up, with_berry=False, tool_margin=0.003, released=True)

    segments = (seg_transfer, Segment(SETTLE, WAIT, duration=p.settle), seg_fast, seg_slow,
                Segment(RELEASE, GRIPPER, duration=p.release_wait, gripper=GRIP_RELEASE,
                        finger_joint=p.release_finger_joint),
                seg_up, Segment(OPEN_FULL, GRIPPER, duration=p.open_wait, gripper=GRIP_OPEN))
    dq = np.abs(q_hover - q0)
    info = {"transfer_angle": float(np.max(dq)), "q_hover": q_hover,
            "camera_up": camera_height(t_arm_crate, hover), "pull": p.tilt_shift * math.sin(tilt)}
    return PlacePlan(segments, yaw, p.z_hover, z_rel, info, tilt)
