"""도달 표: 한 정차 위치(팔 베이스 ↔ 상자 자세)에서 각 구역에 팔이 닿는지 미리 계산한다.

    tool_down_pose(t_arm_crate, xy, z, yaw) : 상자 좌표의 점 위에서 손끝이 아래를 보는 TCP 자세
    tilt_direction(t_arm_crate, axis_yaw)   : 기울일 방향 (팔에서 먼 쪽, 손가락 축에 수직). 기울일 수 없으면 None
    tool_tilt_pose(..., tilt, away, shift)  : 손가락 축 둘레로 기울인 TCP 자세 (tilt = 0이면 tool_down_pose와 같다)
    look_at_pose / shoot_grasp_poses        : 손목 카메라로 상자를 찍는 촬영 자세 (카메라 자세 → 파지 좌표 자세)
    default_seeds(arm_xy_target)            : IK 씨앗 (팔꿈치 위 자세 몇 개)
    build_reach_table(...)                  : 구역별 도달 가능 여부·손목 방향(yaw)·관절각
    ReachCache                              : 상자 자세가 (거의) 같으면 표를 다시 쓰는 캐시

도달 가능 = 어떤 기울기·yaw(0° 또는 180°)에서
    1) 대기 높이(z_hover) IK가 풀리고
    2) 거기서 가장 낮은 놓는 높이(빈 구역의 파지 높이)까지 수직 직선이 끊김 없이 풀리고
    3) (충돌 세계를 주면) 그 사이 자세가 모두 비어 있을 때.
기울기는 작은 각부터 시도해 처음 통과하는 각을 쓴다 (0° = 손끝이 수직 아래). 하강은 기울기와 상관없이 수직이다.
손가락은 대칭이라 yaw 0°와 180°는 놓는 결과가 같다. 다만 손목 카메라는 한쪽에만 달려 있으므로
    기울기 0°: 관절 여유가 큰 쪽,  기울였을 때: 카메라가 위로 가는 쪽(둘 다 통과하면)을 고른다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Sequence

import numpy as np

from .arm_kinematics import ArmModel, ik_path, interpolate_line, pose_matrix, solve_ik
from .collision_world import CAMERA_OFFSET, CAMERA_OPTICAL_ROT, CAMERA_OPTICAL_XYZ

TILT_OPTIONS = tuple(math.radians(d) for d in range(0, 40, 5))  # 0 ~ 35°
BERRY_BOTTOM, BERRY_FOLLOW = 0.065, 0.5  # 매달린 딸기 끝까지, 기울였을 때 딸기가 공구 축을 따라가는 비율 (⚠ 가정값)


def tool_down_pose(t_arm_crate: np.ndarray, xy: Sequence[float], z: float, yaw: float) -> np.ndarray:
    """상자 좌표 (x, y, z)에 TCP, 손끝(z축)은 상자 −z, 손가락 벌어지는 축(x축)은 상자 xy 평면에서 yaw 방향."""
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]])  # 열 = TCP x, y, z (상자 좌표)
    return np.asarray(t_arm_crate, dtype=float) @ pose_matrix(rot, (xy[0], xy[1], z))


def tilt_direction(t_arm_crate: np.ndarray, axis_yaw: float) -> np.ndarray | None:
    """기울일 방향 (상자 좌표 xy 단위 벡터): 손가락 축에 수직이고 팔 베이스에서 상자 중심 쪽 = 팔에서 먼 쪽.

    팔이 손가락 축 방향에 있으면(가로 배치처럼) 그 방향으로는 기울일 수 없다 → None.
    """
    t = np.asarray(t_arm_crate, dtype=float)
    to_crate = t[:3, :3].T @ t[:3, 3]  # 팔 베이스 → 상자 중심 (상자 좌표)
    finger = np.array([math.cos(axis_yaw), math.sin(axis_yaw)])
    side = np.array([-finger[1], finger[0]])
    along, across = float(to_crate[:2] @ finger), float(to_crate[:2] @ side)
    if abs(across) <= abs(along):
        return None
    return side if across > 0 else -side


def tool_tilt_pose(t_arm_crate: np.ndarray, xy: Sequence[float], z: float, yaw: float, tilt: float = 0.0,
                   away: Sequence[float] | None = None, shift: float = 0.0) -> np.ndarray:
    """손가락 축(TCP x) 둘레로 tilt만큼 기울인 자세: 손끝(z축)이 아래에서 away(팔에서 먼 쪽) 방향으로 기운다.

    shift: 파지점을 팔 쪽으로 당기는 길이의 기준값 — 실제 당김 = shift × sin(tilt) (딸기 끝이 구역 중심에 오도록 보정).
    tilt = 0이면 tool_down_pose와 같은 결과.
    """
    if tilt == 0.0:
        return tool_down_pose(t_arm_crate, xy, z, yaw)
    if away is None:
        raise ValueError("기울이려면 away(기울일 방향)가 필요함")
    a = np.array([float(away[0]), float(away[1]), 0.0])
    x = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    if abs(float(a @ x)) > 1e-6:
        raise ValueError("away는 손가락 축에 수직이어야 함")
    s, c = math.sin(tilt), math.cos(tilt)
    zt = s * a + np.array([0.0, 0.0, -c])
    rot = np.stack([x, np.cross(zt, x), zt], axis=1)
    pull = shift * s
    return np.asarray(t_arm_crate, dtype=float) @ pose_matrix(rot, (xy[0] - pull * a[0], xy[1] - pull * a[1], z))


def camera_height(t_arm_crate: np.ndarray, pose: np.ndarray, offset: Sequence[float] = CAMERA_OFFSET) -> float:
    """TCP 자세(팔 베이스 기준)에서 카메라가 파지점보다 얼마나 위(상자 z)에 있는지."""
    t = np.asarray(t_arm_crate, dtype=float)
    return float((t[:3, :3].T @ pose[:3, :3] @ np.asarray(offset, dtype=float))[2])


def look_at_pose(eye: Sequence[float], target: Sequence[float], up: Sequence[float] = (0.0, 0.0, 1.0),
                 roll: float = 0.0) -> np.ndarray:
    """eye에서 target을 보는 카메라 자세 (광학 프레임: x 오른쪽, y 아래, z 앞). roll: 시선 축 둘레 회전.

    strawberry_crate.core.camera_model.look_at과 같은 규약 (roll = 0일 때 같은 결과).
    """
    eye = np.asarray(eye, dtype=float)
    z = np.asarray(target, dtype=float) - eye
    n = np.linalg.norm(z)
    if n < 1e-9:
        raise ValueError("eye와 target이 같음")
    z /= n
    x = np.cross(z, np.asarray(up, dtype=float))
    if np.linalg.norm(x) < 1e-6:
        raise ValueError("시선이 up 방향과 평행함")
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    c, s = math.cos(roll), math.sin(roll)
    return pose_matrix(np.stack([c * x + s * y, -s * x + c * y, z], axis=1), eye)


@dataclass(frozen=True)
class ShootParams:
    """촬영 자세 후보 (상자 좌표). 앞에서부터 팔이 닿고 부딪히지 않는 첫 후보를 쓴다.

    eyes: 카메라 위치 후보. 첫 번째 = strawberry_crate/config/crate_cam.yaml의 공칭 촬영 자세
    target: 바라보는 점 (상자 안쪽 바닥 중심)
    rolls: 시선 축 둘레 회전 후보 (영상이 돌아가도 측정에는 상관없다 — 프레임마다 FK로 구한 자세를 쓴다)
    t_grasp_cam: 파지 좌표(패드 중심, z = 손끝 방향) → 카메라 광학 프레임
        기본값 = collision_world.CAMERA_OPTICAL_XYZ / CAMERA_OPTICAL_ROT (USD의 컬러 렌즈 위치·방향, 2026-12-14).
    """

    eyes: tuple[tuple[float, float, float], ...] = ((0.0, 0.30, 0.50), (0.0, 0.34, 0.46), (0.0, 0.26, 0.54),
                                                    (0.0, 0.38, 0.42))
    target: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rolls: tuple[float, ...] = (0.0, math.pi, math.pi / 2, -math.pi / 2)
    t_grasp_cam: np.ndarray = None  # type: ignore[assignment]

    def __post_init__(self) -> None:
        if self.t_grasp_cam is None:
            object.__setattr__(self, "t_grasp_cam", pose_matrix(np.array(CAMERA_OPTICAL_ROT), CAMERA_OPTICAL_XYZ))
        if not self.eyes or not self.rolls:
            raise ValueError("eyes, rolls는 하나 이상")


def shoot_grasp_poses(t_arm_crate: np.ndarray, shoot: ShootParams) -> list[tuple[np.ndarray, np.ndarray]]:
    """촬영 자세 후보마다 (팔 베이스 기준 파지 좌표 자세, 상자 기준 카메라 자세)."""
    t = np.asarray(t_arm_crate, dtype=float)
    inv = np.linalg.inv(shoot.t_grasp_cam)
    out = []
    for eye in shoot.eyes:
        for roll in shoot.rolls:
            cam = look_at_pose(eye, shoot.target, roll=roll)
            out.append((t @ cam @ inv, cam))
    return out


def default_seeds(target: np.ndarray) -> list[np.ndarray]:
    """목표 방향으로 J1을 돌린 팔꿈치 위 자세들 (M0609: HOME = [0, 0, 90, 0, 90, 0]°)."""
    j1 = math.atan2(target[1, 3], target[0, 3])
    shapes = [(0.0, 90.0, 0.0, 90.0), (30.0, 60.0, 0.0, 90.0), (-20.0, 120.0, 0.0, 80.0), (50.0, 30.0, 0.0, 100.0)]
    return [np.array([j1, *np.radians(s), 0.0]) for s in shapes]


@dataclass(frozen=True)
class ReachParams:
    z_hover: float = 0.172  # 상자 바닥 기준 대기 파지 높이 = 상자 깊이 0.077 + 매달린 딸기 0.065 + 여유 0.03
    z_low: float = 0.042  # 가장 낮은 파지 높이 = 빈 구역(0) + 니퍼 팁 0.032 (실측 0.026 + 기울임 몫) + 여유 0.010
    yaw_options: tuple[float, ...] = (0.0, math.pi)  # 손가락 축 기준 추가 회전
    line_step: float = 0.02  # 수직 직선 검사 간격
    limit_margin: float = math.radians(5.0)  # 관절 한계에서 이만큼은 떨어져야 함
    tilt_options: tuple[float, ...] = TILT_OPTIONS  # 시도할 기울기 (rad, 작은 각부터). (0.0,)이면 수직만
    tilt_shift: float = BERRY_BOTTOM * BERRY_FOLLOW  # 기울였을 때 파지점을 팔 쪽으로 당기는 기준 길이 (× sin 기울기)
    camera_offset: tuple[float, float, float] | None = CAMERA_OFFSET  # None이면 카메라 방향을 따지지 않는다

    def __post_init__(self) -> None:
        if not self.z_hover > self.z_low > 0 or not self.line_step > 0 or not self.yaw_options:
            raise ValueError("z_hover > z_low > 0, line_step > 0, yaw_options는 하나 이상")
        if not self.tilt_options or any(not 0 <= t < math.pi / 2 for t in self.tilt_options) or self.tilt_shift < 0:
            raise ValueError("tilt_options는 0 이상 90° 미만으로 하나 이상, tilt_shift ≥ 0")


@dataclass(frozen=True)
class ZoneReach:
    zone_id: int
    reachable: bool
    yaw: float = 0.0  # 상자 좌표에서 손가락 축 방향 (rad)
    tilt: float = 0.0  # 손끝을 팔에서 먼 쪽으로 기울인 각 (rad). 0 = 수직
    q_hover: np.ndarray | None = None
    q_low: np.ndarray | None = None
    limit_margin: float = 0.0  # 관절 한계까지 가장 작은 여유 (rad)
    reason: str = ""  # 실패 이유: IK_HOVER / IK_DESCENT / JOINT_LIMIT / COLLISION


@dataclass(frozen=True)
class ReachTable:
    zones: tuple[ZoneReach, ...]

    def __getitem__(self, zone_id: int) -> ZoneReach:
        return self.zones[zone_id]

    @property
    def reachable_ids(self) -> tuple[int, ...]:
        return tuple(z.zone_id for z in self.zones if z.reachable)

    @property
    def unreachable_ids(self) -> tuple[int, ...]:
        return tuple(z.zone_id for z in self.zones if not z.reachable)


def _limit_margin(arm: ArmModel, qs: Sequence[np.ndarray]) -> float:
    return float(min(np.min(np.minimum(q - arm.lower, arm.upper - q)) for q in qs))


def reach_zone(arm: ArmModel, t_arm_crate: np.ndarray, zone_id: int, center: Sequence[float], axis_yaw: float,
               params: ReachParams, is_free: Callable[[np.ndarray], bool] | None = None) -> ZoneReach:
    away = tilt_direction(t_arm_crate, axis_yaw)
    reason = "IK_HOVER"
    for tilt in sorted(params.tilt_options):
        if tilt > 0 and away is None:
            break
        found: list[tuple[float, ZoneReach]] = []
        for extra in params.yaw_options:
            yaw = axis_yaw + extra
            hover = tool_tilt_pose(t_arm_crate, center, params.z_hover, yaw, tilt, away, params.tilt_shift)
            r = solve_ik(arm, hover, default_seeds(hover))
            if not r.success:
                continue
            low = tool_tilt_pose(t_arm_crate, center, params.z_low, yaw, tilt, away, params.tilt_shift)
            path = ik_path(arm, interpolate_line(hover, low[:3, 3], params.line_step), r.q)
            if path is None:
                reason = "IK_DESCENT"
                continue
            qs = [r.q, *path]
            margin = _limit_margin(arm, qs)
            if margin < params.limit_margin:
                reason = "JOINT_LIMIT"
                continue
            if is_free is not None and not all(is_free(q) for q in qs):
                reason = "COLLISION"
                continue
            up = (round(camera_height(t_arm_crate, hover, params.camera_offset), 3)
                  if tilt > 0 and params.camera_offset is not None else 0.0)
            found.append((up, ZoneReach(zone_id, True, yaw, tilt, r.q, path[-1], margin)))
        if found:
            return max(found, key=lambda v: (v[0], v[1].limit_margin))[1]
    return ZoneReach(zone_id, False, reason=reason)


def build_reach_table(arm: ArmModel, t_arm_crate: np.ndarray, zone_centers: Sequence[Sequence[float]],
                      open_axis: str = "x", params: ReachParams | None = None,
                      is_free: Callable[[np.ndarray], bool] | None = None,
                      is_free_zone: Callable[[int, np.ndarray], bool] | None = None) -> ReachTable:
    """zone_centers[i] = 구역 id i의 중심 (상자 좌표 x, y). open_axis: 손가락 벌어지는 상자 축 ("x" 또는 "y").

    is_free(q): 모든 구역에 같은 충돌 검사.  is_free_zone(zone_id, q): 구역마다 다른 검사
    (예: 놓는 구역만 비우고 다른 구역에는 딸기 더미를 둔 세계). 둘 다 주면 둘 다 통과해야 한다.
    """
    if open_axis not in ("x", "y"):
        raise ValueError(f"open_axis는 x 또는 y: {open_axis}")
    axis_yaw = 0.0 if open_axis == "x" else math.pi / 2
    p = params or ReachParams()

    def free_for(i: int) -> Callable[[np.ndarray], bool] | None:
        if is_free_zone is None:
            return is_free
        return lambda q: (is_free is None or is_free(q)) and is_free_zone(i, q)

    return ReachTable(tuple(reach_zone(arm, t_arm_crate, i, c, axis_yaw, p, free_for(i))
                            for i, c in enumerate(zone_centers)))


class ReachCache:
    """상자 자세가 위치 pos_tol, 각도 rot_tol 안에서 같으면 앞서 만든 표를 돌려준다 (정차 위치마다 1번 계산)."""

    def __init__(self, builder: Callable[[np.ndarray], ReachTable], pos_tol: float = 0.005,
                 rot_tol_deg: float = 0.5, size: int = 8) -> None:
        self.builder, self.pos_tol, self.rot_tol_deg, self.size = builder, pos_tol, rot_tol_deg, size
        self._items: list[tuple[np.ndarray, ReachTable]] = []
        self.builds = 0

    def get(self, t_arm_crate: np.ndarray) -> ReachTable:
        t = np.asarray(t_arm_crate, dtype=float)
        for pose, table in self._items:
            cos = (np.trace(pose[:3, :3].T @ t[:3, :3]) - 1) / 2
            if (np.linalg.norm(pose[:3, 3] - t[:3, 3]) <= self.pos_tol
                    and math.degrees(math.acos(min(1.0, max(-1.0, cos)))) <= self.rot_tol_deg):
                return table
        table = self.builder(t)
        self.builds += 1
        self._items.append((t.copy(), table))
        del self._items[:-self.size]
        return table
