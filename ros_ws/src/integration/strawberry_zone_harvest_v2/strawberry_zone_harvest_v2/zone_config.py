"""zones_v2.yaml을 읽어 구역·정지 위치·관측 자세를 계산한다 (ROS 의존 없음)."""

from dataclasses import dataclass
import math
from typing import Iterable, List, Sequence, Tuple

import yaml

SIDES = ('left', 'right')


@dataclass(frozen=True)
class Zone:
    """정지 1회로 수확하는 구역 (map 좌표, m / rad)."""

    zone_id: str
    aisle_id: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    stop_x: float
    stop_y: float
    yaw_rad: float
    sides: Tuple[str, ...]


@dataclass(frozen=True)
class ArmConfig:
    """관측·주행 자세 설정 (deg 원본 보관)."""

    home_pose_deg: Tuple[float, ...]
    scan_pose_left_deg: Tuple[float, ...]
    right_j1_offset_deg: float
    scan_j1_offsets_deg: Tuple[float, ...]
    joint_tolerance_deg: float
    move_timeout_s: float
    settle_s: float
    harvest_tool_roll_deg: float
    arm_speed_deg_s: float
    command_hz: float
    pre_approach_dist_m: float
    retreat_dist_m: float
    grasp_z_offset_m: float
    cartesian_steps: int
    camera_offset_link6_m: Tuple[float, ...]
    min_camera_above_m: float
    # v2: 왼쪽 관측 자세 목록 (deg). 비어 있으면 scan_pose_left_deg + scan_j1_offsets_deg
    scan_poses_left_deg: Tuple[Tuple[float, ...], ...] = ()


@dataclass(frozen=True)
class ZonePlan:
    """주행 순서대로 정렬된 구역 목록과 팔 설정."""

    frame_id: str
    zones: Tuple[Zone, ...]
    arm: ArmConfig
    raw: dict


def load_zone_plan(path: str) -> ZonePlan:
    """YAML 파일에서 구역 계획을 만든다."""
    with open(path, 'r', encoding='utf-8') as f:
        raw = yaml.safe_load(f)['zone_harvest']
    return build_zone_plan(raw)


def build_zone_plan(raw: dict) -> ZonePlan:
    """복도마다 딸기 분포를 같은 길이 구역으로 나누고 진행 방향 순서로 정렬한다."""
    seg = raw['segments']
    x0 = float(seg['berry_x_min_m'])
    x1 = float(seg['berry_x_max_m'])
    count = int(seg['zones_per_aisle'])
    if count < 1 or x1 <= x0:
        raise ValueError('segments 설정이 잘못됨')
    half_w = float(raw['zone_half_width_m'])
    length = (x1 - x0) / count

    zones: List[Zone] = []
    for aisle in raw['aisles']:
        sides = tuple(aisle['sides'])
        for side in sides:
            if side not in SIDES:
                raise ValueError(f'알 수 없는 side: {side}')
        yaw_rad = math.radians(float(aisle['heading_deg']))
        y = float(aisle['y_m'])
        aisle_zones = []
        for idx in range(count):
            zx0 = x0 + idx * length
            zx1 = zx0 + length
            aisle_zones.append(Zone(
                zone_id=f"{aisle['id']}_z{idx + 1}",
                aisle_id=str(aisle['id']),
                x_min=zx0,
                x_max=zx1,
                y_min=y - half_w,
                y_max=y + half_w,
                stop_x=(zx0 + zx1) / 2.0,
                stop_y=y,
                yaw_rad=yaw_rad,
                sides=sides,
            ))
        if math.cos(yaw_rad) < 0.0:
            aisle_zones.reverse()
        zones.extend(aisle_zones)

    a = raw['arm']
    m = a.get('harvest_motion', {})
    arm = ArmConfig(
        home_pose_deg=tuple(float(v) for v in a['home_pose_deg']),
        scan_pose_left_deg=tuple(float(v) for v in a['scan_pose_left_deg']),
        right_j1_offset_deg=float(a['right_j1_offset_deg']),
        scan_j1_offsets_deg=tuple(float(v) for v in a['scan_j1_offsets_deg']),
        joint_tolerance_deg=float(a['joint_tolerance_deg']),
        move_timeout_s=float(a['move_timeout_s']),
        settle_s=float(a['settle_s']),
        harvest_tool_roll_deg=float(a.get('harvest_tool_roll_deg', 0.0)),
        arm_speed_deg_s=float(a.get('arm_speed_deg_s', 0.0)),
        command_hz=float(a.get('command_hz', 50.0)),
        pre_approach_dist_m=float(m.get('pre_approach_dist_m', 0.10)),
        retreat_dist_m=float(m.get('retreat_dist_m', 0.08)),
        grasp_z_offset_m=float(m.get('grasp_z_offset_m', 0.025)),
        cartesian_steps=int(m.get('cartesian_steps', 10)),
        camera_offset_link6_m=tuple(
            float(v) for v in a.get('camera_offset_link6_m', (-0.0115, -0.0550, 0.0526))),
        min_camera_above_m=float(a.get('min_camera_above_m', 0.02)),
        scan_poses_left_deg=tuple(
            tuple(float(v) for v in pose) for pose in a.get('scan_poses_left_deg', ())),
    )
    for pose in arm.scan_poses_left_deg:
        if len(pose) != 6:
            raise ValueError(f'scan_poses_left_deg 자세는 관절 6개여야 합니다: {pose}')
    return ZonePlan(frame_id=str(raw['frame_id']), zones=tuple(zones), arm=arm, raw=raw)


def scan_poses_rad(arm: ArmConfig, side: str) -> List[List[float]]:
    """한 쪽 베드의 관측 자세 목록(rad). 오른쪽 = 왼쪽 자세를 J1만 right_j1_offset_deg 회전.

    scan_poses_left_deg 가 있으면 그 목록(v2: 좌우 3 x 위아래 2), 없으면 v1처럼
    scan_pose_left_deg 에서 J1만 scan_j1_offsets_deg 만큼 돌린 자세.
    """
    if side not in SIDES:
        raise ValueError(f'알 수 없는 side: {side}')
    if arm.scan_poses_left_deg:
        left = [list(p) for p in arm.scan_poses_left_deg]
    else:
        left = []
        for offset in arm.scan_j1_offsets_deg:
            q = list(arm.scan_pose_left_deg)
            q[0] += offset
            left.append(q)
    poses = []
    for q in left:
        q = list(q)
        if side == 'right':
            q[0] += arm.right_j1_offset_deg
        poses.append([math.radians(v) for v in q])
    return poses


def roll_about_tool_z(quat_xyzw: Sequence[float], roll_deg: float) -> Tuple[float, ...]:
    """툴 자세를 툴 자신의 +Z(접근축) 기준으로 roll_deg 회전한다 (q * Rz)."""
    x1, y1, z1, w1 = quat_xyzw
    half = math.radians(roll_deg) / 2.0
    x2, y2, z2, w2 = 0.0, 0.0, math.sin(half), math.cos(half)
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def is_duplicate_point(
    point: Sequence[float], done: Iterable[Sequence[float]], tol_m: float
) -> bool:
    """이미 시도한 파지점과 tol_m 이내면 같은 딸기로 본다."""
    for other in done:
        if math.dist(point, other) <= tol_m:
            return True
    return False
