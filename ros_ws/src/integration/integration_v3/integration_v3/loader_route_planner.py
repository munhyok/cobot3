"""적재 로봇(A: 전방 +X 우회 루프, B: 후방 -X 직행) 무충돌 웨이포인트 경로 생성·교통 관제 모듈.

4베드 1.30m 온실 좌표계 (taewon nav_waypoints_4bed_130cm.yaml 실측):
  - 통로 1 (북측): y = +1.92
  - 통로 2 (중앙 우회로): y = 0.00 (폭 1.44 m)
  - 통로 3 (남측): y = -1.92
  - 동측 헤드랜드 회차로: x = +5.85 (베드 끝 x=5.00 + 0.85 m 여유)
  - 서측 헤드랜드 2차선 복선화:
      * 탈출(남진, RETURNING)   : x = -1.55 (베드 시작 x=0.00 서측 1.55 m, 통로 직결)
      * 진입(대기존, TO_STATION): x = -2.55 (탈출 차선과 1.00 m 이격, 노란 대기 구역 직결)
  - Y-스테이션 일방통행 루프 + 노란 대기 주차 구역 (피벗/줄기 동측 포켓):
      * 노란 대기 주차 구역(station_wait): 피벗·줄기 동측 포켓 (-3.25, 1.17), 북쪽(+Y) 정렬 주차
      * 북측 회전점(station_north_turn)  : (-3.25, 3.05) -> 락 획득 후 직진 진입
      * 도킹 접근/최종(dock_approach)    : (-4.80, 3.07) -> (-4.80, 2.32)
      * 탈출(undock_back -> exit_clear -> exit_lane -> west_exit_lane):
        (-4.80, 2.87) -> (-3.25, 3.05) -> (-1.95, 3.05) -> (-1.55, 3.05)
      * west_exit_lane 통과 후 도킹 락 해제 -> 노란 구역 대기 로봇 북진 직행 (전 구간 이격 >= 1.70 m)
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Sequence, Tuple

AISLE_YS = (-1.92, 0.0, 1.92)
EAST_HEADLAND_X = 5.85
WEST_HEADLAND_X = -1.80
WEST_INBOUND_X = -2.20      # 서측 헤드랜드 진입(TO_STATION -> 노란 대기 구역) 차선 (노란 구역 북진선과 0.95 m 이격)
WEST_OUTBOUND_X = -1.30     # 서측 헤드랜드 탈출(RETURNING -> 복귀 통로) 차선 (진입 차선과 0.90 m, z1 후방 로더와 0.90 m 이격)

STATION_LOCK_WAIT_LABELS = ('west_to_north', 'station_north_turn', 'dock_approach', 'dock_final')
STATION_LOCK_RELEASE_LABELS = ('west_exit_lane', 'west_clear_station')
SLOT_SIGN = {'front': 1.0, 'back': -1.0}


def slot_formation_pose(
    harvester_pose: Tuple[float, float, float],
    slot_id: str,
    center_dist_m: float = 0.98,
    rel_yaw: float = 0.0,
) -> Tuple[float, float, float]:
    """수확 로봇 포즈(hx, hy, hyaw) 기준 논리 슬롯('front'|'back')의 월드 편대 좌표를 계산한다."""
    hx, hy, hyaw = (float(harvester_pose[0]), float(harvester_pose[1]), float(harvester_pose[2]))
    sign = SLOT_SIGN.get(slot_id, 1.0)
    rx = sign * float(center_dist_m)
    return (
        hx + math.cos(hyaw) * rx,
        hy + math.sin(hyaw) * rx,
        wrap_angle(hyaw + float(rel_yaw)),
    )


def pick_nearest_free_slot(
    harvester_pose: Tuple[float, float, float],
    slot_owner: Dict[str, Optional[str]],
    dock_pose: Tuple[float, float, float],
    preferred_slot: Optional[str] = None,
    center_dist_m: float = 0.98,
) -> Optional[str]:
    """비어 있는 편대 슬롯 중 Y-스테이션에서 복귀 경로가 가장 짧은(서쪽 직행 가능) 슬롯을 선택한다.

    - 동측 우회 루프(formation_x >= harvester_x)는 ~18 m, 서측 직행(formation_x < harvester_x)은 ~4.5 m이므로
      양쪽 슬롯이 모두 비어 있을 때 서측 직행 슬롯을 우선 배정해 수확 로봇 대기 시간을 최소화한다.
    - aisle1(heading 0°)에서는 'back'이 서쪽, aisle2(heading 180°)에서는 'front'가 서쪽으로 자동 판정된다.
    """
    free_slots = [s for s, owner in slot_owner.items() if owner is None and s in SLOT_SIGN]
    if not free_slots:
        return None
    if len(free_slots) == 1:
        return free_slots[0]

    hx = float(harvester_pose[0])
    dx, dy = float(dock_pose[0]), float(dock_pose[1])

    def _cost(slot_id: str) -> Tuple[int, float, int]:
        fx, fy, _ = slot_formation_pose(harvester_pose, slot_id, center_dist_m=center_dist_m)
        # 서측 직행 가능(fx < hx)이면 0, 동측 우회 루프 필요(fx >= hx)면 1
        needs_east_loop = 1 if fx >= hx else 0
        dist_to_dock = math.hypot(fx - dx, fy - dy)
        pref_tie = 0 if slot_id == preferred_slot else 1
        return (needs_east_loop, dist_to_dock, pref_tie)

    return min(free_slots, key=_cost)


@dataclass(frozen=True)
class Waypoint:
    """2D 주행 웨이포인트. align_yaw=True면 도착 시 최종 yaw까지 정렬한다."""

    x: float
    y: float
    yaw_rad: float
    align_yaw: bool = False
    pos_tol: float = 0.12
    yaw_tol: float = 0.08
    allow_reverse: bool = False
    label: str = ''


@dataclass(frozen=True)
class TrafficDecision:
    """실시간 다중 로봇 교통 관제(우선순위 양보/정지) 판단 결과."""

    v_cmd: float
    w_cmd: float
    action: str          # 'GO' | 'YIELD_SLOW' | 'YIELD_STOP' | 'EMERGENCY_STOP'
    blocker_id: str = ''
    min_dist_m: float = float('inf')


def wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def nearest_aisle_y(y: float) -> float:
    return min(AISLE_YS, key=lambda ay: abs(y - ay))


def pick_bypass_aisle_y(
    occupied_aisle_y: float,
    avoid_ys: Sequence[float] = (),
) -> float:
    """수확 로봇 통로와 상대 적재 로봇이 점유 중인 통로를 피해 최적 우회 통로 Y를 고른다."""
    candidates = [ay for ay in AISLE_YS if abs(ay - float(occupied_aisle_y)) > 0.6]
    if not candidates:
        return 0.0 if abs(float(occupied_aisle_y)) > 0.9 else 1.92

    free = [
        ay for ay in candidates
        if all(abs(ay - float(av)) > 0.6 for av in avoid_ys)
    ]
    pool = free if free else candidates
    # 비어 있는 통로 중 중앙 우회로(0.0)가 최단·최광폭이므로 우선 선택
    return min(pool, key=lambda ay: abs(ay))


def _avoid_aisles_from_other_loader(
    other_loader_xy: Optional[Tuple[float, float]],
    x_bed_min: float = -1.0,
    x_bed_max: float = 5.6,
) -> Tuple[float, ...]:
    """상대 적재 로봇이 베드 통로 구간에 있으면 해당 통로 Y를 회피 목록으로 반환한다."""
    if other_loader_xy is None:
        return ()
    ox, oy = float(other_loader_xy[0]), float(other_loader_xy[1])
    if x_bed_min <= ox <= x_bed_max:
        return (nearest_aisle_y(oy),)
    return ()


def compute_station_loop_points(
    dock_pose: Tuple[float, float, float],
    wall_y_max: float = 3.85,
    wall_margin_m: float = 0.80,
) -> Dict[str, Tuple[float, float]]:
    """도킹 포즈 기준으로 피벗·줄기 동측 포켓의 노란 대기 주차 구역과 북측 탈출 차선 좌표를 계산한다.

    dock_pose = (-4.80, 2.3155, -pi/2) 기준:
      - back = (0, +1), side(온실/+X 방향) = (+1, 0)
      - dock_approach      = (-4.80, 3.065)
      - undock_back        = (-4.80, 2.865)
      - station_wait       = (-3.15, 1.266)  (피벗/줄기/가지 B 앞쪽 동측 포켓, 노란 대기 주차 구역)
      - station_north_turn = (-3.15, 3.050)  (노란 구역에서 북진 직행 후 도킹 접근 회전점, 진입선과 1.00 m 이격)
      - station_exit_clear = (-3.15, 3.050)  (스테이션 북측 이탈)
      - station_exit_lane  = (-1.95, 3.050)  (북측 탈출 차선, 북측 벽 0.80 m 여유, 노란 구역과 2.15 m 이격)
    """
    dx, dy, dyaw = (float(dock_pose[0]), float(dock_pose[1]), float(dock_pose[2]))
    bx, by = -math.cos(dyaw), -math.sin(dyaw)
    sx, sy = -math.sin(dyaw), math.cos(dyaw)
    north_y_cap = float(wall_y_max) - float(wall_margin_m)
    north_turn_x = dx + 0.75 * bx + 1.65 * sx
    north_turn_y = min(north_y_cap, max(2.95 if by > 0.5 else -1e9, dy + 0.75 * by + 1.65 * sy))
    exit_lane_x = dx + 0.75 * bx + 2.85 * sx
    exit_lane_y = min(north_y_cap, max(2.95 if by > 0.5 else -1e9, dy + 0.75 * by + 2.85 * sy))
    wait_x = dx - 1.05 * bx + 1.65 * sx
    wait_y = dy - 1.05 * by + 1.65 * sy
    return {
        'dock_approach': (dx + 0.75 * bx, dy + 0.75 * by),
        'undock_back': (dx + 0.55 * bx, dy + 0.55 * by),
        'station_wait': (wait_x, wait_y),
        'station_north_turn': (north_turn_x, north_turn_y),
        'station_exit_clear': (north_turn_x, north_turn_y),
        'station_exit_lane': (exit_lane_x, exit_lane_y),
    }


def station_wait_bay_pose(
    dock_pose: Tuple[float, float, float],
    wall_y_max: float = 3.85,
    wall_margin_m: float = 0.80,
) -> Tuple[float, float, float]:
    """노란 대기 주차 구역(station_wait)의 중심 좌표와 출발 방향(station_north_turn)을 향한 주차 각도를 반환한다."""
    pts = compute_station_loop_points(dock_pose, wall_y_max=wall_y_max, wall_margin_m=wall_margin_m)
    wx, wy = pts['station_wait']
    nx, ny = pts['station_north_turn']
    wait_yaw = wrap_angle(math.atan2(ny - wy, nx - wx))
    return (wx, wy, wait_yaw)


def make_station_wait_park_waypoint(wp: Waypoint) -> Waypoint:
    """스테이션 점유 중 노란 대기 구역 중앙에 반듯하게 정렬 주차하기 위한 정밀 웨이포인트를 생성한다."""
    return Waypoint(
        x=wp.x,
        y=wp.y,
        yaw_rad=wp.yaw_rad,
        align_yaw=True,
        pos_tol=0.04,
        yaw_tol=0.05,
        allow_reverse=False,
        label=wp.label,
    )


def direct_station_segment_from_inbound(
    dock_pose: Tuple[float, float, float],
    x_west: float = WEST_INBOUND_X,
) -> List[Waypoint]:
    """Y-스테이션이 비어 있을 때 노란 대기 구역을 거치지 않고 바로 도킹으로 직행하는 웨이포인트 구간을 반환한다."""
    pts = compute_station_loop_points(dock_pose)
    nt_y = pts['station_north_turn'][1]
    app_x, app_y = pts['dock_approach']
    dx, dy, dyaw = (float(dock_pose[0]), float(dock_pose[1]), float(dock_pose[2]))
    return [
        Waypoint(x_west, nt_y, math.pi, align_yaw=False, pos_tol=0.20, label='west_to_north'),
        Waypoint(app_x, app_y, dyaw, align_yaw=True, pos_tol=0.015, yaw_tol=0.02, label='dock_approach'),
        Waypoint(dx, dy, dyaw, align_yaw=True, pos_tol=0.06, yaw_tol=0.08, label='dock_final'),
    ]


def build_robot_a_to_station_route(
    harvester_xy: Tuple[float, float],
    dock_pose: Tuple[float, float, float],
    x_east: float = EAST_HEADLAND_X,
    x_west: float = WEST_INBOUND_X,
    other_loader_xy: Optional[Tuple[float, float]] = None,
) -> List[Waypoint]:
    """전방(+X) 적재 로봇 A: +X 동측 끝 탈출 -> 우회 통로 서진 -> 북측 대기 베이 -> Y-스테이션 도킹."""
    aisle_y = nearest_aisle_y(float(harvester_xy[1]))
    avoid_ys = _avoid_aisles_from_other_loader(other_loader_xy)
    bypass_y = pick_bypass_aisle_y(aisle_y, avoid_ys=avoid_ys)
    dx, dy, dyaw = (float(dock_pose[0]), float(dock_pose[1]), float(dock_pose[2]))
    pts = compute_station_loop_points(dock_pose)
    app_x, app_y = pts['dock_approach']
    nt_x, nt_y = pts['station_north_turn']
    wait_x, wait_y, wait_yaw = station_wait_bay_pose(dock_pose)
    return [
        Waypoint(x_east, aisle_y, 0.0, align_yaw=False, pos_tol=0.22, label='east_exit'),
        Waypoint(x_east, bypass_y, math.pi, align_yaw=False, pos_tol=0.22, label='east_turn_to_bypass'),
        Waypoint(x_west, bypass_y, math.pi, align_yaw=False, pos_tol=0.22, label='bypass_west'),
        Waypoint(x_west, wait_y, math.pi, align_yaw=False, pos_tol=0.20, label='west_to_wait'),
        Waypoint(wait_x, wait_y, wait_yaw, align_yaw=False, pos_tol=0.18, label='station_wait'),
        Waypoint(nt_x, nt_y, math.pi, align_yaw=False, pos_tol=0.20, label='station_north_turn'),
        Waypoint(app_x, app_y, dyaw, align_yaw=True, pos_tol=0.015, yaw_tol=0.02, label='dock_approach'),
        Waypoint(dx, dy, dyaw, align_yaw=True, pos_tol=0.06, yaw_tol=0.08, label='dock_final'),
    ]


def build_robot_a_return_route(
    harvester_xy: Tuple[float, float],
    formation_pose: Tuple[float, float, float],
    dock_pose: Tuple[float, float, float],
    x_east: float = EAST_HEADLAND_X,
    x_west: float = WEST_OUTBOUND_X,
    other_loader_xy: Optional[Tuple[float, float]] = None,
) -> List[Waypoint]:
    """전방(+X) 적재 로봇 A: 후진 이탈 -> 남측 탈출 차선(락 해제) -> 서측 하행 차선 -> 우회 통로 동진 -> 복귀."""
    aisle_y = nearest_aisle_y(float(harvester_xy[1]))
    avoid_ys = _avoid_aisles_from_other_loader(other_loader_xy)
    bypass_y = pick_bypass_aisle_y(aisle_y, avoid_ys=avoid_ys)
    dyaw = float(dock_pose[2])
    fx, fy, fyaw = (float(formation_pose[0]), float(formation_pose[1]), float(formation_pose[2]))
    pts = compute_station_loop_points(dock_pose)
    ub_x, ub_y = pts['undock_back']
    ec_x, ec_y = pts['station_exit_clear']
    el_x, el_y = pts['station_exit_lane']
    return [
        Waypoint(ub_x, ub_y, dyaw, align_yaw=False, pos_tol=0.14, allow_reverse=True, label='undock_back'),
        Waypoint(ec_x, ec_y, 0.0, align_yaw=False, pos_tol=0.20, label='station_exit_clear'),
        Waypoint(el_x, el_y, 0.0, align_yaw=False, pos_tol=0.20, label='station_exit_lane'),
        Waypoint(x_west, el_y, 0.0, align_yaw=False, pos_tol=0.22, label='west_exit_lane'),
        Waypoint(x_west, bypass_y, 0.0, align_yaw=False, pos_tol=0.22, label='west_to_bypass'),
        Waypoint(x_east, bypass_y, 0.0, align_yaw=False, pos_tol=0.22, label='bypass_east'),
        Waypoint(x_east, aisle_y, math.pi, align_yaw=False, pos_tol=0.22, label='east_enter_aisle'),
        Waypoint(fx, fy, fyaw, align_yaw=True, pos_tol=0.06, yaw_tol=0.07, label='formation_slot'),
    ]


def build_robot_b_to_station_route(
    harvester_xy: Tuple[float, float],
    dock_pose: Tuple[float, float, float],
    x_west: float = WEST_INBOUND_X,
) -> List[Waypoint]:
    """후방(-X) 적재 로봇 B: -X 직행 -> 서측 상행 차선 -> 북측 대기 베이 -> Y-스테이션 도킹."""
    aisle_y = nearest_aisle_y(float(harvester_xy[1]))
    dx, dy, dyaw = (float(dock_pose[0]), float(dock_pose[1]), float(dock_pose[2]))
    pts = compute_station_loop_points(dock_pose)
    app_x, app_y = pts['dock_approach']
    nt_x, nt_y = pts['station_north_turn']
    wait_x, wait_y, wait_yaw = station_wait_bay_pose(dock_pose)
    return [
        Waypoint(x_west, aisle_y, math.pi, align_yaw=False, pos_tol=0.22, label='west_direct_exit'),
        Waypoint(x_west, wait_y, math.pi, align_yaw=False, pos_tol=0.20, label='west_to_wait'),
        Waypoint(wait_x, wait_y, wait_yaw, align_yaw=False, pos_tol=0.18, label='station_wait'),
        Waypoint(nt_x, nt_y, math.pi, align_yaw=False, pos_tol=0.20, label='station_north_turn'),
        Waypoint(app_x, app_y, dyaw, align_yaw=True, pos_tol=0.015, yaw_tol=0.02, label='dock_approach'),
        Waypoint(dx, dy, dyaw, align_yaw=True, pos_tol=0.06, yaw_tol=0.08, label='dock_final'),
    ]


def build_robot_b_return_route(
    harvester_xy: Tuple[float, float],
    formation_pose: Tuple[float, float, float],
    dock_pose: Tuple[float, float, float],
    x_west: float = WEST_OUTBOUND_X,
) -> List[Waypoint]:
    """후방(-X) 적재 로봇 B: 후진 이탈 -> 남측 탈출 차선(락 해제) -> 서측 하행 차선 -> 수확 로봇 뒤(-X) 복귀."""
    aisle_y = nearest_aisle_y(float(harvester_xy[1]))
    dyaw = float(dock_pose[2])
    fx, fy, fyaw = (float(formation_pose[0]), float(formation_pose[1]), float(formation_pose[2]))
    pts = compute_station_loop_points(dock_pose)
    ub_x, ub_y = pts['undock_back']
    ec_x, ec_y = pts['station_exit_clear']
    el_x, el_y = pts['station_exit_lane']
    return [
        Waypoint(ub_x, ub_y, dyaw, align_yaw=False, pos_tol=0.14, allow_reverse=True, label='undock_back'),
        Waypoint(ec_x, ec_y, 0.0, align_yaw=False, pos_tol=0.20, label='station_exit_clear'),
        Waypoint(el_x, el_y, 0.0, align_yaw=False, pos_tol=0.20, label='station_exit_lane'),
        Waypoint(x_west, el_y, 0.0, align_yaw=False, pos_tol=0.22, label='west_exit_lane'),
        Waypoint(x_west, aisle_y, 0.0, align_yaw=False, pos_tol=0.22, label='west_enter_aisle'),
        Waypoint(fx, fy, fyaw, align_yaw=True, pos_tol=0.06, yaw_tol=0.07, label='formation_slot'),
    ]


def build_loader_to_station_route(
    loader_xy: Tuple[float, float],
    harvester_xy: Tuple[float, float],
    dock_pose: Tuple[float, float, float],
    x_east: float = EAST_HEADLAND_X,
    x_west: float = WEST_INBOUND_X,
    other_loader_xy: Optional[Tuple[float, float]] = None,
) -> List[Waypoint]:
    """적재 로봇(front/back)이 수확 로봇 기준 어느 쪽(+X / -X)에 있는지에 따라 무충돌 출차 경로를 자동 선택한다.

    - 수확 로봇보다 동쪽(loader_x >= harvester_x): +X 동측 우회 루프 (상대 로더 통로 동적 회피)
    - 수확 로봇보다 서쪽(loader_x <  harvester_x): -X 서측 직행 경로
    """
    if float(loader_xy[0]) >= float(harvester_xy[0]):
        return build_robot_a_to_station_route(
            harvester_xy, dock_pose, x_east=x_east, x_west=x_west,
            other_loader_xy=other_loader_xy,
        )
    return build_robot_b_to_station_route(harvester_xy, dock_pose, x_west=x_west)


def build_loader_return_route(
    harvester_xy: Tuple[float, float],
    formation_pose: Tuple[float, float, float],
    dock_pose: Tuple[float, float, float],
    x_east: float = EAST_HEADLAND_X,
    x_west: float = WEST_OUTBOUND_X,
    other_loader_xy: Optional[Tuple[float, float]] = None,
) -> List[Waypoint]:
    """복귀 목표(formation_pose)가 수확 로봇 기준 동쪽(+X)이면 동측 루프, 서쪽(-X)이면 서측 직행으로 복귀한다."""
    if float(formation_pose[0]) >= float(harvester_xy[0]):
        return build_robot_a_return_route(
            harvester_xy, formation_pose, dock_pose, x_east=x_east, x_west=x_west,
            other_loader_xy=other_loader_xy,
        )
    return build_robot_b_return_route(harvester_xy, formation_pose, dock_pose, x_west=x_west)


def traffic_priority(
    loader_id: str,
    mode: str,
    wp_label: str = '',
    station_dock_owner: Optional[str] = None,
) -> Tuple[int, int, int]:
    """교통 우선순위 튜플 (높을수록 우선 통행 -> 상호 대기 데드락 원천 차단).

    우선순위 순서:
      5: EXCHANGING / DOCKING (스테이션 작업 중)
      4: RETURNING 중 스테이션 이탈 구간 (undock_back / station_exit_clear / station_exit_lane)
      3: RETURNING 일반 복귀 주행
      2: TO_STATION 중 도킹 락 보유 (station_dock_owner == loader_id)
      1: TO_STATION 일반 진입/대기
      0: FORMATION (수확 편대 추종)
    """
    is_owner = 1 if station_dock_owner == loader_id else 0
    id_tie = 1 if loader_id == 'front' else 0
    if mode in ('EXCHANGING', 'DOCKING'):
        rank = 5
    elif mode == 'RETURNING' and wp_label in ('undock_back', 'station_exit_clear', 'station_exit_lane'):
        rank = 4
    elif mode == 'RETURNING':
        rank = 3
    elif mode == 'TO_STATION' and is_owner:
        rank = 2
    elif mode == 'TO_STATION':
        rank = 1
    else:
        rank = 0
    return (rank, is_owner, id_tie)


def apply_loader_traffic_control(
    loader_id: str,
    mode: str,
    wp_label: str,
    pose: Tuple[float, float, float],
    v_cmd: float,
    w_cmd: float,
    other_loaders: Sequence[Tuple[str, str, str, Tuple[float, float, float]]],
    harvester_pose: Optional[Tuple[float, float, float]] = None,
    station_dock_owner: Optional[str] = None,
    stop_dist_m: float = 1.35,
    slow_dist_m: float = 2.00,
    emergency_dist_m: float = 0.85,
    front_cone_deg: float = 70.0,
    emergency_cone_deg: float = 35.0,
) -> TrafficDecision:
    """매 프레임 적재 로봇 간(및 주행 중 수확 로봇 간) 근접 충돌 방지·교차로 사전 대기·우선순위 양보를 적용한다.

    규칙:
      1. EXCHANGING / DOCKING은 도킹 락으로 보호되므로 간섭하지 않는다.
      2. 서측 헤드랜드 교차로(y≈+1.92) 사전 정지선: RETURNING 로봇이 스테이션 탈출~aisle1 진입 구간
         (x in [-3.6, -0.2], y in [1.2, 2.7])을 통과 중이면, 남쪽에서 북진하는 TO_STATION 로봇은
         교차로 진입 전(y <= 0.75)에서 미리 정지 대기해 T자 교차 끼임을 원천 차단한다.
      3. 진행 방향 정면 범퍼 원뿔(±emergency_cone_deg=±35°) 안에 상대가 `emergency_dist_m`(0.85 m) 이내면
         우선순위와 무관하게 비상 정지한다 (옆구리 50~70°에 있는 로봇 때문에 우선차량까지 같이 멈추지 않게 분리).
      4. 진행 방향 원뿔(±front_cone_deg=±70°) 안에 우선순위가 높은 상대나 앞차가 있으면
         `slow_dist_m`(2.00 m)에서 감속, `stop_dist_m`(1.35 m) 이하에서 정지 대기(YIELD_STOP).
      5. 제자리 선회 중에는 실제 차체 스침 거리(0.72 m) 미만에서만 정지한다.
    """
    if mode in ('EXCHANGING', 'DOCKING'):
        return TrafficDecision(v_cmd, w_cmd, 'GO')

    x, y, yaw = (float(pose[0]), float(pose[1]), float(pose[2]))
    my_prio = traffic_priority(loader_id, mode, wp_label, station_dock_owner)
    cone_rad = math.radians(float(front_cone_deg))
    emg_cone_rad = math.radians(float(emergency_cone_deg))

    # 노란 대기 구역 진입 합류로(WEST_INBOUND_X ≈ -2.20) 정면 충돌 방지 게이트:
    # 남쪽(y=0.0)과 북쪽(y=+1.92)에서 동시에 TO_STATION 2대가 진입 차선(x=-2.20)으로 합류하면
    # 이미 합류 차선(ox < -1.80)에 진입한 차량이 노란 대기 구역(ox < -2.60)으로 빠질 때까지
    # 뒤 차량이 진입 전(x ∈ [-1.75, -0.60])에서 대기한다. 동시 도착 시에는 우선순위가 낮은 차량만 양보해 데드락을 원천 차단한다.
    if (
        mode == 'TO_STATION'
        and wp_label in ('west_direct_exit', 'bypass_west')
        and (-1.75 <= x <= -0.60)
        and v_cmd > 0.01
    ):
        for oid, omode, owp, opose in other_loaders:
            if oid == loader_id:
                continue
            ox, oy = float(opose[0]), float(opose[1])
            if omode != 'TO_STATION' or not (-0.25 <= oy <= 2.20):
                continue
            other_in_feeder = (
                (-2.60 <= ox < -1.80)
                and owp in ('west_to_north', 'west_to_wait', 'station_wait', 'west_direct_exit', 'bypass_west')
            )
            other_at_gate_higher = (
                (-1.80 <= ox <= -0.60)
                and owp in ('west_direct_exit', 'bypass_west')
                and traffic_priority(oid, omode, owp, station_dock_owner) > my_prio
            )
            if other_in_feeder or other_at_gate_higher:
                return TrafficDecision(0.0, 0.0, 'YIELD_STOP', oid, math.hypot(ox - x, oy - y))

    # 서측 헤드랜드 T자 교차로(y=+1.92) 넉넉한 사전 정지선:
    # RETURNING 로봇이 스테이션 탈출~aisle1 진입 중이면, 남쪽에서 북진(west_to_wait)하는 TO_STATION은
    # 교차로 훨씬 남쪽(y <= 0.75)에서 미리 비켜 정지해 1.5 m 이상 넉넉한 회랑을 열어 준다.
    if mode == 'TO_STATION' and wp_label == 'west_to_wait' and (-2.4 <= x <= -0.8) and (-0.25 <= y <= 0.75) and v_cmd > 0.01:
        for oid, omode, owp, opose in other_loaders:
            if oid == loader_id:
                continue
            ox, oy = float(opose[0]), float(opose[1])
            if (
                omode == 'RETURNING'
                and (-4.2 <= ox <= 0.1)
                and (1.05 <= oy <= 2.95)
                and owp in ('station_exit_clear', 'station_exit_lane', 'west_exit_lane', 'west_enter_aisle', 'formation_slot')
            ):
                return TrafficDecision(0.0, 0.0, 'YIELD_STOP', oid, math.hypot(ox - x, oy - y))

    # 검사 대상 장애물 목록: (id, prio, stationary_like, omode, (ox, oy, oyaw))
    obstacles: List[Tuple[str, Tuple[int, int, int], bool, str, Tuple[float, float, float]]] = []
    for oid, omode, owp, opose in other_loaders:
        if oid == loader_id:
            continue
        oprio = traffic_priority(oid, omode, owp, station_dock_owner)
        # 상대가 작업 중이거나 편대 정지 상태면 항상 피해서 양보
        other_blocks = omode in ('EXCHANGING', 'DOCKING', 'FORMATION')
        obstacles.append((
            oid, oprio, other_blocks, omode,
            (float(opose[0]), float(opose[1]), float(opose[2])),
        ))

    # 수확 로봇과의 충돌 방지: 스테이션 왕복 주행 중(마지막 편대 도킹 구간 제외)만 적용
    if (
        harvester_pose is not None
        and mode in ('TO_STATION', 'RETURNING')
        and wp_label not in ('formation_slot', 'east_exit', 'west_direct_exit')
    ):
        obstacles.append((
            'harvester', (6, 1, 1), True, 'FORMATION',
            (float(harvester_pose[0]), float(harvester_pose[1]), float(harvester_pose[2])),
        ))

    best_scale = 1.0
    best_action = 'GO'
    blocker_id = ''
    min_dist = float('inf')

    moving_fwd = v_cmd > 0.01
    moving_rev = v_cmd < -0.01
    turning_only = (not moving_fwd) and (not moving_rev) and abs(w_cmd) > 0.05
    motion_yaw = yaw if moving_fwd else wrap_angle(yaw + math.pi)
    cm, sm = math.cos(motion_yaw), math.sin(motion_yaw)

    for oid, oprio, other_blocks, omode, (ox, oy, oyaw) in obstacles:
        dx, dy = ox - x, oy - y
        dist = math.hypot(dx, dy)
        if dist < min_dist:
            min_dist = dist

        if dist >= slow_dist_m:
            continue

        should_yield = (oprio > my_prio) or other_blocks
        if turning_only:
            # 제자리 선회는 실제 차체 스침 거리(0.72 m) 미만에서만 정지 (앞차 선회 탈출 차단 방지)
            if dist < 0.72 and should_yield:
                return TrafficDecision(0.0, 0.0, 'YIELD_STOP', oid, dist)
            continue

        if not (moving_fwd or moving_rev):
            continue

        bearing = math.atan2(dy, dx)
        rel_ang = abs(wrap_angle(bearing - motion_yaw))
        if rel_ang > cone_rad:
            continue

        # 정지 상태(FORMATION)인 상대가 내 주행 중심선에서 측면으로 0.78 m 이상 떨어져 있으면
        # 옆 차선에 주차된 것이므로(MiR250 폭 0.58 m -> 20 cm+ 여유) 불필요하게 멈추지 않고 통과한다.
        lat_offset = abs(-sm * dx + cm * dy)
        if omode == 'FORMATION' and lat_offset >= 0.78:
            continue

        # 내가 동일 차선(lat_offset < 0.85 m)에서 상대 뒤를 따라가는 상황이면 우선순위와 무관하게 앞차에 양보
        other_to_me_ang = abs(wrap_angle(math.atan2(-dy, -dx) - oyaw))
        i_am_behind_other = (other_to_me_ang > cone_rad) and (lat_offset < 0.85)
        effective_yield = should_yield or i_am_behind_other

        # 물리 범퍼 보호: 정면 범퍼 원뿔(±35°) 바로 앞 emergency_dist_m 이내만 우선순위 무관 비상 정지
        if dist <= emergency_dist_m and rel_ang <= emg_cone_rad:
            return TrafficDecision(0.0, 0.0, 'EMERGENCY_STOP', oid, dist)

        if not effective_yield:
            continue

        if dist <= stop_dist_m:
            return TrafficDecision(0.0, 0.0, 'YIELD_STOP', oid, dist)

        span = max(1e-3, slow_dist_m - stop_dist_m)
        scale = 0.18 + 0.82 * ((dist - stop_dist_m) / span)
        if scale < best_scale:
            best_scale = scale
            best_action = 'YIELD_SLOW'
            blocker_id = oid

    if best_action == 'YIELD_SLOW':
        return TrafficDecision(v_cmd * best_scale, w_cmd, 'YIELD_SLOW', blocker_id, min_dist)
    return TrafficDecision(v_cmd, w_cmd, 'GO', '', min_dist)


def follow_waypoint_cmd(
    cur_x: float,
    cur_y: float,
    cur_yaw: float,
    wp: Waypoint,
    max_v: float = 1.35,
    max_w: float = 0.85,
) -> Tuple[float, float, bool]:
    """Turn-then-Drive 차동구동 웨이포인트 추종 명령 (v, w, arrived).

    제자리 회전 속도를 안정적으로 제한(기본 0.85 rad/s)해 캐스터 휠/차체 흔들림 없이
    방향을 정확히 맞춘 뒤 직진 주행한다.
    """
    dx, dy = wp.x - cur_x, wp.y - cur_y
    dist = math.hypot(dx, dy)
    e_final_yaw = wrap_angle(wp.yaw_rad - cur_yaw)
    in_place_w = min(max_w, 0.85)

    if dist <= wp.pos_tol:
        if not wp.align_yaw or abs(e_final_yaw) <= wp.yaw_tol:
            return 0.0, 0.0, True
        w_mag = min(in_place_w, max(0.18, 1.8 * abs(e_final_yaw)))
        return 0.0, (w_mag if e_final_yaw >= 0.0 else -w_mag), False

    heading_to_wp = math.atan2(dy, dx)
    err_fwd = wrap_angle(heading_to_wp - cur_yaw)

    if wp.allow_reverse:
        err_rev = wrap_angle(heading_to_wp + math.pi - cur_yaw)
        if abs(err_rev) < abs(err_fwd):
            if abs(err_rev) > 0.22:
                w = max(-in_place_w, min(in_place_w, 1.6 * err_rev))
                return 0.0, w, False
            v = -min(max_v, max(0.15, 1.5 * dist)) * max(0.35, math.cos(err_rev))
            w = max(-in_place_w, min(in_place_w, 1.8 * err_rev))
            return v, w, False

    # 각도 오차가 크면 안정된 속도로 제자리 선회해 방향을 먼저 정밀하게 맞춘 뒤 직진
    if abs(err_fwd) > 0.20:
        w = max(-in_place_w, min(in_place_w, 1.6 * err_fwd))
        return 0.0, w, False

    min_v = 0.04 if wp.pos_tol < 0.05 else 0.12
    v_brake = math.sqrt(2.0 * 0.65 * dist)
    v = min(max_v, v_brake, max(min_v, 1.3 * dist)) * max(0.35, math.cos(err_fwd))
    w = max(-in_place_w, min(in_place_w, 1.8 * err_fwd))
    return v, w, False


def route_clears_point(
    start_xy: Tuple[float, float],
    waypoints: Sequence[Waypoint],
    obstacle_xy: Tuple[float, float],
    min_clearance_m: float = 0.60,
) -> bool:
    """경로 선분들이 obstacle_xy(수확 로봇 등)와 최소 min_clearance_m 이상 떨어져 있는지 검증한다."""
    ox, oy = float(obstacle_xy[0]), float(obstacle_xy[1])
    pts = [(float(start_xy[0]), float(start_xy[1]))] + [(w.x, w.y) for w in waypoints]
    for (x1, y1), (x2, y2) in zip(pts, pts[1:]):
        vx, vy = x2 - x1, y2 - y1
        seg_l2 = vx * vx + vy * vy
        if seg_l2 < 1e-9:
            d = math.hypot(ox - x1, oy - y1)
        else:
            t = max(0.0, min(1.0, ((ox - x1) * vx + (oy - y1) * vy) / seg_l2))
            d = math.hypot(ox - (x1 + t * vx), oy - (y1 + t * vy))
        if d < min_clearance_m:
            return False
    return True
