"""적재 로봇(A: 전방 +X 우회 루프, B: 후방 -X 직행) 무충돌 웨이포인트 경로 생성 및 추종 제어 모듈.

4베드 1.30m 온실 좌표계 (taewon nav_waypoints_4bed_130cm.yaml 실측):
  - 통로 1 (북측): y = +1.92
  - 통로 2 (중앙 우회로): y = 0.00 (폭 1.65 m)
  - 통로 3 (남측): y = -1.92
  - 동측 헤드랜드 회차로: x = +5.85 (베드 끝 x=5.00 + 0.85 m 여유)
  - 서측 헤드랜드 회차로: x = -1.80 (베드 시작 x=0.00 - 1.80 m 여유)
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import List, Sequence, Tuple

AISLE_YS = (-1.92, 0.0, 1.92)
EAST_HEADLAND_X = 5.85
WEST_HEADLAND_X = -1.80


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


def wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def nearest_aisle_y(y: float) -> float:
    return min(AISLE_YS, key=lambda ay: abs(y - ay))


def pick_bypass_aisle_y(occupied_aisle_y: float) -> float:
    """수확 로봇이 점유 중인 통로와 겹치지 않는 우회 통로 Y를 고른다."""
    if abs(occupied_aisle_y) > 0.9:
        return 0.0
    return 1.92


def build_robot_a_to_station_route(
    harvester_xy: Tuple[float, float],
    dock_pose: Tuple[float, float, float],
    x_east: float = EAST_HEADLAND_X,
    x_west: float = WEST_HEADLAND_X,
) -> List[Waypoint]:
    """전방(+X) 적재 로봇 A: +X 동측 끝 탈출 -> 우회 통로 서진 -> Y-스테이션 도킹."""
    aisle_y = nearest_aisle_y(float(harvester_xy[1]))
    bypass_y = pick_bypass_aisle_y(aisle_y)
    dx, dy, dyaw = (float(dock_pose[0]), float(dock_pose[1]), float(dock_pose[2]))
    # 도킹 방향(dyaw)의 뒤쪽(-cos, -sin) 0.75 m 지점이 도킹 진입 정렬점 (팀원 ±3 mm 1회 직진 도킹 여유 확보)
    app_x = dx - 0.75 * math.cos(dyaw)
    app_y = dy - 0.75 * math.sin(dyaw)
    return [
        Waypoint(x_east, aisle_y, 0.0, align_yaw=False, pos_tol=0.22, label='east_exit'),
        Waypoint(x_east, bypass_y, math.pi, align_yaw=False, pos_tol=0.22, label='east_turn_to_bypass'),
        Waypoint(x_west, bypass_y, math.pi, align_yaw=False, pos_tol=0.22, label='bypass_west'),
        Waypoint(x_west, app_y, math.pi, align_yaw=False, pos_tol=0.22, label='west_clear_station'),
        Waypoint(app_x, app_y, dyaw, align_yaw=True, pos_tol=0.015, yaw_tol=0.02, label='dock_approach'),
        Waypoint(dx, dy, dyaw, align_yaw=True, pos_tol=0.06, yaw_tol=0.08, label='dock_final'),
    ]


def build_robot_a_return_route(
    harvester_xy: Tuple[float, float],
    formation_pose: Tuple[float, float, float],
    dock_pose: Tuple[float, float, float],
    x_east: float = EAST_HEADLAND_X,
    x_west: float = WEST_HEADLAND_X,
) -> List[Waypoint]:
    """전방(+X) 적재 로봇 A: 도킹 후진 이탈 -> 우회 통로 동진 -> 동측 끝 -> 수확 로봇 앞(+X) 복귀."""
    aisle_y = nearest_aisle_y(float(harvester_xy[1]))
    bypass_y = pick_bypass_aisle_y(aisle_y)
    dx, dy, dyaw = (float(dock_pose[0]), float(dock_pose[1]), float(dock_pose[2]))
    fx, fy, fyaw = (float(formation_pose[0]), float(formation_pose[1]), float(formation_pose[2]))
    app_x = dx - 0.55 * math.cos(dyaw)
    app_y = dy - 0.55 * math.sin(dyaw)
    return [
        Waypoint(app_x, app_y, dyaw, align_yaw=False, pos_tol=0.14, allow_reverse=True, label='undock_back'),
        Waypoint(x_west, app_y, 0.0, align_yaw=False, pos_tol=0.22, label='west_clear_station'),
        Waypoint(x_west, bypass_y, 0.0, align_yaw=False, pos_tol=0.22, label='west_to_bypass'),
        Waypoint(x_east, bypass_y, 0.0, align_yaw=False, pos_tol=0.22, label='bypass_east'),
        Waypoint(x_east, aisle_y, math.pi, align_yaw=False, pos_tol=0.22, label='east_enter_aisle'),
        Waypoint(fx, fy, fyaw, align_yaw=True, pos_tol=0.06, yaw_tol=0.07, label='formation_slot'),
    ]


def build_robot_b_to_station_route(
    harvester_xy: Tuple[float, float],
    dock_pose: Tuple[float, float, float],
    x_west: float = WEST_HEADLAND_X,
) -> List[Waypoint]:
    """후방(-X) 적재 로봇 B (2대 확장용): 수확 로봇 뒤에서 -X 직행 -> Y-스테이션 도킹."""
    aisle_y = nearest_aisle_y(float(harvester_xy[1]))
    dx, dy, dyaw = (float(dock_pose[0]), float(dock_pose[1]), float(dock_pose[2]))
    app_x = dx - 0.75 * math.cos(dyaw)
    app_y = dy - 0.75 * math.sin(dyaw)
    return [
        Waypoint(x_west, aisle_y, math.pi, align_yaw=False, pos_tol=0.22, label='west_direct_exit'),
        Waypoint(x_west, app_y, math.pi, align_yaw=False, pos_tol=0.22, label='west_clear_station'),
        Waypoint(app_x, app_y, dyaw, align_yaw=True, pos_tol=0.015, yaw_tol=0.02, label='dock_approach'),
        Waypoint(dx, dy, dyaw, align_yaw=True, pos_tol=0.06, yaw_tol=0.08, label='dock_final'),
    ]


def build_robot_b_return_route(
    harvester_xy: Tuple[float, float],
    formation_pose: Tuple[float, float, float],
    dock_pose: Tuple[float, float, float],
    x_west: float = WEST_HEADLAND_X,
) -> List[Waypoint]:
    """후방(-X) 적재 로봇 B (2대 확장용): 도킹 후진 이탈 -> 서측 끝 -> 수확 로봇 뒤(-X) 복귀."""
    aisle_y = nearest_aisle_y(float(harvester_xy[1]))
    dx, dy, dyaw = (float(dock_pose[0]), float(dock_pose[1]), float(dock_pose[2]))
    fx, fy, fyaw = (float(formation_pose[0]), float(formation_pose[1]), float(formation_pose[2]))
    app_x = dx - 0.55 * math.cos(dyaw)
    app_y = dy - 0.55 * math.sin(dyaw)
    return [
        Waypoint(app_x, app_y, dyaw, align_yaw=False, pos_tol=0.14, allow_reverse=True, label='undock_back'),
        Waypoint(x_west, app_y, 0.0, align_yaw=False, pos_tol=0.22, label='west_clear_station'),
        Waypoint(x_west, aisle_y, 0.0, align_yaw=False, pos_tol=0.22, label='west_enter_aisle'),
        Waypoint(fx, fy, fyaw, align_yaw=True, pos_tol=0.06, yaw_tol=0.07, label='formation_slot'),
    ]


def build_loader_to_station_route(
    loader_xy: Tuple[float, float],
    harvester_xy: Tuple[float, float],
    dock_pose: Tuple[float, float, float],
    x_east: float = EAST_HEADLAND_X,
    x_west: float = WEST_HEADLAND_X,
) -> List[Waypoint]:
    """적재 로봇(front/back)이 수확 로봇 기준 어느 쪽(+X / -X)에 있는지에 따라 무충돌 출차 경로를 자동 선택한다.

    - 수확 로봇보다 동쪽(loader_x >= harvester_x): +X 동측 우회 루프
    - 수확 로봇보다 서쪽(loader_x <  harvester_x): -X 서측 직행 경로
    """
    if float(loader_xy[0]) >= float(harvester_xy[0]):
        return build_robot_a_to_station_route(harvester_xy, dock_pose, x_east=x_east, x_west=x_west)
    return build_robot_b_to_station_route(harvester_xy, dock_pose, x_west=x_west)


def build_loader_return_route(
    harvester_xy: Tuple[float, float],
    formation_pose: Tuple[float, float, float],
    dock_pose: Tuple[float, float, float],
    x_east: float = EAST_HEADLAND_X,
    x_west: float = WEST_HEADLAND_X,
) -> List[Waypoint]:
    """복귀 목표(formation_pose)가 수확 로봇 기준 동쪽(+X)이면 동측 루프, 서쪽(-X)이면 서측 직행으로 복귀한다."""
    if float(formation_pose[0]) >= float(harvester_xy[0]):
        return build_robot_a_return_route(
            harvester_xy, formation_pose, dock_pose, x_east=x_east, x_west=x_west
        )
    return build_robot_b_return_route(harvester_xy, formation_pose, dock_pose, x_west=x_west)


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
    """경로 선분들이 obstacle_xy(수확 로봇)와 최소 min_clearance_m 이상 떨어져 있는지 검증한다."""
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
