"""통로 주행 경로와 차동구동 추종 로직 (pxr·Isaac Sim 없이 동작 → 단위 테스트 가능).

하우스 좌표 (farm_layout 참고)
    X = 하우스 길이 방향 (베드 x=0 ~ row_length), 출입구 쪽 작업 공간 x<0, 안쪽 끝 공간 x>row_length
    Y = 폭 방향, 로봇 통로 중심 = GT json 의 aisles[*].start[1] (robot_ok=True 인 통로만)

경로
    한 통로 : 출입구 쪽 대기점 → 통로 시작 → 통로 끝
    지그재그(serpentine): 통로 끝 → 끝 공간에서 옆 통로로 이동 → 반대 방향으로 통로 주행 → … 반복
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def yaw_from_quat_wxyz(q) -> float:
    w, x, y, z = (float(v) for v in q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass
class Waypoint:
    x: float
    y: float
    in_aisle: bool  # True: 베드 사이 통로 안 구간 (직진·차선 유지), False: 작업 공간에서 이동/회전


def robot_aisles(gt_aisles: list[dict]) -> list[dict]:
    return [a for a in gt_aisles if a.get("robot_ok", True)]


def aisle_route(gt_aisles: list[dict], aisle: int | None = None, serpentine: bool = False,
                front_x: float = -1.5, back_x: float | None = None) -> list[Waypoint]:
    """주행 경로.

    aisle      : GT 의 통로 번호 (aisles[*].aisle). None 이면 로봇이 들어갈 수 있는 첫 통로
    serpentine : True 면 로봇이 들어갈 수 있는 통로를 aisle 부터 끝까지 지그재그로 전부 돈다
    front_x    : 출입구 쪽 대기·회전 지점 x
    back_x     : 안쪽 끝 공간에서 옆 통로로 옮겨 갈 때의 x (None = 통로 끝 + 0.4 m)
    """
    ok = robot_aisles(gt_aisles)
    if not ok:
        raise ValueError("로봇이 들어갈 수 있는 통로가 없음 (robot_ok=False)")
    ids = [a["aisle"] for a in ok]
    first = ids.index(aisle) if aisle is not None else 0
    seq = ok[first:] if serpentine else [ok[first]]

    route: list[Waypoint] = []
    for k, a in enumerate(seq):
        y = a["start"][1]
        x0, x1 = a["start"][0], a["end"][0]
        bx = (x1 + 0.4) if back_x is None else back_x
        forward = k % 2 == 0  # 짝수 번째: 출입구 → 안쪽, 홀수 번째: 안쪽 → 출입구
        if k == 0:
            route.append(Waypoint(front_x, y, False))
        if forward:
            route += [Waypoint(x0, y, True), Waypoint(x1, y, True), Waypoint(bx, y, False)]
        else:
            route += [Waypoint(x1, y, True), Waypoint(x0, y, True), Waypoint(front_x, y, False)]
        if k + 1 < len(seq):  # 옆 통로 입구 앞으로 이동 (작업 공간 안)
            route.append(Waypoint(route[-1].x, seq[k + 1]["start"][1], False))
    return route


@dataclass
class FollowerConfig:
    v_max: float = 0.4  # [m/s] 통로 주행 속도
    v_turn: float = 0.15  # [m/s] 작업 공간 이동 속도
    w_max: float = 0.8  # [rad/s]
    k_heading: float = 1.5  # 방향 오차 → 회전 속도
    k_lateral: float = 2.0  # 통로 안 차선(중심선) 오차 → 목표 방향 보정
    turn_in_place: float = 0.35  # [rad] 방향 오차가 이보다 크면 제자리 회전
    reach_tol: float = 0.08  # [m] 웨이포인트 도착 판정


class RouteFollower:
    """웨이포인트를 차례로 따라가는 차동구동 제어기 → (v, w) 명령."""

    def __init__(self, route: list[Waypoint], cfg: FollowerConfig | None = None):
        self.route = route
        self.cfg = cfg or FollowerConfig()
        self.i = 1 if len(route) > 1 else 0  # route[0] = 출발 위치
        self.max_lateral_err = 0.0  # 통로 안에서의 최대 중심선 이탈 [m]

    @property
    def done(self) -> bool:
        return self.i >= len(self.route)

    def step(self, x: float, y: float, yaw: float) -> tuple[float, float]:
        c = self.cfg
        while not self.done:
            t = self.route[self.i]
            if math.hypot(t.x - x, t.y - y) > c.reach_tol:
                break
            self.i += 1
        if self.done:
            return 0.0, 0.0
        t = self.route[self.i]
        prev = self.route[self.i - 1]
        dx, dy = t.x - x, t.y - y
        dist = math.hypot(dx, dy)
        target_yaw = math.atan2(dy, dx)

        if t.in_aisle and prev.in_aisle:
            # 통로 안: 중심선(prev→t, X 방향) 유지. 옆으로 벗어난 만큼 목표 방향을 중심선 쪽으로 꺾는다
            seg = math.atan2(t.y - prev.y, t.x - prev.x)
            lat = -(x - prev.x) * math.sin(seg) + (y - prev.y) * math.cos(seg)  # 왼쪽 +
            self.max_lateral_err = max(self.max_lateral_err, abs(lat))
            target_yaw = seg - math.atan(c.k_lateral * lat)

        err = wrap_angle(target_yaw - yaw)
        w = max(-c.w_max, min(c.w_max, c.k_heading * err))
        if abs(err) > c.turn_in_place:
            return 0.0, w
        v_cap = c.v_max if (t.in_aisle and prev.in_aisle) else c.v_turn
        v = min(v_cap, 0.8 * dist + 0.05) * math.cos(err)
        return max(0.0, v), w
