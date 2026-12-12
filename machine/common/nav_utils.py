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

    def __init__(self, route: list[Waypoint], cfg: FollowerConfig | None = None, start_index: int | None = None):
        self.route = route
        self.cfg = cfg or FollowerConfig()
        # route[0] = 출발 위치. 대형 주행처럼 경로 중간에서 출발하면 start_index = 처음 향할 웨이포인트 번호
        self.i = start_index if start_index is not None else (1 if len(route) > 1 else 0)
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


# ---------------------------------------------------------------------------
# 경로 위 진행 거리(arc length)와 대형 주행 (수확 로봇 H + 전방 A + 후방 B)
# ---------------------------------------------------------------------------
class RoutePath:
    """웨이포인트 폴리라인의 진행 거리 s 계산. s = 0 은 route[0]."""

    def __init__(self, route: list[Waypoint]):
        if len(route) < 2:
            raise ValueError("웨이포인트가 2개 이상이어야 함")
        self.route = route
        self.cum = [0.0]
        for a, b in zip(route, route[1:]):
            self.cum.append(self.cum[-1] + math.hypot(b.x - a.x, b.y - a.y))

    @property
    def length(self) -> float:
        return self.cum[-1]

    def segment_of(self, s: float) -> int:
        """s 가 들어 있는 구간의 끝 웨이포인트 번호 i (구간 = route[i-1] → route[i])."""
        for i in range(1, len(self.route)):
            if s < self.cum[i] - 1e-9:
                return i
        return len(self.route) - 1

    def segment_in_aisle(self, i: int) -> bool:
        i = min(max(i, 1), len(self.route) - 1)
        return self.route[i - 1].in_aisle and self.route[i].in_aisle

    def pose_at(self, s: float) -> tuple[float, float, float]:
        """(x, y, 진행 방향 yaw)."""
        i = self.segment_of(s)
        a, b = self.route[i - 1], self.route[i]
        seg = self.cum[i] - self.cum[i - 1]
        t = 0.0 if seg < 1e-9 else min(max((s - self.cum[i - 1]) / seg, 0.0), 1.0)
        return a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, math.atan2(b.y - a.y, b.x - a.x)

    def project(self, x: float, y: float, i: int) -> float:
        """구간 i 위로 투영한 s. 지그재그에서 옆 통로로 잘못 투영되지 않게 지금 따라가는 구간만 본다."""
        i = min(max(i, 1), len(self.route) - 1)
        a, b = self.route[i - 1], self.route[i]
        dx, dy = b.x - a.x, b.y - a.y
        seg = math.hypot(dx, dy)
        if seg < 1e-9:
            return self.cum[i]
        t = ((x - a.x) * dx + (y - a.y) * dy) / seg
        return self.cum[i - 1] + min(max(t, 0.0), seg)


@dataclass
class FormationConfig:
    """대형 주행 파라미터. offsets 는 리더 중심 → 각 로봇 중심, 경로 방향 기준 (+ 앞, - 뒤)."""

    offsets: dict  # 예: {"A": +0.8625, "B": -0.8625} (통로 안 기준, robot_a_conveyor.Formation 에서 계산)
    # [m] 작업 공간(회전 구간)에서 로봇 사이를 이만큼 더 벌린다. 90° 모서리를 앞뒤로 돌 때 차체가 겹치지 않으려면
    # 두 로봇의 진행 거리 차이가 (앞 로봇 반길이 + 뒤 로봇 반폭) + (뒤 로봇 반길이 + 앞 로봇 반폭) 보다 커야 함
    # → Nova Carter + MiR250: (0.40 + 0.25) + (0.3625 + 0.29) ≈ 1.30 m, 통로 간격 0.86 m 에 0.5 m 를 더한다
    turn_extra_gap: float = 0.50
    k_leader: float = 4.0  # [1/s] 간격 오차 → 리더 속도 제한
    k_loader: float = 1.5  # [1/s] 간격 오차 → 적재 로봇 속도 보정
    speed_factor: float = 1.5  # 적재 로봇 최고 속도 = 리더 × 이 값 (늦어진 만큼 따라잡기)
    front_tol: float = 0.01  # [m] 앞 로봇과 이만큼 가까워지면 리더 감속 시작
    rear_tol: float = 0.03  # [m] 뒤 로봇이 이만큼 처지면 리더 감속 시작


class FormationCoordinator:
    """같은 경로를 진행 거리 오프셋으로 나눠 달리는 대형 (가상 연결봉).

    - 리더(H)는 RouteFollower 로 경로를 따라가되, 앞 로봇과 너무 가깝거나 뒤 로봇이 처지면 감속한다.
    - 적재 로봇(A·B)도 각자 RouteFollower 로 같은 경로를 따라가고, 속도만 목표 진행 거리(s_H + offset)에 맞춘다.
    - 간격은 리더와 그 로봇이 둘 다 통로 안 구간에 있을 때만 좁히고(offsets), 하나라도 작업 공간이면 넓힌다.
    - 간격 오차 e_n = (s_n - s_H) - offset_n. 앞 로봇이면 e<0 = 너무 가까움, 뒤 로봇이면 e<0 = 너무 처짐
      → 둘 다 e<0 이면 리더가 느려진다. 리더 속도 제한 = (그 로봇의 직전 속도) + k·(e + tol) (차량 군집 주행 방식)
    - 시작: 가장 뒤 로봇이 route[0], 나머지는 회전 구간 간격으로 앞에 선다.
    - 끝: 가장 앞 로봇이 경로 끝에 서고, 나머지는 그 뒤에 간격을 두고 선다.
    """

    def __init__(self, route: list[Waypoint], cfg: FormationConfig, leader_cfg: FollowerConfig | None = None,
                 leader: str = "H"):
        self.path = RoutePath(route)
        self.cfg = cfg
        self.leader = leader
        lc = leader_cfg or FollowerConfig()
        self.v_nom = lc.v_max
        self.names = [leader] + list(cfg.offsets)
        turn = {n: self.offset(n, in_aisle=False) for n in self.names}
        s_leader = -min(turn.values())
        self.start_s = {n: s_leader + turn[n] for n in self.names}
        if max(self.start_s.values()) > self.path.length:
            raise ValueError("경로가 대형 길이보다 짧음")
        loader_cfg = FollowerConfig(**{**lc.__dict__, "v_max": lc.v_max * cfg.speed_factor,
                                       "v_turn": lc.v_turn * cfg.speed_factor})
        self.followers = {
            n: RouteFollower(route, lc if n == leader else loader_cfg, start_index=self.path.segment_of(self.start_s[n]))
            for n in self.names
        }
        self.last_v = {n: 0.0 for n in self.names}
        self.last_cmd = {n: (1.0, 1.0) for n in self.names}  # 첫 step 전에는 done 이 아니게
        self.s = dict(self.start_s)
        self.errors = {n: 0.0 for n in cfg.offsets}

    def offset(self, name: str, in_aisle: bool) -> float:
        if name == self.leader:
            return 0.0
        off = self.cfg.offsets[name]
        return off if in_aisle else off + math.copysign(self.cfg.turn_extra_gap, off)

    def start_poses(self) -> dict:
        """{이름: (x, y, yaw)} 출발 자세."""
        return {n: self.path.pose_at(s) for n, s in self.start_s.items()}

    def in_aisle(self, name: str) -> bool:
        return self.path.segment_in_aisle(self.followers[name].i)

    @property
    def leader_in_aisle(self) -> bool:
        return self.in_aisle(self.leader)

    @property
    def done(self) -> bool:
        """가장 앞 로봇이 경로 끝에 섰고, 나머지도 간격 제한에 걸려 모두 멈춤."""
        front = max(self.names, key=lambda n: self.offset(n, True))
        return self.followers[front].done and all(abs(v) < 0.005 and abs(w) < 0.01 for v, w in self.last_cmd.values())

    def step(self, poses: dict) -> dict:
        """poses: {이름: (x, y, yaw)} → {이름: (v, w)}."""
        c = self.cfg
        for n, (x, y, _yaw) in poses.items():
            f = self.followers[n]
            self.s[n] = self.path.project(x, y, f.i)
        sh, lead_in = self.s[self.leader], self.leader_in_aisle
        self.errors = {n: (self.s[n] - sh) - self.offset(n, lead_in and self.in_aisle(n)) for n in c.offsets}

        out = {}
        x, y, yaw = poses[self.leader]
        v, w = self.followers[self.leader].step(x, y, yaw)
        for n, e in self.errors.items():
            tol = c.front_tol if c.offsets[n] > 0 else c.rear_tol
            v = min(v, max(0.0, self.last_v[n] + c.k_leader * (e + tol)))
        out[self.leader] = (v, w)
        vh = v
        for n, e in self.errors.items():
            x, y, yaw = poses[n]
            vf, wf = self.followers[n].step(x, y, yaw)
            out[n] = (min(vf, max(0.0, vh - c.k_loader * e)), wf)
        self.last_v = {n: vw[0] for n, vw in out.items()}
        self.last_cmd = out
        return out
