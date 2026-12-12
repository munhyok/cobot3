"""Y자 상자 교환대의 치수·배치 (numpy 만 사용, pxr/Isaac 불필요).

구조 (위에서 본 모습, 교환대 좌표계)

        빈 상자 in (가지 B, +Y)          찬 상자 out (가지 A, -Y)
              B_store                          A_out
                 \\                             /
               B_feed                         /
                   \\         [쐐기]          /
                    \\_______ 분기 패드 _____/
                             |  J  |
                             | 줄기 |          ← 양방향 벨트
                             |_____|
                     ─────── 도킹 지점 (원점) ───────
                             [적재 로봇 덱 벨트 + 스토퍼]

좌표계: 원점 = 도킹 지점(바닥), +X = 로봇에서 교환대 안쪽으로, +Y = 왼쪽, +Z = 위.
    적재 로봇은 x < 0 에 정면으로 도킹한다. 상자는 긴 변(600)이 X 방향이다.

핵심 규칙
    - 분기점에 움직이는 칸막이가 없다. 분기 패드의 **표면 속도 방향**만 바꾼다
      (+X / -X / 가지 A 방향 / 가지 B 에서 오는 방향).
    - 상자는 교환대 안에서 **회전하지 않는다**. 가지 위에서도 줄기와 같은 방향을 유지한 채 비스듬히 이동한다.
      그래서 가지 폭은 '돌지 않은 상자'가 지나갈 수 있게 넓다 (branch_width).
      → 빈 상자가 로봇으로 돌아올 때 yaw 가 그대로라서 위치 맞추기가 쉽다.
    - 로봇 위 정위치: 덱 벨트가 상자를 스토퍼에 밀어붙이고(X), 가이드가 좌우(Y)·yaw 를 잡는다.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np


@dataclass
class YStationConfig:
    # --- 상자 (팀 결정: 600 × 400 × 100) ---
    crate: tuple = (0.60, 0.40, 0.10)  # (X = 이송 방향, Y, 높이)
    crate_mass: float = 1.5  # [kg] 빈 상자
    # --- 공통 ---
    lane_z: float = 0.50  # 벨트 윗면 높이 = 적재 로봇 덱 높이 (MiR250 0.30 + 모듈 0.20)
    lane_width: float = 0.44  # 줄기·덱 가이드 사이 폭 (상자 400 + 양쪽 20)
    side_margin: float = 0.02  # 가지에서 상자와 벽 사이 여유 (한쪽)
    belt_speed: float = 0.25  # [m/s]
    wall_h: float = 0.05
    wall_t: float = 0.008
    # --- Y 형상 ---
    branch_angle_deg: float = 30.0  # 줄기 축에서 가지가 벌어진 각도 (한쪽)
    dock_gap: float = 0.01  # 로봇 덱 끝 ~ 줄기 벨트 사이 틈
    stem_len: float = 0.90
    junction_offset: float = 0.35  # 패드 입구 ~ 분기점 J (상자 반 길이 + 여유: 상자가 패드에 다 올라온 뒤 꺾음)
    a_len: float = 1.60  # 가지 A (찬 상자 적재) 벨트 길이
    b_feed_len: float = 0.80  # 가지 B 공급 벨트 (패드 쪽, 상자 1개 대기)
    b_store_len: float = 1.60  # 가지 B 저장 벨트 (빈 상자 대기열)
    n_empty: int = 3  # 처음에 놓는 빈 상자 수
    # --- 적재 로봇 (자리표시자: 덱 벨트 1개 + 가이드 + 스토퍼) ---
    robot_len: float = 0.80  # MiR250
    robot_wid: float = 0.58
    crate_rest_x: float | None = None  # 로봇 위 상자 중심 X (None = 덱 가운데)
    # --- 정위치 판정 ---
    seat_tol_xy: float = 0.005  # [m]
    seat_tol_yaw_deg: float = 1.0
    seat_dwell_s: float = 0.3  # 스토퍼에 밀어붙이는 시간
    seat_retries: int = 2


@dataclass
class Belt:
    """벨트 1개. 사각형이면 center/yaw/length/width, 분기 패드는 polygon (반시계 꼭짓점)."""

    name: str
    center: tuple
    yaw_deg: float
    length: float
    width: float
    polygon: list | None = None

    @property
    def axis(self) -> np.ndarray:
        a = np.deg2rad(self.yaw_deg)
        return np.array([np.cos(a), np.sin(a)])

    def contains(self, pts: np.ndarray) -> np.ndarray:
        pts = np.atleast_2d(pts)
        if self.polygon is not None:
            return _in_polygon(pts, np.asarray(self.polygon))
        d = pts - np.asarray(self.center)
        ax = self.axis
        along, across = d @ ax, d @ np.array([-ax[1], ax[0]])
        return (np.abs(along) <= self.length / 2) & (np.abs(across) <= self.width / 2)


def _in_polygon(pts: np.ndarray, poly: np.ndarray) -> np.ndarray:
    """점이 다각형 안에 있는지 (반직선 교차 수)."""
    x, y = pts[:, 0], pts[:, 1]
    inside = np.zeros(len(pts), bool)
    n = len(poly)
    for i in range(n):
        x0, y0 = poly[i]
        x1, y1 = poly[(i + 1) % n]
        if y0 == y1:
            continue
        cross = ((y0 > y) != (y1 > y)) & (x < (x1 - x0) * (y - y0) / (y1 - y0) + x0)
        inside ^= cross
    return inside


@dataclass
class YStationLayout:
    cfg: YStationConfig = field(default_factory=YStationConfig)

    def __post_init__(self):
        c = self.cfg
        th = np.deg2rad(c.branch_angle_deg)
        co, si = np.cos(th), np.sin(th)
        cx, cy, _ = c.crate
        self.u_a = np.array([co, -si])  # 가지 A 방향 (찬 상자가 나가는 쪽, -Y)
        self.u_b = np.array([co, si])  # 가지 B 방향 (패드 → 저장 쪽, +Y)
        self.branch_width = cy * co + cx * si + 2 * c.side_margin  # 돌지 않은 상자가 지나가는 폭
        self.crate_ext = cx * co + cy * si  # 돌지 않은 상자가 가지 방향으로 차지하는 길이
        self.pitch = self.crate_ext + 0.03  # 가지 위 상자 간격
        self.pad_x0 = c.dock_gap + c.stem_len
        self.J = np.array([self.pad_x0 + c.junction_offset, 0.0])  # 분기점: 여기서 속도 방향을 바꾼다
        self.s_apex = (self.branch_width / 2) / np.tan(th)  # 두 가지 안쪽 벽이 만나는 곳 (쐐기 끝)
        self.s_b0 = self.s_apex + 0.05  # 가지 벨트 시작 (J 에서 가지 방향 거리)
        self.s_a_end = self.s_b0 + c.a_len
        self.s_b_end = self.s_b0 + c.b_feed_len + c.b_store_len
        self.s_feed = self.s_b0 + self.crate_ext / 2 + 0.03  # 공급 대기 위치 (상자 중심)
        self.rest_x = c.crate_rest_x if c.crate_rest_x is not None else -c.robot_len / 2
        self.stopper_x = self.rest_x - cx / 2  # 스토퍼 면 (상자 뒷면이 닿는 곳)
        self._build_belts()
        self._build_walls()

    # ----- 가지 좌표 -----
    def _dirs(self, branch: str):
        u = self.u_a if branch == "A" else self.u_b
        n_out = np.array([-abs(u[1]), np.sign(u[1]) * u[0]])  # 가지 바깥쪽 법선. A: (-sin, -cos), B: (-sin, +cos)
        return u, n_out

    def branch_point(self, branch: str, s: float, lateral: float = 0.0) -> np.ndarray:
        """J 에서 가지 방향으로 s, 가지 바깥쪽으로 lateral 떨어진 점."""
        u, n_out = self._dirs(branch)
        return self.J + s * u + lateral * n_out

    def branch_s(self, branch: str, pos) -> float:
        u, _ = self._dirs(branch)
        return float((np.asarray(pos, float)[:2] - self.J) @ u)

    def branch_lateral(self, branch: str, pos) -> float:
        _, n_out = self._dirs(branch)
        return float((np.asarray(pos, float)[:2] - self.J) @ n_out)

    # ----- 대기 위치 -----
    def a_park_s(self, k: int) -> float:
        """가지 A 에서 k 번째(0 = 맨 끝) 찬 상자가 서는 위치."""
        return self.s_a_end - self.crate_ext / 2 - 0.01 - k * self.pitch

    @property
    def a_capacity(self) -> int:
        k = 0
        while self.a_park_s(k) - self.crate_ext / 2 >= self.s_b0:
            k += 1
        return k

    def b_queue_s(self, k: int) -> float:
        """가지 B 에서 k 번째(0 = 공급 대기) 빈 상자 위치. 간격 = 공급 벨트 길이."""
        return self.s_feed + k * self.cfg.b_feed_len

    @property
    def b_capacity(self) -> int:
        k = 0
        while self.b_queue_s(k) + self.crate_ext / 2 <= self.s_b_end:
            k += 1
        return k

    # ----- 벨트 -----
    def _build_belts(self):
        c = self.cfg
        ang = c.branch_angle_deg
        th = np.deg2rad(ang)
        half = self.branch_width / 2
        w = self.branch_width - 0.01

        def rect(name, s0, length, branch):
            ctr = self.branch_point(branch, s0 + length / 2)
            return Belt(name, tuple(map(float, ctr)), -ang if branch == "A" else ang, length, w)

        # 무릎점: 줄기 가이드(y = ±lane_width/2) 연장선과 가지 바깥벽이 만나는 곳
        k_s = -(half * np.cos(th) - c.lane_width / 2) / np.sin(th)
        knee_a = self.branch_point("A", k_s, half)
        if knee_a[0] < self.pad_x0:
            knee_a = np.array([self.pad_x0, -c.lane_width / 2])
        self.knee_a, self.knee_b = knee_a, knee_a * np.array([1.0, -1.0])
        self.apex = self.branch_point("A", self.s_apex, -half) * np.array([1.0, 0.0])  # 쐐기 끝 (y = 0)
        # 분기 패드 다각형 (반시계): 줄기 입구 → 무릎 → 가지 A 시작선 → 쐐기 끝 → 가지 B 시작선 → 무릎 → 입구
        poly = [
            (self.pad_x0, -c.lane_width / 2),
            self.knee_a,
            self.branch_point("A", self.s_b0, half),
            self.branch_point("A", self.s_b0, -half),
            self.apex,
            self.branch_point("B", self.s_b0, -half),
            self.branch_point("B", self.s_b0, half),
            self.knee_b,
            (self.pad_x0, c.lane_width / 2),
        ]
        self.belts = {
            "deck": Belt("deck", (-c.robot_len / 2, 0.0), 0.0, c.robot_len, c.lane_width - 0.004),
            "stem": Belt("stem", (c.dock_gap + c.stem_len / 2, 0.0), 0.0, c.stem_len, c.lane_width - 0.004),
            "pad": Belt("pad", tuple(map(float, self.J)), 0.0, 0.0, 0.0, polygon=[tuple(map(float, p)) for p in poly]),
            "a_out": rect("a_out", self.s_b0, c.a_len, "A"),
            "b_feed": rect("b_feed", self.s_b0, c.b_feed_len, "B"),
            "b_store": rect("b_store", self.s_b0 + c.b_feed_len, c.b_store_len, "B"),
        }

    # ----- 벽 (고정 가이드) -----
    def _build_walls(self):
        c = self.cfg
        lw, half, t = c.lane_width / 2, self.branch_width / 2, c.wall_t
        flare, fl = 0.015, 0.10  # 입구 깔때기: 10 cm 구간에서 한쪽 15 mm 벌어짐
        off = half + t / 2
        walls = []
        for sgn, br, knee, s_end in ((-1, "A", self.knee_a, self.s_a_end), (+1, "B", self.knee_b, self.s_b_end)):
            y = sgn * (lw + t / 2)
            walls += [
                (f"stem_flare_{br}", (c.dock_gap, sgn * (lw + flare + t / 2)), (c.dock_gap + fl, y)),
                (f"stem_guide_{br}", (c.dock_gap + fl, y), (float(knee[0]), y)),
                (f"{br}_outer", (float(knee[0]), y), self.branch_point(br, s_end, off)),
                (f"{br}_inner", self.apex, self.branch_point(br, s_end, -off)),
                (f"{br}_end", self.branch_point(br, s_end + t / 2, off), self.branch_point(br, s_end + t / 2, -off)),
                (f"deck_flare_{br}", (-c.dock_gap, sgn * (lw + flare + t / 2)), (-c.dock_gap - fl, y)),
                (f"deck_guide_{br}", (-c.dock_gap - fl, y), (-c.robot_len, y)),
            ]
        self.walls = [{"name": n, "p0": [float(v) for v in p0], "p1": [float(v) for v in p1]} for n, p0, p1 in walls]
        self.stopper = {"name": "stopper", "p0": [self.stopper_x - t / 2, -lw], "p1": [self.stopper_x - t / 2, lw]}

    # ----- 허용 영역 (상자 발자국이 항상 이 안에 있어야 한다) -----
    def inside_corridor(self, pts: np.ndarray, tol: float = 1e-6) -> np.ndarray:
        pts = np.atleast_2d(np.asarray(pts, float))
        c = self.cfg
        ok = (pts[:, 0] >= self.stopper_x - tol) & (pts[:, 0] <= self.pad_x0 + tol) & (np.abs(pts[:, 1]) <= c.lane_width / 2 + tol)
        ok |= self.belts["pad"].contains(pts)
        for br, s_end in (("A", self.s_a_end), ("B", self.s_b_end)):
            u, n_out = self._dirs(br)
            d = pts - self.J
            along, across = d @ u, d @ n_out
            # 가지 통로는 쐐기 끝(s_apex)부터가 아니라 무릎부터 이어진다 → 패드와 겹치는 구간 포함
            ok |= (along >= -0.5) & (along <= s_end + tol) & (np.abs(across) <= self.branch_width / 2 + tol) & (pts[:, 0] >= self.pad_x0 - tol)
        return ok

    def crate_corners(self, pos, yaw_deg: float = 0.0) -> np.ndarray:
        cx, cy, _ = self.cfg.crate
        a = np.deg2rad(yaw_deg)
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        local = np.array([[cx / 2, cy / 2], [cx / 2, -cy / 2], [-cx / 2, -cy / 2], [-cx / 2, cy / 2]])
        return np.asarray(pos, float)[:2] + local @ R.T

    # ----- 요약 -----
    def footprint(self) -> dict:
        pts = [p for b in self.belts.values() for p in (b.polygon or [])]
        for br, s_end in (("A", self.s_a_end), ("B", self.s_b_end)):
            pts += [tuple(self.branch_point(br, s_end, o)) for o in (-self.branch_width / 2, self.branch_width / 2)]
        pts = np.array(pts)
        return {"depth_m": float(pts[:, 0].max()), "width_m": float(pts[:, 1].max() - pts[:, 1].min())}

    def to_dict(self) -> dict:
        return {
            "config": asdict(self.cfg),
            "J": self.J.tolist(),
            "branch_width": float(self.branch_width),
            "crate_pitch": float(self.pitch),
            "rest_pos": [float(self.rest_x), 0.0],
            "a_capacity": self.a_capacity,
            "b_capacity": self.b_capacity,
            "a_park": [self.branch_point("A", self.a_park_s(k)).tolist() for k in range(self.a_capacity)],
            "b_queue": [self.branch_point("B", self.b_queue_s(k)).tolist() for k in range(self.b_capacity)],
            "belts": {n: {"center": list(b.center), "yaw_deg": b.yaw_deg, "length": b.length, "width": b.width,
                          "polygon": b.polygon} for n, b in self.belts.items()},
            "walls": self.walls + [self.stopper],
            "footprint": self.footprint(),
        }
