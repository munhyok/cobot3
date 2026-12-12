"""Y자 상자 교환대의 치수·배치 (numpy 만 사용, pxr/Isaac 불필요).

구조 (위에서 본 모습, 교환대 좌표계)

        빈 상자 in (가지 B, +Y)          찬 상자 out (가지 A, -Y)
              B_store                          A_out
                 \\                             /
               B_feed                         /
                   \\         [쐐기]          /
                    ⌒⌒⌒⌒ 분기 패드(곡선) ⌒⌒⌒⌒
                             |  J  |
                             | 줄기 |          ← 양방향 벨트
                             |_____|
                     ─────── 도킹 지점 (원점) ───────
                             [적재 로봇 덱 벨트 + 스토퍼]

좌표계: 원점 = 도킹 지점(바닥), +X = 로봇에서 교환대 안쪽으로, +Y = 왼쪽, +Z = 위.
    적재 로봇은 x < 0 에 정면으로 도킹한다. 상자는 긴 변(600)이 벨트 진행 방향이다.

핵심 규칙
    - 상자는 **어디서든 벨트 방향과 나란하다.** 분기 패드는 곡선 구간이라서, 상자가 원호를 따라
      가지 각도만큼 돈 뒤 가지 벨트로 넘어간다 (곡선 컨베이어와 같은 움직임).
    - 분기점에 움직이는 칸막이가 없다. 분기 패드의 **표면 속도장**만 바꾼다:
      직진(+X/-X) / 가지 A 쪽 원호 / 가지 B 쪽 원호 / 가지 방향 직진.
      원호 = 회전 중심 C 에 대한 회전 속도장 (선속도 + 각속도 한 쌍으로 표현).
    - 로봇 위 정위치: 덱 벨트가 상자를 스토퍼에 밀어붙이고(X), 가이드가 좌우(Y)·yaw 를 잡는다.

가지 경로 좌표 (branch, s, lat)
    s   : 분기점 J 에서 가지 중심선을 따라 잰 거리. 0 ~ arc_len 은 원호, 그 뒤는 직선
    lat : 중심선에서 Y자 바깥쪽(쐐기 반대쪽)으로 떨어진 거리
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np


@dataclass
class YStationConfig:
    # --- 상자 (팀 결정: 600 × 400 × 100) ---
    crate: tuple = (0.60, 0.40, 0.10)  # (진행 방향, 폭, 높이)
    crate_mass: float = 1.5  # [kg] 빈 상자
    # --- 공통 ---
    lane_z: float = 0.50  # 벨트 윗면 높이 = 적재 로봇 덱 높이 (MiR250 0.30 + 모듈 0.20)
    lane_width: float = 0.44  # 가이드 사이 폭 (상자 400 + 양쪽 20). 줄기·가지·덱 모두 같다
    belt_speed: float = 0.25  # [m/s]
    wall_h: float = 0.05
    wall_t: float = 0.008
    # --- Y 형상 ---
    branch_angle_deg: float = 30.0  # 줄기 축에서 가지가 벌어진 각도 (한쪽)
    curve_radius: float = 1.0  # 분기 곡선의 중심선 반경
    curve_margin: float = 0.025  # 곡선 구간에서 한쪽 폭 여유 추가 (상자가 돌 때 뒤 모서리가 바깥으로 ~17 mm 나감)
    dock_gap: float = 0.01  # 로봇 덱 끝 ~ 줄기 벨트 사이 틈
    stem_len: float = 0.90
    junction_offset: float = 0.35  # 패드 입구 ~ 분기점 J (상자가 패드에 다 올라온 뒤 돌기 시작)
    branch_lead: float = 0.35  # 원호 끝 ~ 가지 벨트 시작 (상자가 다 돈 뒤 가지 벨트에 올라감)
    a_len: float = 1.35  # 가지 A (찬 상자 적재) 벨트 길이
    b_feed_len: float = 0.70  # 가지 B 공급 벨트 (패드 쪽, 상자 1개 대기)
    b_store_len: float = 1.40  # 가지 B 저장 벨트 (빈 상자 대기열)
    crate_gap: float = 0.05  # 가지 위 상자 사이 간격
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
    """벨트 1개. 사각형이면 center/yaw/length/width, 분기 패드는 polygon (반시계 꼭짓점, center = 기준점 J)."""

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
        inside ^= ((y0 > y) != (y1 > y)) & (x < (x1 - x0) * (y - y0) / (y1 - y0) + x0)
    return inside


@dataclass
class YStationLayout:
    cfg: YStationConfig = field(default_factory=YStationConfig)

    def __post_init__(self):
        c = self.cfg
        self.theta = np.deg2rad(c.branch_angle_deg)
        self.arc_len = c.curve_radius * self.theta
        self.pad_x0 = c.dock_gap + c.stem_len
        self.J = np.array([self.pad_x0 + c.junction_offset, 0.0])  # 분기점: 여기서부터 원호
        self.pitch = c.crate[0] + c.crate_gap  # 가지 위 상자 중심 간격
        self.s_b0 = self.arc_len + c.branch_lead  # 가지 벨트 시작
        self.s_a_end = self.s_b0 + c.a_len
        self.s_b_end = self.s_b0 + c.b_feed_len + c.b_store_len
        self.s_feed = self.s_b0 + c.crate[0] / 2 + 0.03  # 공급 대기 위치 (상자 중심)
        self.rest_x = c.crate_rest_x if c.crate_rest_x is not None else -c.robot_len / 2
        self.stopper_x = self.rest_x - c.crate[0] / 2  # 스토퍼 면 (상자 뒷면이 닿는 곳)
        self._build_belts()
        self._build_walls()

    # ----- 가지 경로 -----
    @staticmethod
    def sign(branch: str) -> int:
        return -1 if branch == "A" else +1  # A = -Y (찬 상자 out), B = +Y (빈 상자 in)

    def curve_center(self, branch: str) -> np.ndarray:
        return self.J + np.array([0.0, self.sign(branch) * self.cfg.curve_radius])

    def branch_dir(self, branch: str) -> np.ndarray:
        return np.array([np.cos(self.theta), self.sign(branch) * np.sin(self.theta)])

    def path_point(self, branch: str, s: float, lat: float = 0.0) -> np.ndarray:
        sg, R = self.sign(branch), self.cfg.curve_radius
        if s <= self.arc_len:
            phi = s / R
            return self.curve_center(branch) + (R - lat) * np.array([np.sin(phi), -sg * np.cos(phi)])
        u = self.branch_dir(branch)
        n_out = sg * np.array([-u[1], u[0]])
        end = self.curve_center(branch) + R * np.array([np.sin(self.theta), -sg * np.cos(self.theta)])
        return end + (s - self.arc_len) * u + lat * n_out

    def path_yaw_deg(self, branch: str, s: float) -> float:
        """경로 위 s 에서 벨트(=상자) 방향."""
        return float(np.rad2deg(self.sign(branch) * min(max(s, 0.0), self.arc_len) / self.cfg.curve_radius))

    def path_coords(self, branch: str, pos) -> tuple[float, float]:
        """점 → (s, lat). 원호 끝을 지났으면 직선 구간으로 계산."""
        sg, R = self.sign(branch), self.cfg.curve_radius
        p = np.asarray(pos, float)[:2]
        u = self.branch_dir(branch)
        end = self.path_point(branch, self.arc_len)
        t = float((p - end) @ u)
        if t >= 0:
            return self.arc_len + t, float((p - end) @ (sg * np.array([-u[1], u[0]])))
        d = p - self.curve_center(branch)
        phi = np.arctan2(d[0], -sg * d[1])
        return float(R * phi), float(R - np.linalg.norm(d))

    def path_s(self, branch: str, pos) -> float:
        return self.path_coords(branch, pos)[0]

    # ----- 대기 위치 -----
    def a_park_s(self, k: int) -> float:
        """가지 A 에서 k 번째(0 = 맨 끝) 찬 상자가 서는 위치."""
        return self.s_a_end - self.cfg.crate[0] / 2 - 0.02 - k * self.pitch

    @property
    def a_capacity(self) -> int:
        k = 0
        while self.a_park_s(k) - self.cfg.crate[0] / 2 >= self.s_b0:
            k += 1
        return k

    def b_queue_s(self, k: int) -> float:
        """가지 B 에서 k 번째(0 = 공급 대기) 빈 상자 위치. 간격 = 공급 벨트 길이."""
        return self.s_feed + k * self.cfg.b_feed_len

    @property
    def b_capacity(self) -> int:
        k = 0
        while self.b_queue_s(k) + self.cfg.crate[0] / 2 <= self.s_b_end:
            k += 1
        return k

    # ----- 벨트 -----
    def _arc_pts(self, branch: str, lat: float, n: int = 8) -> list:
        return [self.path_point(branch, s, lat) for s in np.linspace(0.0, self.arc_len, n + 1)]

    def _build_belts(self):
        c = self.cfg
        hw = c.lane_width / 2
        ang = c.branch_angle_deg

        def rect(name, s0, length, branch):
            ctr = self.path_point(branch, s0 + length / 2)
            return Belt(name, tuple(map(float, ctr)), self.sign(branch) * ang, length, c.lane_width - 0.004)

        # 쐐기 끝: 가지 A 의 쐐기 쪽 경계선(lat = -hw)이 y = 0 과 만나는 점. 원호가 끝난 뒤 직선 구간에 있다
        end = self.path_point("A", self.arc_len, -hw)
        u = self.branch_dir("A")
        t = end[1] / -u[1]
        assert 0.0 <= t <= c.branch_lead, "쐐기 끝이 원호 안이거나 가지 벨트 뒤에 있다 → curve_radius/branch_lead 조정"
        self.apex = np.array([float((end + t * u)[0]), 0.0])
        # 쐐기 코: 상자가 원호를 돌 때 앞 모서리가 중심에서 r_corner 만큼 떨어져 y = 0 을 넘어간다.
        # 뾰족한 쐐기 끝이 그 안쪽에 있으면 부딪히므로, 모서리가 지나가는 곳보다 7 cm 뒤에서 쐐기를 뭉툭하게 자른다
        r_corner = np.hypot(c.curve_radius + c.crate[1] / 2, c.crate[0] / 2)
        nose_x = max(self.apex[0], self.J[0] + np.sqrt(max(r_corner**2 - c.curve_radius**2, 0.0)) + 0.07)
        # 쐐기 쪽 벽도 곡선 여유(curve_margin)만큼 물러나 있다가 가지 벨트 시작에서 제 폭으로 좁아진다
        # (상자가 도는 동안 앞 안쪽 모서리가 쐐기 쪽으로 수 mm 들어오기 때문)
        apex_wide = self.apex[0] + c.curve_margin / np.sin(self.theta)
        nose_x = max(nose_x, apex_wide)
        nose_y = (nose_x - apex_wide) * np.tan(self.theta)
        self.nose = {"A": np.array([nose_x, -nose_y]), "B": np.array([nose_x, nose_y])}
        # 분기 패드 다각형 (반시계): 입구 → A 바깥 원호 → A 벨트 시작선 → 쐐기 끝 → B 벨트 시작선 → B 바깥 원호 → 입구
        # 곡선 구간은 폭이 hwp 로 넓다 (꼬리 흔들림 여유). 입구 5 cm 에서 넓어지고, 가지 벨트 시작에서 다시 hw 로 좁아진다
        hwp = hw + c.curve_margin
        poly = [np.array([self.pad_x0, -hw]), np.array([self.pad_x0 + 0.05, -hwp])]
        poly += self._arc_pts("A", hwp)
        poly += [self.path_point("A", self.s_b0, hw), self.path_point("A", self.s_b0, -hw), self.nose["A"], self.nose["B"],
                 self.path_point("B", self.s_b0, -hw), self.path_point("B", self.s_b0, hw)]
        poly += self._arc_pts("B", hwp)[::-1]
        poly += [np.array([self.pad_x0 + 0.05, hwp]), np.array([self.pad_x0, hw])]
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
        hw, t = c.lane_width / 2, c.wall_t
        flare, fl = 0.015, 0.10  # 입구 깔때기: 10 cm 구간에서 한쪽 15 mm 벌어짐
        off = hw + t / 2
        offp = off + c.curve_margin
        walls = []
        for br, s_end in (("A", self.s_a_end), ("B", self.s_b_end)):
            sg = self.sign(br)
            y = sg * off
            walls += [
                (f"stem_flare_{br}", (c.dock_gap, sg * (off + flare)), (c.dock_gap + fl, y)),
                (f"stem_guide_{br}", (c.dock_gap + fl, y), (self.pad_x0, y)),
                (f"{br}_widen", (self.pad_x0, y), (self.pad_x0 + 0.05, sg * offp)),
                (f"{br}_entry", (self.pad_x0 + 0.05, sg * offp), (float(self.J[0]), sg * offp)),
                (f"deck_flare_{br}", (-c.dock_gap, sg * (off + flare)), (-c.dock_gap - fl, y)),
                (f"deck_guide_{br}", (-c.dock_gap - fl, y), (-c.robot_len, y)),
            ]
            arc = self._arc_pts(br, offp)  # 바깥벽: 원호를 따라 꺾이는 짧은 벽들
            walls += [(f"{br}_curve_{i}", arc[i], arc[i + 1]) for i in range(len(arc) - 1)]
            walls += [
                (f"{br}_taper", arc[-1], self.path_point(br, self.s_b0, off)),
                (f"{br}_outer", self.path_point(br, self.s_b0, off), self.path_point(br, s_end, off)),
                (f"{br}_inner_taper", self.nose[br], self.path_point(br, self.s_b0, -off)),
                (f"{br}_inner", self.path_point(br, self.s_b0, -off), self.path_point(br, s_end, -off)),
                (f"{br}_end", self.path_point(br, s_end + t / 2, off), self.path_point(br, s_end + t / 2, -off)),
            ]
        self.walls = [{"name": n, "p0": [float(v) for v in p0], "p1": [float(v) for v in p1]} for n, p0, p1 in walls]
        if self.nose["B"][1] > 1e-6:
            self.walls.append({"name": "nose", "p0": self.nose["A"].tolist(), "p1": self.nose["B"].tolist()})
        self.stopper = {"name": "stopper", "p0": [self.stopper_x - t / 2, -hw], "p1": [self.stopper_x - t / 2, hw]}

    # ----- 허용 영역 (상자 발자국이 항상 이 안에 있어야 한다) -----
    def inside_corridor(self, pts: np.ndarray, tol: float = 1e-6) -> np.ndarray:
        pts = np.atleast_2d(np.asarray(pts, float))
        hw = self.cfg.lane_width / 2
        ok = (pts[:, 0] >= self.stopper_x - tol) & (pts[:, 0] <= self.pad_x0 + tol) & (np.abs(pts[:, 1]) <= hw + tol)
        ok |= self.belts["pad"].contains(pts)
        for br, s_end in (("A", self.s_a_end), ("B", self.s_b_end)):
            u = self.branch_dir(br)
            d = pts - self.path_point(br, self.arc_len)
            along, across = d @ u, d @ np.array([-u[1], u[0]])
            ok |= (along >= -tol) & (along <= s_end - self.arc_len + tol) & (np.abs(across) <= hw + tol)
        return ok

    def crate_corners(self, pos, yaw_deg: float = 0.0) -> np.ndarray:
        cx, cy, _ = self.cfg.crate
        a = np.deg2rad(yaw_deg)
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        local = np.array([[cx / 2, cy / 2], [cx / 2, -cy / 2], [-cx / 2, -cy / 2], [-cx / 2, cy / 2]])
        return np.asarray(pos, float)[:2] + local @ R.T

    # ----- 요약 -----
    def spot(self, branch: str, s: float) -> list:
        """대기 위치 [x, y, yaw_deg]."""
        p = self.path_point(branch, s)
        return [float(p[0]), float(p[1]), self.path_yaw_deg(branch, s)]

    def footprint(self) -> dict:
        hw = self.cfg.lane_width / 2
        pts = [self.path_point(br, s_end, o) for br, s_end in (("A", self.s_a_end), ("B", self.s_b_end)) for o in (-hw, hw)]
        pts = np.array(pts)
        return {"depth_m": float(pts[:, 0].max()), "width_m": float(pts[:, 1].max() - pts[:, 1].min())}

    def to_dict(self) -> dict:
        return {
            "config": asdict(self.cfg),
            "J": self.J.tolist(),
            "curve_center": {br: self.curve_center(br).tolist() for br in "AB"},
            "arc_len": float(self.arc_len),
            "crate_pitch": float(self.pitch),
            "rest_pos": [float(self.rest_x), 0.0, 0.0],
            "a_capacity": self.a_capacity,
            "b_capacity": self.b_capacity,
            "a_park": [self.spot("A", self.a_park_s(k)) for k in range(self.a_capacity)],
            "b_queue": [self.spot("B", self.b_queue_s(k)) for k in range(self.b_capacity)],
            "belts": {n: {"center": list(b.center), "yaw_deg": b.yaw_deg, "length": b.length, "width": b.width,
                          "polygon": b.polygon} for n, b in self.belts.items()},
            "walls": self.walls + [self.stopper],
            "footprint": self.footprint(),
        }
