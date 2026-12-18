"""Y자 상자 교환대의 치수·배치 (numpy 만 사용, pxr/Isaac 불필요).

구조 (위에서 본 모습, 교환대 좌표계)

        빈 상자 in (가지 B, +Y)          찬 상자 out (가지 A, -Y)
              B_store                          A_out
                 \\                             /
               B_feed                         /
                   \\                         /
                    (  피벗 벨트: 0° / ±각도  )      ← 턴테이블 위의 짧은 벨트. 수직축 P 로 돈다
                             |  P  |
                             | 줄기 |          ← 양방향 벨트
                             |_____|
                     ─────── 도킹 지점 (원점) ───────
                             [적재 로봇 덱 벨트 + 스토퍼]

좌표계: 원점 = 도킹 지점(바닥), +X = 로봇에서 교환대 안쪽으로, +Y = 왼쪽, +Z = 위.
    적재 로봇은 x < 0 에 정면으로 도킹한다. 상자는 긴 변(525)이 벨트 진행 방향이다
    (로봇 위에는 세로 적재: 긴 변이 로봇 길이 방향).

핵심 규칙
    - 분기는 **피벗 벨트**가 한다. 상자를 피벗 벨트 가운데에 세우고, 벨트를 멈춘 채 피벗을 돌린 뒤,
      다시 벨트를 돌려 가지로 보낸다. 상자는 언제나 직선 벨트 위에 있고 벨트 방향과 나란하다.
    - 피벗 벨트는 가운데(P)를 축으로 돈다. 꼬리를 축으로 하면 꼬리 모서리가 줄기 쪽으로 11 cm 파고든다.
    - 피벗의 회전 원(반경 table_r) 밖에서 고정 구조물(줄기·가지·가이드)이 시작한다 (틈 pivot_clearance).
      벨트 끝과 원 사이는 데드플레이트로 메운다 (피벗 쪽 = 같이 도는 판, 고정 쪽 = 초승달 모양 판).
    - 로봇 위 정위치: 덱 벨트가 상자를 스토퍼에 밀어붙이고(X), 가이드가 좌우(Y)·yaw 를 잡는다.

가지 경로 좌표 (branch, s, lat)
    s   : 피벗 축 P 에서 가지 방향으로 잰 거리 (가지는 P 에서 곧게 뻗는다)
    lat : 중심선에서 Y자 바깥쪽으로 떨어진 거리
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field

import numpy as np

BRIDGE_RATIO = 1 / 3  # 벨트와 벨트 사이(데드플레이트 구간)를 상자가 건널 수 있는 최대 길이 = 상자 길이 × 이 값


@dataclass
class YStationConfig:
    # --- 상자 (농장 공통: 화성 멀티박스 525 × 330 × 80, world/box/box.json 과 같은 바깥 치수) ---
    # crate = 가장 바깥 치수 (손잡이 막대 끝 525, 경첩 클립 끝 330, 높이 80). 가이드·스토퍼가 잡는 치수다.
    # 실제 모양(위로 벌어진 벽, 테두리, 손잡이)과 충돌체는 crate_asset.py 가 만든다.
    crate: tuple = (0.525, 0.33, 0.08)  # (진행 방향, 폭, 높이)
    crate_floor: tuple = (0.455, 0.28)  # 벨트에 닿는 바닥 (진행 방향, 폭)
    crate_mass: float = 0.9  # [kg] 빈 상자 ⚠ 가정값 (실측 전)
    full_extra_mass: float = 2.5  # [kg] 찬 상자에 더하는 딸기 무게 ⚠ 가정값 (약 90개 × 25 ~ 30 g)
    # --- 공통 ---
    lane_z: float = 0.50  # 벨트 윗면 높이 = 적재 로봇 덱 높이 (MiR250 0.30 + 모듈 0.20)
    lane_width: float = 0.37  # 가이드 사이 폭 (상자 330 + 양쪽 20). 줄기·피벗·가지·덱 모두 같다
    belt_speed: float = 0.25  # [m/s]
    wall_h: float = 0.085  # 가이드·스토퍼 높이. 상자 윗테두리(80 mm)까지 덮어 클립·손잡이를 잡는다 (테두리 + 5 mm)
    wall_t: float = 0.008
    flare: float = 0.015  # 입구 깔때기: 한쪽으로 벌어지는 양
    flare_len: float = 0.08  # 깔때기 길이
    # --- Y 형상 ---
    branch_angle_deg: float = 30.0  # 줄기 축에서 가지가 벌어진 각도 (한쪽)
    dock_gap: float = 0.01  # 로봇 덱 끝 ~ 줄기 벨트 사이 틈
    stem_len: float = 0.60
    a_len: float = 1.20  # 가지 A (찬 상자 적재) 벨트 길이. 상자 2개 + 간격 + 여유 80 mm
    b_feed_len: float = 0.625  # 가지 B 공급 벨트 (피벗 쪽, 상자 1개 대기). 상자 525 + 100
    b_store_len: float = 1.25  # 가지 B 저장 벨트 (빈 상자 대기열). 빈 상자 3개가 서는 길이 + 여유 70 mm
    crate_gap: float = 0.05  # 가지 위 상자 사이 간격
    n_empty: int = 3  # 처음에 놓는 빈 상자 수
    # --- 피벗 벨트 ---
    pivot_len: float = 0.625  # 벨트 길이 (상자 525 + 앞뒤 50)
    pivot_rate_deg_s: float = 20.0  # 회전 속도 (30° 를 1.5 초)
    pivot_clearance: float = 0.008  # 회전부와 고정부 사이 틈
    plate_min: float = 0.010  # 고정 데드플레이트의 가장 좁은 곳 (중심선)
    pivot_tol_deg: float = 0.2  # 피벗 정위치 판정
    center_tol: float = 0.03  # 피벗을 돌리기 전 상자 중심이 P 에서 벗어나도 되는 거리
    # --- 적재 로봇 (자리표시자: 덱 벨트 1개 + 가이드 + 스토퍼) ---
    robot_len: float = 0.80  # MiR250
    robot_wid: float = 0.58
    crate_rest_x: float | None = None  # 로봇 위 상자 중심 X (None = 덱 가운데)
    # --- 인계 판정 (docs/flowchart 4.4, 5.5.4) ---
    seat_tol_xy: float = 0.005  # [m] 로봇 위 정위치
    seat_tol_yaw_deg: float = 1.0
    seat_dwell_s: float = 0.3  # 스토퍼에 밀어붙이는 시간
    park_tol: float = 0.02  # [m] 가지 A 수신 위치
    unlock_dwell_s: float = 0.1  # 잠금 해제 뒤 벨트를 돌리기까지
    stop_settle_s: float = 0.15  # 벨트 명령 0 뒤 '정지'로 보기까지 (명령 0 만으로 정지 판정하지 않는다)
    stop_speed: float = 0.01  # [m/s] 상자 속도가 이보다 작아야 '정지'
    verify_dwell_s: float = 0.2  # 정지 상태에서 센서를 확인하는 시간
    step_timeout_s: float = 15.0  # 한 단계가 이보다 길면 CONVEYOR_JAM
    goal_timeout_s: float = 40.0  # Goal.timeout_sec 기본값
    recover_enabled: bool = False  # RECOVER_ONCE (flowchart: 실험 전 기본 비활성)
    recover_reverse_s: float = 1.0  # 제한 역회전 (최대 1 초)


@dataclass
class Belt:
    """직선 벨트 1개. 로컬 +X(axis) 가 벨트 방향이고, 벨트 명령은 이 방향의 속도 [m/s] 하나다."""

    name: str
    center: tuple
    yaw_deg: float
    length: float
    width: float

    @property
    def axis(self) -> np.ndarray:
        a = np.deg2rad(self.yaw_deg)
        return np.array([np.cos(a), np.sin(a)])

    def contains(self, pts: np.ndarray) -> np.ndarray:
        pts = np.atleast_2d(pts)
        d = pts - np.asarray(self.center)
        ax = self.axis
        along, across = d @ ax, d @ np.array([-ax[1], ax[0]])
        return (np.abs(along) <= self.length / 2) & (np.abs(across) <= self.width / 2)


@dataclass
class YStationLayout:
    cfg: YStationConfig = field(default_factory=YStationConfig)

    def __post_init__(self):
        c = self.cfg
        hw, t = c.lane_width / 2, c.wall_t
        self.theta = np.deg2rad(c.branch_angle_deg)
        # 피벗 회전 원: 피벗 가이드(깔때기 포함)의 가장 먼 모서리가 그리는 원
        self.table_r = float(np.hypot(c.pivot_len / 2 + t, hw + 1.5 * t + c.flare)) + 0.002
        self.swing_r = self.table_r + c.pivot_clearance  # 고정 구조물은 이 원 밖에서 시작
        self.stem_x1 = c.dock_gap + c.stem_len  # 줄기 벨트 끝
        self.P = np.array([self.stem_x1 + self.swing_r + c.plate_min, 0.0])  # 피벗 축
        # 가지 벨트 시작 (P 에서 거리). 각도가 작으면 두 가지의 안쪽 가이드가 겹치지 않는 곳까지 물린다
        self.s_b0 = max(self.swing_r + c.plate_min, (hw + 1.5 * t + c.flare + 0.002) / np.tan(self.theta))
        bridge = self.s_b0 - c.pivot_len / 2
        self.max_bridge = c.crate_floor[0] * BRIDGE_RATIO  # 벨트에 닿는 것은 바닥이다
        assert c.wall_h >= c.crate[2], "가이드가 상자 윗테두리보다 낮다 (테두리를 잡지 못한다)"
        assert bridge <= self.max_bridge, (
            f"피벗~가지 사이 {bridge:.3f} m 를 상자가 건너야 한다 (허용 {self.max_bridge:.3f} m): 가지 각도가 작거나 레인이 넓다")
        self.pitch = c.crate[0] + c.crate_gap  # 가지 위 상자 중심 간격
        self.s_a_end = self.s_b0 + c.a_len
        self.s_b_end = self.s_b0 + c.b_feed_len + c.b_store_len
        self.s_feed = self.s_b0 + c.crate[0] / 2 + 0.03  # 공급 대기 위치 (상자 중심)
        self.rest_x = c.crate_rest_x if c.crate_rest_x is not None else -c.robot_len / 2
        self.stopper_x = self.rest_x - c.crate[0] / 2  # 스토퍼 면 (상자 뒷면이 닿는 곳)
        self._build_belts()
        self._build_walls()
        self._build_plates()

    # ----- 가지 경로 -----
    @staticmethod
    def sign(branch: str) -> int:
        return -1 if branch == "A" else +1  # A = -Y (찬 상자 out), B = +Y (빈 상자 in)

    def branch_yaw_deg(self, branch: str) -> float:
        """가지 방향 = 그 가지로 보낼 때의 피벗 각도."""
        return self.sign(branch) * self.cfg.branch_angle_deg

    def branch_dir(self, branch: str) -> np.ndarray:
        return np.array([np.cos(self.theta), self.sign(branch) * np.sin(self.theta)])

    def _branch_normal(self, branch: str) -> np.ndarray:
        u = self.branch_dir(branch)
        return self.sign(branch) * np.array([-u[1], u[0]])  # Y자 바깥쪽

    def path_point(self, branch: str, s: float, lat: float = 0.0) -> np.ndarray:
        return self.P + s * self.branch_dir(branch) + lat * self._branch_normal(branch)

    def path_coords(self, branch: str, pos) -> tuple[float, float]:
        """점 → (s, lat)."""
        d = np.asarray(pos, float)[:2] - self.P
        return float(d @ self.branch_dir(branch)), float(d @ self._branch_normal(branch))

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

    @property
    def deck_front(self) -> float:
        """로봇 덱 가이드가 시작하는 x (덱 앞 끝에서 조금 안쪽)."""
        return -self.cfg.dock_gap

    def unit_cmd(self, cmd: dict) -> dict:
        """제어기의 벨트 명령 → 실제 벨트(에셋)별 명령. 벨트를 나눈 배치(belt_gap.GapLayout)에서만 달라진다."""
        return cmd

    # ----- 벨트 -----
    def _build_belts(self):
        c = self.cfg
        w = c.lane_width - 0.004

        def rect(name, s0, length, branch):
            ctr = self.path_point(branch, s0 + length / 2)
            return Belt(name, tuple(map(float, ctr)), self.branch_yaw_deg(branch), length, w)

        self.belts = {
            "deck": Belt("deck", (-c.robot_len / 2, 0.0), 0.0, c.robot_len, w),
            "stem": Belt("stem", (c.dock_gap + c.stem_len / 2, 0.0), 0.0, c.stem_len, w),
            "pivot": Belt("pivot", tuple(map(float, self.P)), 0.0, c.pivot_len, w),  # yaw 는 움직인다 → pivot_belt()
            "a_out": rect("a_out", self.s_b0, c.a_len, "A"),
            "b_feed": rect("b_feed", self.s_b0, c.b_feed_len, "B"),
            "b_store": rect("b_store", self.s_b0 + c.b_feed_len, c.b_store_len, "B"),
        }

    def pivot_belt(self, yaw_deg: float) -> Belt:
        """지금 각도의 피벗 벨트."""
        b = self.belts["pivot"]
        return Belt("pivot", b.center, float(yaw_deg), b.length, b.width)

    # ----- 벽 (가이드) -----
    def _build_walls(self):
        c = self.cfg
        hw, t, fl = c.lane_width / 2, c.wall_t, c.flare_len
        off = hw + t / 2
        wide = off + c.flare
        walls = []
        for br, s_end in (("A", self.s_a_end), ("B", self.s_b_end)):
            sg = self.sign(br)
            y = sg * off
            walls += [
                # 줄기: 로봇 쪽·피벗 쪽 양 끝이 깔때기
                (f"stem_flare_{br}", (c.dock_gap, sg * wide), (c.dock_gap + fl, y)),
                (f"stem_guide_{br}", (c.dock_gap + fl, y), (self.stem_x1 - fl, y)),
                (f"stem_flare_pivot_{br}", (self.stem_x1 - fl, y), (self.stem_x1, sg * wide)),
                (f"deck_flare_{br}", (self.deck_front, sg * wide), (self.deck_front - fl, y)),
                (f"deck_guide_{br}", (self.deck_front - fl, y), (-c.robot_len, y)),
            ]
            for side, lat in (("outer", off), ("inner", -off)):  # 가지: 피벗 쪽 입구가 깔때기
                lat_wide = lat + np.sign(lat) * c.flare
                walls += [
                    (f"{br}_{side}_flare", self.path_point(br, self.s_b0, lat_wide), self.path_point(br, self.s_b0 + fl, lat)),
                    (f"{br}_{side}", self.path_point(br, self.s_b0 + fl, lat), self.path_point(br, s_end, lat)),
                ]
            walls.append((f"{br}_end", self.path_point(br, s_end + t / 2, off), self.path_point(br, s_end + t / 2, -off)))
        self.walls = [{"name": n, "p0": [float(v) for v in p0], "p1": [float(v) for v in p1]} for n, p0, p1 in walls]
        self.stopper = {"name": "stopper", "p0": [self.stopper_x - t / 2, -hw], "p1": [self.stopper_x - t / 2, hw]}
        # 피벗 벨트에 붙어 같이 도는 가이드 (피벗 로컬 좌표: 원점 = P, +X = 벨트 방향). 양 끝이 깔때기
        h = c.pivot_len / 2
        self.pivot_walls = []
        for name, sg in (("L", +1), ("R", -1)):
            y = sg * off
            for wn, p0, p1 in (
                (f"guide_{name}", (-h + fl, y), (h - fl, y)),
                (f"flare_tail_{name}", (-h, sg * wide), (-h + fl, y)),
                (f"flare_head_{name}", (h - fl, y), (h, sg * wide)),
            ):
                self.pivot_walls.append({"name": wn, "p0": list(map(float, p0)), "p1": list(map(float, p1))})

    # ----- 데드플레이트 (벨트 끝과 피벗 회전 원 사이를 메우는 판) -----
    @staticmethod
    def _plate(origin, u, r_line, r_arc, half_w, n=8) -> dict:
        """직선 변(u 방향으로 r_line 떨어진 선)과 원호 변(반경 r_arc) 사이의 판. a·b = 같은 lat 의 점 쌍."""
        origin, u = np.asarray(origin, float), np.asarray(u, float)
        nv = np.array([-u[1], u[0]])
        lats = np.linspace(-half_w, half_w, n + 1)
        a = [origin + r_line * u + lat * nv for lat in lats]
        b = [origin + np.sqrt(r_arc**2 - lat**2) * u + lat * nv for lat in lats]
        return {"a": [list(map(float, p)) for p in a], "b": [list(map(float, p)) for p in b]}

    def _build_plates(self):
        c = self.cfg
        hw = c.lane_width / 2 - 0.002
        # 피벗과 같이 도는 판 (피벗 로컬 좌표). 벨트 양 끝 ~ 회전 원
        self.pivot_plates = {
            name: self._plate((0.0, 0.0), (e, 0.0), c.pivot_len / 2, self.table_r - 0.002, hw)
            for name, e in (("head", 1.0), ("tail", -1.0))
        }
        # 고정 판 (교환대 좌표). 줄기·가지 벨트 끝 ~ 회전 원 바깥
        self.fixed_plates = {"stem": self._plate(self.P, (-1.0, 0.0), self.P[0] - self.stem_x1, self.swing_r, hw)}
        for br in "AB":
            self.fixed_plates[br] = self._plate(self.P, self.branch_dir(br), self.s_b0, self.swing_r, hw)

    # ----- 허용 영역 (상자 발자국이 항상 이 안에 있어야 한다) -----
    def inside_corridor(self, pts: np.ndarray, tol: float = 1e-6) -> np.ndarray:
        pts = np.atleast_2d(np.asarray(pts, float))
        hw = self.cfg.lane_width / 2
        ok = (pts[:, 0] >= self.stopper_x - tol) & (pts[:, 0] <= self.P[0] + tol) & (np.abs(pts[:, 1]) <= hw + tol)
        ok |= np.linalg.norm(pts - self.P, axis=1) <= self.table_r + tol  # 피벗 회전 원
        for br, s_end in (("A", self.s_a_end), ("B", self.s_b_end)):
            d = pts - self.P
            along, across = d @ self.branch_dir(br), d @ self._branch_normal(br)
            ok |= (along >= -tol) & (along <= s_end + tol) & (np.abs(across) <= hw + tol)
        return ok

    def dock_entry_margin(self, dy: float = 0.003, yaw_deg: float = 0.5, slack: float | None = None) -> float:
        """로봇이 (dy, yaw) 만큼 어긋나게 도킹했을 때, 로봇 위 상자가 줄기 깔때기 입구 안에 들어오는 여유 [m].

        상자는 덱 가이드 안에서 한쪽으로 slack(기본 = 가이드 여유)만큼 치우쳐 있다고 본다 (가장 나쁜 경우).
        음수면 상자 모서리가 깔때기 밖에 걸린다.
        """
        c = self.cfg
        slack = (c.lane_width - c.crate[1]) / 2 if slack is None else slack
        a = np.deg2rad(yaw_deg)
        R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        worst = 0.0
        for sg in (-1.0, 1.0):  # 어긋남과 치우침이 같은 쪽으로 겹칠 때
            corners = self.crate_corners((self.rest_x, sg * slack)) @ R.T + np.array([0.0, sg * abs(dy)])
            worst = max(worst, float(np.abs(corners[:, 1]).max()))
        return c.lane_width / 2 + c.flare - worst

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
        return [float(p[0]), float(p[1]), self.branch_yaw_deg(branch)]

    def footprint(self) -> dict:
        hw = self.cfg.lane_width / 2
        pts = [self.path_point(br, s_end, o) for br, s_end in (("A", self.s_a_end), ("B", self.s_b_end)) for o in (-hw, hw)]
        pts = np.array(pts)
        return {"depth_m": float(pts[:, 0].max()), "width_m": float(pts[:, 1].max() - pts[:, 1].min())}

    def to_dict(self) -> dict:
        return {
            "config": asdict(self.cfg),
            "P": self.P.tolist(),
            "table_r": self.table_r,
            "swing_r": self.swing_r,
            "branch_yaw_deg": {br: self.branch_yaw_deg(br) for br in "AB"},
            "crate_pitch": float(self.pitch),
            "rest_pos": [float(self.rest_x), 0.0, 0.0],
            "a_capacity": self.a_capacity,
            "b_capacity": self.b_capacity,
            "a_park": [self.spot("A", self.a_park_s(k)) for k in range(self.a_capacity)],
            "b_queue": [self.spot("B", self.b_queue_s(k)) for k in range(self.b_capacity)],
            "belts": {n: {"center": list(b.center), "yaw_deg": b.yaw_deg, "length": b.length, "width": b.width}
                      for n, b in self.belts.items()},
            "walls": self.walls + [self.stopper],
            "pivot_walls": self.pivot_walls,
            "footprint": self.footprint(),
        }
