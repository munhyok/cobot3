"""Isaac 놓기 시험(place_demo.py)에서 Isaac 없이 도는 부분 (numpy만 사용).

    DemoLayout                         : 팔 · 딸기 · 상자 배치 (팔 베이스 = 월드 원점)
    crate_seat_pose / crate_bottom_xyz : 상자 자리 (안쪽 바닥 중심) 자세, 상자 USD를 놓을 점
    stem_positions                     : 딸기 n개의 줄기 위치 (베드 방향으로 한 줄)
    cut_grasp_pose / harvest_poses     : 자르는 자세 (수평 접근, 칼날이 패드 위) — 문혁 수확 시험과 같은 규약
    harvest_seeds / least_wrist_twist  : 그 자세의 IK 씨앗 후보, 해 여러 개 중 손목이 덜 돌아간 것
    swing_waypoints                    : 상자 쪽에서 딸기 쪽으로 돌아가는 경유점
    sample_joint_path                  : 계획된 관절 경유점을 물리 스텝마다의 목표로 나눔
    RobotsLayout                       : 수확 로봇 + 적재 로봇을 마주 세운 배치 (--robots)
    berry_spheres                      : 자른 딸기(캡슐 + 줄기)의 실제 모양을 구들로
    surface_heights / zone_heights     : 상자 안 딸기의 실제 자세 → 구역 최고·평균 높이 (1차: 카메라 대신 정답값)
    to_frame / zone_of                 : 좌표 변환, 점이 들어 있는 구역

자르는 자세에서 넘어오는 부분
    자를 때 그리퍼는 수평이고 (파지 z = 접근 방향, 파지 y = 위) 줄기는 세로다. 그래서 자른 딸기는 파지 좌표의 −y 쪽에
    매달린다. 놓기 로직(strawberry_place.core)은 딸기가 파지 z(손끝) 쪽으로 15 ~ 65 mm 매달려 있다고 가정한다.
    파지 좌표의 원점은 닫힌 패드의 중심 (link_6 + 0.244, 문혁 m0609_kinematics.py와 같은 기준).
    손끝을 아래로 돌렸을 때 딸기가 패드를 축으로 돌아 내려오는지는 Isaac에서 잰다 → hang_report.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np

# 문혁 수확 시험(run_harvest_unit_test.py)의 값: 칼날 중심이 패드 중심보다 16.5 mm 위 (Q_APPROACH에서 잰 값)
BLADE_ABOVE_PAD = 0.0165
# 세로 배치 촬영 위치 후보 (상자 좌표, 팔 쪽에서 내려다봄). test/_common.py의 LONG_SHOOT_EYES와 같은 값 (가정값)
LONG_SHOOT_EYES = ((-0.30, 0.0, 0.50), (-0.34, 0.0, 0.46), (-0.26, 0.0, 0.54))
# 손목 카메라로 실제로 잴 때(--measure camera)의 촬영 위치와 바라보는 점 (2026-12-18 Isaac 영상으로 정함).
# 위의 후보에서는 집게가 영상 아래 가운데를 가려 가까운 열(구역 5, 10)이 보이지 않았다 → 뒤로 10 cm 물러나고 시선을 낮춰
# 상자가 영상 위쪽 2/3 에 들어오게 한다. 가까운 테두리까지 0.53 m (D455 최소 거리 0.52 m 이상)
CAMERA_SHOOT_EYES = ((-0.40, 0.0, 0.50),)
CAMERA_SHOOT_TARGET = (-0.123, 0.0, 0.0)


@dataclass(frozen=True)
class DemoLayout:
    """시험 배치 (팔 베이스 좌표 = 월드). 상자는 팔 앞(+X)에 세로로, 딸기는 팔 옆(approach_yaw 방향)에 있다.

    arm_front: 팔 베이스 → 수확 로봇 앞 끝 0.3747 (world/robot/novacarter_m0609_mounted.usd를 Isaac에서 잰 값, 2026-12-14:
               팔은 차체 기준점(구동 바퀴 축, 바닥 높이)에서 뒤로 0.234, 구동 바퀴 앞 끝은 앞으로 0.1407)
    gap: 수확 로봇 앞 끝 ~ 상자 바깥 끝 간격
    crate_outer_x: 상자 바깥 길이 (긴 변)
    crate_drop: 상자 안쪽 바닥이 팔 베이스보다 낮은 정도 0.0513 = 팔 베이스 높이 0.5543 (잰 값) − 적재 로봇 덱 윗면 0.50
                (world/y_station의 lane_z, 설계값) − 상자 바닥 두께 0.003
    floor_t: 상자 바닥 두께
    approach_yaw: 딸기 쪽 방향 (팔 베이스 z 둘레, rad). π/2 = 팔의 왼쪽(+Y)
    stem_reach / stem_z: 팔 베이스 → 줄기(자르는 점)까지 수평 거리 / 높이. 문혁 수확 단독 시험과 같은 팔 자세가 되는 값
        (그 시험의 link_6 위치 0.275 + 파지점 0.244). 0.024 m 더 가까우면 자른 뒤 12 cm 직선 후퇴가
        팔 베이스에 너무 붙어 IK가 안 풀린다 (ARM_IK_FAILED).
    stem_spacing: 딸기 여러 개를 둘 때 베드 방향 간격
    approach_back: 접근을 시작하는 거리 (줄기에서 접근 반대 방향)
    """

    arm_front: float = 0.3747
    gap: float = 0.05
    crate_outer_x: float = 0.525
    crate_drop: float = 0.0513
    floor_t: float = 0.003
    approach_yaw: float = math.pi / 2
    stem_reach: float = 0.5187
    stem_z: float = 0.3748
    stem_spacing: float = 0.07
    approach_back: float = 0.10
    crate_side: int = 1  # +1 = 상자가 팔 앞(+X), −1 = 팔 뒤(−X). arm_front는 그쪽 차체 끝까지의 거리

    def __post_init__(self) -> None:
        if self.crate_side not in (1, -1):
            raise ValueError("crate_side는 +1 또는 −1")
        if self.gap < 0 or self.stem_spacing <= 0 or self.approach_back <= 0 or self.stem_reach <= 0:
            raise ValueError("gap ≥ 0, stem_spacing · approach_back · stem_reach > 0")

    @property
    def approach_dir(self) -> np.ndarray:
        return np.array([math.cos(self.approach_yaw), math.sin(self.approach_yaw), 0.0])

    @property
    def bed_dir(self) -> np.ndarray:
        """베드가 뻗은 방향 (접근 방향과 수직, 수평)."""
        return np.array([-math.sin(self.approach_yaw), math.cos(self.approach_yaw), 0.0])


@dataclass(frozen=True)
class RobotsLayout:
    """수확 로봇(Nova Carter + M0609)과 적재 로봇(MiR250 + 덱 컨베이어)을 마주 세운 배치. 좌표는 팔 베이스 = 월드 원점.

    수확 로봇은 +X를 본다. 적재 로봇은 그 앞(side = +1, 적재 로봇 A) 또는 뒤(side = −1, 적재 로봇 B)에 일렬로 선다.
    facing_out = False: 덱 앞 끝(상자가 드나드는 열린 끝)이 수확 로봇을 향한다 (마주 봄)
    facing_out = True : 적재 로봇이 수확 로봇을 등진다 → 스토퍼 쪽 끝이 수확 로봇을 향한다. A는 앞으로, B는 뒤로 빠져나가는 운용
    상자 좌표의 X는 어느 쪽이든 월드 +X다 (구역 설정의 robot_a = 팔이 상자 −X 쪽, robot_b = +X 쪽과 맞는다).
    robot_gap: 수확 로봇 차체 끝(앞: 구동 바퀴, 뒤: 차체 뒤 끝) ↔ 적재 로봇 차체의 가까운 끝
    crate_rest: 적재 로봇 차체 앞 끝 → 상자 중심 (world/y_station 기본 = 덱 가운데 0.40).
        허용 0.2725 ~ 0.5295: 상자 앞은 덱 앞 끝에서 front_margin(교환대와의 틈 0.01) 이상, 뒤는 스토퍼 두께 back_margin 이상 남긴다
        (world/y_station mir_deck_conveyor.check_fit과 같은 조건)
    arm_front / arm_behind_chassis / arm_height: world/robot/novacarter_m0609_mounted.usd를 Isaac에서 잰 값 (2026-12-14).
        차체 기준점(chassis_link) = 구동 바퀴 축 가운데, 바닥 높이. 팔 베이스는 거기서 뒤로 0.234, 위로 0.5543
    lane_z: 덱 벨트 윗면 높이 (world/y_station YStationConfig.lane_z), lock_dz: 잠긴 상자가 벨트에서 뜨는 높이
    """

    robot_gap: float = 0.05
    crate_rest: float = 0.40
    arm_front: float = 0.3747
    arm_rear: float = 0.3534  # 팔 베이스 → 수확 로봇 차체 뒤 끝 (같은 날 잰 값)
    side: int = 1
    facing_out: bool = False
    arm_behind_chassis: float = 0.234
    arm_height: float = 0.5543
    loader_len: float = 0.80
    lane_z: float = 0.50
    lock_dz: float = 0.001
    crate_outer_x: float = 0.525
    floor_t: float = 0.003
    front_margin: float = 0.01
    back_margin: float = 0.008

    def __post_init__(self) -> None:
        if self.robot_gap < 0 or self.side not in (1, -1):
            raise ValueError("robot_gap ≥ 0, side는 +1 또는 −1")
        lo = self.crate_outer_x / 2 + self.front_margin
        hi = self.loader_len - self.crate_outer_x / 2 - self.back_margin
        if not lo - 1e-9 <= self.crate_rest <= hi + 1e-9:
            raise ValueError(f"crate_rest {self.crate_rest}: 상자가 덱 밖으로 나간다 (허용 {lo:.4f} ~ {hi:.4f})")

    @property
    def crate_inset(self) -> float:
        """적재 로봇 차체의 수확 로봇 쪽 끝 → 상자 바깥 면 (상자가 덱 안쪽으로 들어가 있는 거리)."""
        if self.facing_out:
            return self.loader_len - self.crate_rest - self.crate_outer_x / 2
        return self.crate_rest - self.crate_outer_x / 2

    @property
    def arm_end(self) -> float:
        """팔 베이스 → 적재 로봇이 있는 쪽의 수확 로봇 차체 끝."""
        return self.arm_front if self.side > 0 else self.arm_rear

    @property
    def crate_gap(self) -> float:
        """수확 로봇 차체 끝 → 상자 바깥 면. 놓기 계산(DemoLayout.gap, 도달 표)이 쓰는 간격이다."""
        return self.robot_gap + self.crate_inset

    @property
    def crate_drop(self) -> float:
        return self.arm_height - (self.lane_z + self.lock_dz + self.floor_t)

    @property
    def ground_z(self) -> float:
        return -self.arm_height

    @property
    def harvester_xyz(self) -> tuple[float, float, float]:
        """수확 로봇 차체 기준점(chassis_link)을 놓을 점. 이렇게 두면 팔 베이스가 원점에 온다."""
        return (self.arm_behind_chassis, 0.0, self.ground_z)

    @property
    def loader_dock_xyz(self) -> tuple[float, float, float]:
        """적재 로봇 덱 좌표 원점(차체 앞 끝, 바닥)을 놓을 점. yaw는 loader_yaw_deg."""
        near = self.arm_end + self.robot_gap  # 수확 로봇 쪽 끝까지
        return (self.side * (near + (self.loader_len if self.facing_out else 0.0)), 0.0, self.ground_z)

    @property
    def loader_yaw_deg(self) -> float:
        """적재 로봇의 앞(+X, 덱의 열린 끝)이 향하는 방향."""
        toward_plus_x = (self.side > 0) == self.facing_out  # 앞쪽 로봇이 등지거나, 뒤쪽 로봇이 마주 보면 +X를 본다
        return 0.0 if toward_plus_x else 180.0

    def demo_layout(self, **kw) -> "DemoLayout":
        return DemoLayout(arm_front=self.arm_end, crate_side=self.side, gap=self.crate_gap, crate_outer_x=self.crate_outer_x,
                          crate_drop=self.crate_drop, floor_t=self.floor_t, **kw)


def crate_seat_pose(layout: DemoLayout) -> np.ndarray:
    """팔 베이스 → 상자 자리 (안쪽 바닥 중심, X = 상자 긴 변 = 팔의 앞 방향). test/_common.crate_pose_long과 같다."""
    pose = np.eye(4)
    pose[:3, 3] = (layout.crate_side * (layout.arm_front + layout.gap + layout.crate_outer_x / 2), 0.0, -layout.crate_drop)
    return pose


def crate_bottom_xyz(layout: DemoLayout) -> tuple[float, float, float]:
    """상자 USD의 원점(바닥 아랫면 중심)을 놓을 점."""
    x, y, z = crate_seat_pose(layout)[:3, 3]
    return float(x), float(y), float(z - layout.floor_t)


def seat_from_bottom(t_world_bottom: np.ndarray, floor_t: float) -> np.ndarray:
    """상자 USD 원점의 자세 → 상자 자리 (안쪽 바닥 중심) 자세."""
    lift = np.eye(4)
    lift[2, 3] = floor_t
    return np.asarray(t_world_bottom, dtype=float) @ lift


def stem_positions(layout: DemoLayout, n: int) -> list[np.ndarray]:
    """딸기 n개의 자르는 점. 가운데를 기준으로 베드 방향에 stem_spacing 간격으로 둔다."""
    if n < 1:
        raise ValueError("n ≥ 1")
    base = layout.approach_dir * layout.stem_reach + np.array([0.0, 0.0, layout.stem_z])
    return [base + layout.bed_dir * layout.stem_spacing * (i - (n - 1) / 2) for i in range(n)]


def cut_grasp_pose(stem: Sequence[float], approach_dir: Sequence[float]) -> np.ndarray:
    """자를 때의 파지 좌표 자세 (팔 베이스 기준). 파지 z = 접근 방향, 파지 y = 위.

    파지점(닫힌 패드 중심, link_6 + 0.244)은 줄기의 자르는 점보다 16.5 mm 아래다 → 닫힌 패드가 줄기를 문다.
    """
    z = np.asarray(approach_dir, dtype=float)
    z = z / np.linalg.norm(z)
    y = np.array([0.0, 0.0, 1.0])
    if abs(float(z @ y)) > 1e-6:
        raise ValueError("접근 방향은 수평이어야 한다")
    pose = np.eye(4)
    pose[:3, 0], pose[:3, 1], pose[:3, 2] = np.cross(y, z), y, z
    pose[:3, 3] = np.asarray(stem, dtype=float) - y * BLADE_ABOVE_PAD
    return pose


def harvest_poses(stem: Sequence[float], layout: DemoLayout, n: int = 10) -> list[np.ndarray]:
    """접근 경로의 파지 자세열: 줄기 approach_back 앞에서 시작해 직선으로 n 등분 (시작점·끝점 포함, n + 1개)."""
    end = cut_grasp_pose(stem, layout.approach_dir)
    out = []
    for k in range(n + 1):
        m = end.copy()
        m[:3, 3] = end[:3, 3] - layout.approach_dir * layout.approach_back * (1 - k / n)
        out.append(m)
    return out


def harvest_seeds(stem: Sequence[float], approach_yaw: float | None = None) -> list[np.ndarray]:
    """수확 자세 IK의 씨앗 후보.

    모양은 문혁 시험의 팔꿈치-위 자세와, 그 자세에서 우리 IK가 수렴한 해 (수평 접근, 줄기가 정면일 때) 두 가지.
    1번 관절은 접근 방향(approach_yaw)을 먼저, 줄기 쪽 방위각을 나중에 쓴다. 방위각을 먼저 쓰면 옆으로 비켜난
    줄기에서 손목이 뒤집힌 해(J4 ≈ ±130°)로 수렴하고, 그 자세에서 상자로 돌 때 손목이 크게 돌아 딸기를 놓친다.
    """
    j1s = [math.atan2(float(stem[1]), float(stem[0]))]
    if approach_yaw is not None:
        j1s.insert(0, float(approach_yaw))
    out = []
    for j1 in j1s:
        for deg in ((0.0, -49.0, 146.0, -44.0, -9.5, 133.5), (0.0, -25.0, 115.0, 0.0, 20.0, 90.0)):
            q = np.radians(deg)
            q[0] = j1
            out.append(q)
    return out


def least_wrist_twist(solutions: Sequence[Sequence[float]]) -> np.ndarray:
    """같은 자세의 IK 해 여러 개 중 4번 관절이 가장 덜 돌아간 것. 손목이 뒤집힌 해(|J4| > 90°)를 피한다."""
    if not len(solutions):
        raise ValueError("해가 없음")
    return np.asarray(min(solutions, key=lambda q: abs(float(q[3]))), dtype=float)


def swing_waypoints(q_from: Sequence[float], q_to: Sequence[float]) -> list[np.ndarray]:
    """상자 쪽에서 딸기 쪽으로 돌아갈 때의 경유점: ① 1번 관절은 그대로 두고 나머지를 목표 모양으로 접는다 → ② 1번 관절만 돈다.

    한 번에 관절 보간하면 손끝이 편 채로 돌아 남은 줄기를 쓸고 지나간다. 접은 뒤에 돌면 손끝이 접근 시작 반지름 안에 머문다.
    """
    q_from, q_to = np.asarray(q_from, dtype=float), np.asarray(q_to, dtype=float)
    fold = q_to.copy()
    fold[0] = q_from[0]
    return [fold, q_to.copy()]


# ---------------------------------------------------------------------------
# 실행기: 관절 경유점 → 스텝별 목표
# ---------------------------------------------------------------------------
def sample_joint_path(q_start: Sequence[float], q_path: Sequence[Sequence[float]], duration: float,
                      dt: float) -> list[np.ndarray]:
    """q_start에서 q_path의 경유점을 차례로 지나 duration 동안 가는 스텝별 관절 목표 (끝점 포함, 시작점 제외).

    구간마다 걸리는 시간은 관절이 움직이는 양(가장 많이 도는 관절)에 비례한다. 경유점이 비면 빈 목록.
    """
    if dt <= 0:
        raise ValueError("dt > 0")
    pts = [np.asarray(q_start, dtype=float)] + [np.asarray(q, dtype=float) for q in q_path]
    if len(pts) == 1:
        return []
    dist = [float(np.max(np.abs(b - a))) for a, b in zip(pts[:-1], pts[1:])]
    total = sum(dist)
    n = max(1, int(math.ceil(max(duration, 0.0) / dt - 1e-9)))
    if total <= 0:
        return [pts[-1].copy() for _ in range(n)]
    cum = np.concatenate([[0.0], np.cumsum(dist)])
    out = []
    for k in range(1, n + 1):
        s = total * k / n
        i = min(int(np.searchsorted(cum, s, side="left")), len(pts) - 1)
        i = max(i, 1)
        seg = dist[i - 1]
        f = 1.0 if seg <= 0 else (s - cum[i - 1]) / seg
        out.append(pts[i - 1] + (pts[i] - pts[i - 1]) * min(max(f, 0.0), 1.0))
    out[-1] = pts[-1].copy()
    return out


# ---------------------------------------------------------------------------
# 측정 대신: 딸기의 실제 위치 → 구역 높이
# ---------------------------------------------------------------------------
def to_frame(t_world_frame: np.ndarray, p_world: Sequence[float]) -> np.ndarray:
    """월드 점 → 어떤 좌표계(자세 t_world_frame) 안의 점."""
    t = np.asarray(t_world_frame, dtype=float)
    return t[:3, :3].T @ (np.asarray(p_world, dtype=float) - t[:3, 3])


def berry_spheres(t_frame_body: np.ndarray, fruit_radius: float = 0.015, fruit_len: float = 0.010,
                  stem_len: float = 0.021, stem_radius: float = 0.0016) -> list[tuple[float, float, float, float]]:
    """자른 딸기 강체(원점 = 딸기 중심, 줄기는 +z)의 실제 모양을 구들로 나타낸다. 반환 (x, y, z, 반지름) — t_frame_body의 좌표계.

    딸기 = 캡슐 (반지름 fruit_radius, 원기둥 부분 길이 fruit_len) → 축 위에 구 5개.
    줄기 = 캡슐 끝(z = fruit_len/2 + fruit_radius)에서 stem_len만큼 → 지름 간격의 작은 구들.
    """
    t = np.asarray(t_frame_body, dtype=float)
    local = [(0.0, 0.0, float(z), fruit_radius) for z in np.linspace(-fruit_len / 2, fruit_len / 2, 5)]
    z0 = fruit_len / 2 + fruit_radius
    n = max(2, int(math.ceil(stem_len / (2 * stem_radius))) + 1)
    local += [(0.0, 0.0, float(z), stem_radius) for z in np.linspace(z0, z0 + stem_len, n)]
    out = []
    for x, y, z, r in local:
        c = t[:3, :3] @ np.array([x, y, z]) + t[:3, 3]
        out.append((float(c[0]), float(c[1]), float(c[2]), r))
    return out


def surface_heights(spheres: Sequence[Sequence[float]], radius: float, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """구들을 위에서 내려다본 높이 (상자 바닥 기준, 바닥 = 0). 반환 [len(ys), len(xs)].

    spheres의 행은 (x, y, z) 또는 (x, y, z, 반지름). 반지름이 없으면 radius를 쓴다.
    격자 간격보다 가는 것(줄기)은 격자 사이로 빠지지 않게, 가장 가까운 격자점 하나에는 그 꼭대기 높이를 준다.
    """
    xs, ys = np.asarray(xs, dtype=float), np.asarray(ys, dtype=float)
    gx, gy = np.meshgrid(xs, ys)
    h = np.zeros_like(gx)
    if not h.size:
        return h
    sx = float(xs[1] - xs[0]) if len(xs) > 1 else math.inf
    sy = float(ys[1] - ys[0]) if len(ys) > 1 else math.inf
    for row in spheres:
        cx, cy, cz = (float(v) for v in row[:3])
        r = float(row[3]) if len(row) > 3 else radius
        d2 = (gx - cx) ** 2 + (gy - cy) ** 2
        top = cz + np.sqrt(np.clip(r * r - d2, 0.0, None))
        h = np.where(d2 <= r * r, np.maximum(h, top), h)
        ix, iy = int(np.argmin(np.abs(xs - cx))), int(np.argmin(np.abs(ys - cy)))
        if abs(xs[ix] - cx) <= sx / 2 + 1e-12 and abs(ys[iy] - cy) <= sy / 2 + 1e-12:  # 이 격자 칸 안에 중심이 있다
            h[iy, ix] = max(h[iy, ix], cz + r)
    return np.clip(h, 0.0, None)


def zone_heights(spheres: Sequence[Sequence[float]], radius: float, cells: Sequence[Sequence[float]],
                 step: float = 0.005, min_fill_height: float = 0.0) -> tuple[list[float], list[float]]:
    """구역마다 (최고 높이, 평균 높이). cells = 구역 측정 창 (xmin, xmax, ymin, ymax), 상자 좌표. 격자 간격 step.

    spheres: surface_heights와 같다 (berry_spheres로 만든 실제 모양, 또는 중심만 주고 반지름 radius인 구).
    min_fill_height: 평균을 낼 때 이보다 낮은 칸은 0으로 친다 (height_map.HeightMapper와 같은 규칙, 그쪽 기본 8 mm).
    """
    peak, mean = [], []
    for xmin, xmax, ymin, ymax in cells:
        xs = np.arange(xmin + step / 2, xmax, step)
        ys = np.arange(ymin + step / 2, ymax, step)
        h = surface_heights(spheres, radius, xs, ys)
        peak.append(float(h.max()) if h.size else 0.0)
        mean.append(float(np.where(h >= min_fill_height, h, 0.0).mean()) if h.size else 0.0)
    return peak, mean


def zone_of(cells: Sequence[Sequence[float]], x: float, y: float) -> int:
    """점이 들어 있는 구역 번호. 어느 구역에도 없으면 −1."""
    for i, (xmin, xmax, ymin, ymax) in enumerate(cells):
        if xmin <= x <= xmax and ymin <= y <= ymax:
            return i
    return -1


def inside_crate(p_crate: Sequence[float], inner_x: float, inner_y: float, depth: float, margin: float = 0.02) -> bool:
    """점(상자 좌표)이 상자 안에 있는가. 벽이 바깥으로 기울어 있어 margin만큼 넓게 본다."""
    x, y, z = (float(v) for v in p_crate)
    return abs(x) <= inner_x / 2 + margin and abs(y) <= inner_y / 2 + margin and -0.005 <= z <= depth + margin


# ---------------------------------------------------------------------------
# 딸기가 매달린 모양
# ---------------------------------------------------------------------------
def hang_report(p_grasp: Sequence[float]) -> dict:
    """파지 좌표에서 본 딸기 중심 → 매달린 모양.

    along_tool: 손끝 방향(파지 z)으로 나간 거리. 놓기 로직의 가정은 15 ~ 65 mm 범위의 가운데(약 40 mm)
    side: 손끝 축에서 옆으로 벗어난 거리 (파지 x, y 평면). 가정은 0
    side_y: 그중 파지 y 성분 (− = 자를 때의 아래쪽, 칼날 반대쪽)
    angle_deg: 손끝 축과 딸기 방향 사이 각. 0° = 가정과 같음, 90° = 옆으로 삐져나옴
    """
    x, y, z = (float(v) for v in p_grasp)
    side = math.hypot(x, y)
    return {"along_tool": z, "side": side, "side_x": x, "side_y": y,
            "angle_deg": math.degrees(math.atan2(side, z))}
