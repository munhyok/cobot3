"""팔 기준 상자 위치 (설계 문서 4.1, 4.4) — crate_pose_provider 노드의 판단 부분 (numpy만).

    T(m0609_base → <r>/crate_seat) = (T(map → 수확 로봇) · T(수확 로봇 → m0609_base))⁻¹ · T(map → MiR) · T(MiR → crate_seat)

    입력  : Isaac 정답 위치 두 개(map 기준), URDF 고정 변환 두 개(설정 파일), 주행 잠금 여부
    유효  : 두 위치 모두 max_age 이내 + 두 로봇 모두 정지(still_window 동안 이동·회전이 기준 미만) + 잠금
            → 아니면 TF_INVALID (위치를 내지 않는다)
    source
        ground_truth       : 위 계산 그대로 (v1, 시뮬레이션 전용 가정)
        ground_truth_noisy : 정지할 때마다 상자 기준 xy·yaw 오차를 한 번 뽑아 그 정지 동안 고정 (도킹 오차 흉내)
                             둘 중 한 로봇이라도 움직이면 버리고, 다시 서면 새로 뽑는다
        tag_corrected      : 실기 전환용 (손목 카메라 AprilTag 보정) — 미구현
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from typing import Any, Sequence

import numpy as np

from .camera_model import pose_from_xyz_rpy
from .error_codes import TF_INVALID

SOURCES = ("ground_truth", "ground_truth_noisy", "tag_corrected")


# ---------------------------------------------------------------------------
# 변환 도구
# ---------------------------------------------------------------------------
def quat_to_matrix(q_xyzw: Sequence[float]) -> np.ndarray:
    x, y, z, w = (float(v) for v in q_xyzw)
    n = np.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        raise ValueError("크기 0인 쿼터니언")
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def matrix_to_quat(r: np.ndarray) -> np.ndarray:
    """회전 행렬 → (x, y, z, w), w ≥ 0."""
    m = np.asarray(r, dtype=float)
    tr = np.trace(m)
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s]
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k])
        q = [0.0, 0.0, 0.0, (m[k, j] - m[j, k]) / s]
        q[i] = 0.25 * s
        q[j] = (m[j, i] + m[i, j]) / s
        q[k] = (m[k, i] + m[i, k]) / s
    q = np.asarray(q)
    return q if q[3] >= 0 else -q


def pose_to_matrix(xyz: Sequence[float], q_xyzw: Sequence[float]) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = quat_to_matrix(q_xyzw)
    t[:3, 3] = np.asarray(xyz, dtype=float)
    return t


def invert(t: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    r = t[:3, :3]
    out[:3, :3] = r.T
    out[:3, 3] = -r.T @ t[:3, 3]
    return out


def rotation_angle_deg(r: np.ndarray) -> float:
    c = (np.trace(r) - 1.0) / 2.0
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


def yaw_deg(t: np.ndarray) -> float:
    return float(np.degrees(np.arctan2(t[1, 0], t[0, 0])))


def arm_to_crate(t_map_harvest: np.ndarray, t_harvest_arm: np.ndarray,
                 t_map_mir: np.ndarray, t_mir_seat: np.ndarray) -> np.ndarray:
    return invert(t_map_harvest @ t_harvest_arm) @ t_map_mir @ t_mir_seat


def planar_offset(dx: float, dy: float, dyaw_rad: float) -> np.ndarray:
    c, s = np.cos(dyaw_rad), np.sin(dyaw_rad)
    t = np.eye(4)
    t[:2, :2] = [[c, -s], [s, c]]
    t[:2, 3] = dx, dy
    return t


# ---------------------------------------------------------------------------
# 판단
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class PoseProviderParams:
    """설계 4.4·5.2 제안값."""

    max_age: float = 0.2
    still_window: float = 0.5
    still_translation: float = 0.005
    still_rotation_deg: float = 0.3
    noisy_xy: float = 0.02  # ground_truth_noisy: 축마다 ±
    noisy_yaw_deg: float = 1.0

    def __post_init__(self) -> None:
        for name in ("max_age", "still_window", "still_translation", "still_rotation_deg"):
            if not getattr(self, name) > 0:
                raise ValueError(f"{name}는 양수: {getattr(self, name)}")
        if self.noisy_xy < 0 or self.noisy_yaw_deg < 0:
            raise ValueError("noisy_xy, noisy_yaw_deg는 0 이상")


class StillnessTracker:
    """최근 still_window 동안의 위치 기록. 기록이 창 전체를 덮고, 모든 기록이 최신 위치와 기준 이내면 정지."""

    def __init__(self, params: PoseProviderParams) -> None:
        self.p = params
        self._hist: deque = deque()

    def add(self, t: float, pose: np.ndarray) -> None:
        if self._hist and t < self._hist[-1][0]:
            self._hist.clear()  # 시각이 거꾸로 감 (시뮬레이션 재시작)
        self._hist.append((t, pose))
        while len(self._hist) > 2 and self._hist[1][0] <= t - self.p.still_window:
            self._hist.popleft()

    @property
    def latest(self) -> tuple[float, np.ndarray] | None:
        return self._hist[-1] if self._hist else None

    def still(self) -> tuple[bool, str]:
        if len(self._hist) < 2:
            return False, "위치 기록 부족"
        t_last, last = self._hist[-1]
        if self._hist[0][0] > t_last - self.p.still_window + 1e-9:
            return False, f"정지 확인 중 ({t_last - self._hist[0][0]:.2f} / {self.p.still_window:.2f} s)"
        for _, pose in self._hist:
            dist = float(np.linalg.norm(pose[:3, 3] - last[:3, 3]))
            ang = rotation_angle_deg(pose[:3, :3].T @ last[:3, :3])
            if dist >= self.p.still_translation or ang >= self.p.still_rotation_deg:
                return False, f"움직임 {1000 * dist:.1f} mm, {ang:.2f}°"
        return True, ""


@dataclass(frozen=True)
class CratePose:
    """ok면 t_arm_seat가 있다. offset은 ground_truth_noisy에서 더한 (dx, dy, dyaw_deg)."""

    ok: bool
    error_code: str = ""
    reason: str = ""
    t_arm_seat: np.ndarray | None = None
    offset: tuple[float, float, float] = (0.0, 0.0, 0.0)


class CratePoseEstimator:
    """수확 로봇 하나와 MiR 하나 사이의 변환."""

    def __init__(self, t_harvest_arm: np.ndarray, t_mir_seat: np.ndarray, source: str = "ground_truth",
                 params: PoseProviderParams | None = None, rng: np.random.Generator | None = None) -> None:
        if source not in SOURCES:
            raise ValueError(f"source는 {SOURCES} 중 하나: {source}")
        if source == "tag_corrected":
            raise ValueError("source=tag_corrected는 아직 구현되지 않음 (실기 전환 시, 설계 4.4)")
        self.source = source
        self.p = params or PoseProviderParams()
        self.t_harvest_arm = np.asarray(t_harvest_arm, dtype=float)
        self.t_mir_seat = np.asarray(t_mir_seat, dtype=float)
        self.rng = rng if rng is not None else np.random.default_rng()
        self.harvest = StillnessTracker(self.p)
        self.mir = StillnessTracker(self.p)
        self.locked = False
        self._offset: tuple[float, float, float] | None = None

    def update_harvest(self, t: float, pose: np.ndarray) -> None:
        self.harvest.add(t, np.asarray(pose, dtype=float))

    def update_mir(self, t: float, pose: np.ndarray) -> None:
        self.mir.add(t, np.asarray(pose, dtype=float))

    def _invalid(self, reason: str) -> CratePose:
        return CratePose(False, TF_INVALID, reason)

    def compute(self, now: float) -> CratePose:
        # 정지 판정을 먼저 한다 — 움직였으면 나이와 상관없이 noisy 오차를 버린다
        moving = []
        for name, tr in (("수확 로봇", self.harvest), ("MiR", self.mir)):
            ok, why = tr.still()
            if not ok:
                moving.append(f"{name} {why}")
        if moving:
            self._offset = None
        for name, tr in (("수확 로봇", self.harvest), ("MiR", self.mir)):
            if tr.latest is None:
                return self._invalid(f"{name} 정답 위치 없음")
            age = now - tr.latest[0]
            if age > self.p.max_age:
                return self._invalid(f"{name} 정답 위치가 오래됨 ({age:.2f} s > {self.p.max_age:.2f} s)")
        if moving:
            return self._invalid("; ".join(moving))
        if not self.locked:
            return self._invalid("주행 잠금 없음")
        t = arm_to_crate(self.harvest.latest[1], self.t_harvest_arm, self.mir.latest[1], self.t_mir_seat)
        offset = (0.0, 0.0, 0.0)
        if self.source == "ground_truth_noisy":
            if self._offset is None:
                xy = self.rng.uniform(-self.p.noisy_xy, self.p.noisy_xy, 2)
                self._offset = (float(xy[0]), float(xy[1]),
                                float(self.rng.uniform(-self.p.noisy_yaw_deg, self.p.noisy_yaw_deg)))
            offset = self._offset
            t = t @ planar_offset(offset[0], offset[1], np.radians(offset[2]))
        return CratePose(True, t_arm_seat=t, offset=offset)


# ---------------------------------------------------------------------------
# 설정 (config/crate_pose.yaml)
# ---------------------------------------------------------------------------
def _xyz_rpy(cfg: dict[str, Any]) -> np.ndarray:
    return pose_from_xyz_rpy(cfg["xyz_m"], cfg["rpy_rad"])


def pose_config(cfg: dict[str, Any], robot: str) -> tuple[str, PoseProviderParams, np.ndarray, np.ndarray, int]:
    """(source, 파라미터, T(수확 로봇 → 팔), T(MiR → crate_seat), seed)."""
    robots = cfg.get("robots", {})
    if robot not in robots:
        raise ValueError(f"crate_pose 설정에 {robot} 없음: {sorted(robots)}")
    noisy = cfg.get("noisy", {})
    d = PoseProviderParams()
    params = PoseProviderParams(
        max_age=float(cfg.get("max_age_sec", d.max_age)),
        still_window=float(cfg.get("still_window_sec", d.still_window)),
        still_translation=float(cfg.get("still_translation_m", d.still_translation)),
        still_rotation_deg=float(cfg.get("still_rotation_deg", d.still_rotation_deg)),
        noisy_xy=float(noisy.get("xy_m", d.noisy_xy)),
        noisy_yaw_deg=float(noisy.get("yaw_deg", d.noisy_yaw_deg)),
    )
    return (str(cfg.get("source", "ground_truth")), params, _xyz_rpy(cfg["harvest_base_to_arm"]),
            _xyz_rpy(robots[robot]["base_to_crate_seat"]), int(noisy.get("seed", -1)))
