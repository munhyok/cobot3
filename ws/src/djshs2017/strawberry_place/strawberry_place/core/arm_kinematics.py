"""팔 기구학: 관절 체인 FK와 수치 IK (numpy만 사용, ROS·Isaac 불필요).

    ArmModel.load(path)      : config/arm_<name>.yaml → 팔 모델 (관절 체인, TCP, 충돌 구)
    ArmModel.fk(q)           : 관절각 → TCP 자세 (4×4, 팔 베이스 기준)
    ArmModel.sphere_world(q) : 관절각 → 충돌 구 중심·반지름 (팔 베이스 기준)
    solve_ik(arm, target, seeds) : 목표 TCP 자세 → 관절각
    ik_path(arm, poses, q_start) : 이어진 자세열(직선 경로) → 관절각 열 (해가 튀면 실패)

IK 방식
    자세 오차를 "TCP 위의 세 점(원점, x축 0.1 m, z축 0.1 m)의 위치 오차" 9개로 둔다.
    회전 오차를 축-각으로 두면 180° 근처에서 0이 되어 뒤집힌 해에 멈추는 문제가 있어 이 방식을 쓴다.
    감쇠 최소제곱(DLS)으로 반복하고, 씨앗(seed)을 여러 개 주면 먼저 수렴한 해를 돌려준다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Sequence

import numpy as np

_POINT_ARM = 0.1  # IK 오차용 점까지의 거리 (m)
_TWO_PI = 2.0 * math.pi


# ---------------------------------------------------------------------------
# 변환 도구
# ---------------------------------------------------------------------------
def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF rpy (고정축 X → Y → Z) = Rz(yaw) · Ry(pitch) · Rx(roll)."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def pose_matrix(rotation: np.ndarray, position: Sequence[float]) -> np.ndarray:
    m = np.eye(4)
    m[:3, :3] = rotation
    m[:3, 3] = position
    return m


def origin_matrix(xyz: Sequence[float], rpy: Sequence[float]) -> np.ndarray:
    return pose_matrix(rpy_matrix(*rpy), xyz)


def axis_rotation(axis: Sequence[float], angle: float) -> np.ndarray:
    """축 둘레 회전 (로드리게스)."""
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)


def rotation_angle_deg(ra: np.ndarray, rb: np.ndarray) -> float:
    """두 회전 사이 각도 (deg)."""
    c = (np.trace(ra.T @ rb) - 1.0) / 2.0
    return math.degrees(math.acos(min(1.0, max(-1.0, c))))


def invert_pose(m: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = m[:3, :3].T
    out[:3, 3] = -m[:3, :3].T @ m[:3, 3]
    return out


# ---------------------------------------------------------------------------
# 팔 모델
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Joint:
    name: str
    child_link: str
    origin: np.ndarray  # 부모 링크 → 관절 (4×4)
    axis: np.ndarray  # 관절 좌표 기준 회전축
    lower: float
    upper: float
    velocity: float


class ArmModel:
    """회전 관절로 이어진 팔. 좌표는 모두 팔 베이스(base_link) 기준."""

    def __init__(self, joints: Sequence[Joint], tcp: np.ndarray, spheres: dict[str, np.ndarray] | None = None,
                 base_link: str = "base_link", name: str = "") -> None:
        if not joints:
            raise ValueError("관절이 없음")
        self.joints = tuple(joints)
        self.tcp = np.asarray(tcp, dtype=float)
        self.base_link = base_link
        self.name = name
        self.n = len(self.joints)
        self.lower = np.array([j.lower for j in self.joints])
        self.upper = np.array([j.upper for j in self.joints])
        self.velocity = np.array([j.velocity for j in self.joints])
        links = [base_link] + [j.child_link for j in self.joints]
        self.link_names = tuple(links)
        spheres = spheres or {}
        unknown = set(spheres) - set(links)
        if unknown:
            raise ValueError(f"충돌 구에 모르는 링크: {sorted(unknown)}")
        self._spheres = [np.asarray(spheres.get(n, np.zeros((0, 4))), dtype=float).reshape(-1, 4) for n in links]
        self.sphere_radii = np.concatenate([s[:, 3] for s in self._spheres])
        self.sphere_links = tuple(n for n, s in zip(links, self._spheres) for _ in range(len(s)))

    # ------------------------------------------------------------------ 읽기
    @classmethod
    def from_config(cls, cfg: dict[str, Any]) -> ArmModel:
        joints = [
            Joint(j["name"], j["child_link"], origin_matrix(j["xyz"], j["rpy"]),
                  np.asarray(j["axis"], dtype=float) / np.linalg.norm(j["axis"]),
                  float(j["lower"]), float(j["upper"]), float(j.get("velocity", 0.0)))
            for j in cfg["joints"]
        ]
        tcp = origin_matrix(cfg["tcp"]["xyz"], cfg["tcp"]["rpy"])
        spheres = {k: np.asarray(v, dtype=float).reshape(-1, 4)
                   for k, v in (cfg.get("collision_spheres") or {}).items()}
        return cls(joints, tcp, spheres, cfg.get("base_link", "base_link"), cfg.get("name", ""))

    @classmethod
    def load(cls, path: str | Path) -> ArmModel:
        import yaml  # 읽을 때만 필요

        return cls.from_config(yaml.safe_load(Path(path).read_text()))

    # ------------------------------------------------------------------ FK
    def _check(self, q: Sequence[float]) -> np.ndarray:
        q = np.asarray(q, dtype=float)
        if q.shape != (self.n,):
            raise ValueError(f"관절각은 {self.n}개: {q.shape}")
        return q

    def link_frames(self, q: Sequence[float]) -> list[np.ndarray]:
        """[베이스, 링크 1, …, 링크 n]의 자세 (4×4)."""
        q = self._check(q)
        frames = [np.eye(4)]
        m = np.eye(4)
        for j, qi in zip(self.joints, q):
            m = m @ j.origin
            m[:3, :3] = m[:3, :3] @ axis_rotation(j.axis, qi)
            frames.append(m)
        return frames

    def fk(self, q: Sequence[float]) -> np.ndarray:
        return self.link_frames(q)[-1] @ self.tcp

    def sphere_world(self, q: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
        """충돌 구 (중심 (N, 3), 반지름 (N,)). 순서는 sphere_links와 같다."""
        frames = self.link_frames(q)
        centers = [(f[:3, :3] @ s[:, :3].T + f[:3, 3:4]).T for f, s in zip(frames, self._spheres) if len(s)]
        if not centers:
            return np.zeros((0, 3)), np.zeros(0)
        return np.concatenate(centers, axis=0), self.sphere_radii

    def within_limits(self, q: Sequence[float], tol: float = 1e-9) -> bool:
        q = self._check(q)
        return bool(np.all(q >= self.lower - tol) and np.all(q <= self.upper + tol))

    # ------------------------------------------------------------------ IK 내부
    def _points_and_jacobian(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """TCP 위 세 점의 위치 (9,), 야코비안 (9, n), TCP 자세."""
        axes, origins = [], []
        m = np.eye(4)
        for j, qi in zip(self.joints, q):
            m = m @ j.origin
            axes.append(m[:3, :3] @ j.axis)
            origins.append(m[:3, 3].copy())
            m[:3, :3] = m[:3, :3] @ axis_rotation(j.axis, qi)
        t = m @ self.tcp
        pts = _three_points(t)
        jac = np.zeros((9, self.n))
        for i, (a, o) in enumerate(zip(axes, origins)):
            ax, ay, az = float(a[0]), float(a[1]), float(a[2])
            for k in range(3):  # a × (pts[k] − o). np.cross 는 3벡터 하나에 20 µs 가 들어 IK 시간의 70 % 였다 (12-18)
                bx, by, bz = float(pts[k, 0] - o[0]), float(pts[k, 1] - o[1]), float(pts[k, 2] - o[2])
                r = 3 * k
                jac[r, i] = ay * bz - az * by
                jac[r + 1, i] = az * bx - ax * bz
                jac[r + 2, i] = ax * by - ay * bx
        return pts.reshape(9), jac, t


def _three_points(t: np.ndarray) -> np.ndarray:
    p = t[:3, 3]
    return np.stack([p, p + _POINT_ARM * t[:3, 0], p + _POINT_ARM * t[:3, 2]])


# ---------------------------------------------------------------------------
# IK
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class IKResult:
    q: np.ndarray
    success: bool
    position_error: float  # m
    rotation_error_deg: float
    iterations: int


def _nearest_equivalent(arm: ArmModel, q: np.ndarray, ref: np.ndarray) -> np.ndarray:
    """한 바퀴 이상 도는 관절은 ref에 가장 가까운 같은 자세(2π 차이)로 옮긴다."""
    out = q.copy()
    for i in range(arm.n):
        k = round((ref[i] - out[i]) / _TWO_PI)
        while k != 0:
            cand = out[i] + k * _TWO_PI
            if arm.lower[i] - 1e-9 <= cand <= arm.upper[i] + 1e-9:
                out[i] = cand
                break
            k -= 1 if k > 0 else -1
    return out


def solve_ik(arm: ArmModel, target: np.ndarray, seeds: Iterable[Sequence[float]],
             pos_tol: float = 1e-4, rot_tol_deg: float = 0.05, max_iter: int = 100,
             damping: float = 0.02, max_step: float = 0.35) -> IKResult:
    """목표 TCP 자세(4×4, 팔 베이스 기준)의 관절각. 씨앗을 순서대로 시도해 먼저 수렴한 해를 돌려준다.

    수렴한 해가 없으면 success = False와 함께 가장 가까이 간 결과를 돌려준다.
    """
    target = np.asarray(target, dtype=float)
    goal = _three_points(target).reshape(9)
    best: IKResult | None = None
    total = 0
    for seed in seeds:
        ref = arm._check(seed)
        q = np.clip(ref, arm.lower, arm.upper)
        lam = damping
        _, jac, t = arm._points_and_jacobian(q)
        err = goal - _three_points(t).reshape(9)
        cost = float(err @ err)
        it = 0
        for it in range(1, max_iter + 1):
            if (float(np.linalg.norm(err[:3])) <= pos_tol
                    and rotation_angle_deg(t[:3, :3], target[:3, :3]) <= rot_tol_deg):
                break
            step = jac.T @ np.linalg.solve(jac @ jac.T + (lam ** 2) * np.eye(9), err)
            big = float(np.max(np.abs(step)))
            if big > max_step:
                step *= max_step / big
            q_new = np.clip(q + step, arm.lower, arm.upper)
            pts_n, jac_n, t_n = arm._points_and_jacobian(q_new)
            err_n = goal - pts_n
            cost_n = float(err_n @ err_n)
            if cost_n < cost:  # 받아들이고 감쇠를 줄인다
                q, jac, t, err, cost = q_new, jac_n, t_n, err_n, cost_n
                lam = max(lam * 0.5, 1e-4)
            else:  # 거절하고 감쇠를 키운다
                if lam >= 1.0:
                    break
                lam = min(lam * 4.0, 1.0)
        total += it
        pos_err = float(np.linalg.norm(err[:3]))
        rot_err = rotation_angle_deg(t[:3, :3], target[:3, :3])
        ok = pos_err <= pos_tol and rot_err <= rot_tol_deg
        res = IKResult(_nearest_equivalent(arm, q, ref) if ok else q, ok, pos_err, rot_err, total)
        if ok:
            return res
        if best is None or (pos_err + math.radians(rot_err) * _POINT_ARM) < (
                best.position_error + math.radians(best.rotation_error_deg) * _POINT_ARM):
            best = res
    if best is None:
        raise ValueError("씨앗이 하나도 없음")
    return IKResult(best.q, False, best.position_error, best.rotation_error_deg, total)


def ik_path(arm: ArmModel, poses: Sequence[np.ndarray], q_start: Sequence[float],
            max_joint_step: float = 0.35, **ik_kwargs: Any) -> list[np.ndarray] | None:
    """이어진 자세열을 앞 해를 씨앗으로 차례로 푼다. 하나라도 안 풀리거나 관절이 max_joint_step보다 크게 튀면 None."""
    q = arm._check(q_start).copy()
    out: list[np.ndarray] = []
    for pose in poses:
        r = solve_ik(arm, pose, [q], **ik_kwargs)
        if not r.success or float(np.max(np.abs(r.q - q))) > max_joint_step:
            return None
        q = r.q
        out.append(q.copy())
    return out


def interpolate_line(start: np.ndarray, end_position: Sequence[float], step: float) -> list[np.ndarray]:
    """자세(회전)는 그대로 두고 위치만 직선으로 옮기는 자세열 (시작점 제외, 끝점 포함)."""
    p0 = start[:3, 3]
    p1 = np.asarray(end_position, dtype=float)
    dist = float(np.linalg.norm(p1 - p0))
    n = max(1, int(math.ceil(dist / step - 1e-9)))
    out = []
    for k in range(1, n + 1):
        m = start.copy()
        m[:3, 3] = p0 + (p1 - p0) * (k / n)
        out.append(m)
    return out
