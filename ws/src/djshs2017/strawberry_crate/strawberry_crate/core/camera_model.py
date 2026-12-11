"""상자 카메라 모델: 핀홀 내부 파라미터 + crate_seat 기준 장착 자세 (설계 문서 C6~C8, 8.4).

    Intrinsics      : fx, fy, cx, cy, 영상 크기 (CameraInfo K 또는 화각에서)
    look_at         : 카메라 위치 + 바라보는 점 → crate_seat ← 카메라 광학 프레임 변환 (4×4)
    pose_from_xyz_rpy: 위치 + roll/pitch/yaw → 같은 변환 (실측 장착값용)
    depth_to_meters : 깊이 영상(uint16 mm 또는 float m) → float m, 무효 픽셀은 NaN
    CameraModel     : 역투영(깊이 → crate_seat 3D 점), 투영(3D 점 → 픽셀)

규칙
    - 카메라 프레임은 ROS 광학 프레임: x 오른쪽, y 아래, z 앞.
    - 깊이는 Z 깊이(영상면까지 거리)다. RealSense 기본값, Isaac은 distance_to_image_plane.
    - 깊이를 컬러에 정렬해 쓰므로 내부 파라미터는 컬러 카메라 값이다 (D435 컬러 약 69° × 42°).
    - 왜곡 보정은 하지 않는다 (정렬된 컬러 영상과 Isaac 카메라는 왜곡 없음으로 본다).
    - 픽셀 (0, 0)의 중심이 좌표 0이다 (CameraInfo 규칙). u = fx·x/z + cx.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Sequence

import numpy as np

_ROT_TOL = 1e-6


@dataclass(frozen=True)
class Intrinsics:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError(f"영상 크기는 양수여야 함: {self.width} × {self.height}")
        if not (self.fx > 0 and self.fy > 0):
            raise ValueError(f"초점 거리는 양수여야 함: fx={self.fx}, fy={self.fy}")

    @classmethod
    def from_k(cls, k: Sequence[float], width: int, height: int) -> Intrinsics:
        """CameraInfo.k (행 우선 3×3, 9개) → Intrinsics."""
        k = [float(v) for v in k]
        if len(k) != 9:
            raise ValueError(f"K는 값 9개여야 함: {len(k)}")
        return cls(int(width), int(height), k[0], k[4], k[2], k[5])

    @classmethod
    def from_fov(cls, width: int, height: int, hfov_deg: float, vfov_deg: float) -> Intrinsics:
        """화각에서 공칭 내부 파라미터 (오프라인 계산·합성 영상용). 주점은 영상 중앙."""
        fx = (width / 2) / np.tan(np.radians(hfov_deg) / 2)
        fy = (height / 2) / np.tan(np.radians(vfov_deg) / 2)
        return cls(int(width), int(height), float(fx), float(fy), (width - 1) / 2, (height - 1) / 2)

    @property
    def k(self) -> np.ndarray:
        return np.array([[self.fx, 0.0, self.cx], [0.0, self.fy, self.cy], [0.0, 0.0, 1.0]])

    @property
    def hfov_deg(self) -> float:
        return float(np.degrees(2 * np.arctan((self.width / 2) / self.fx)))

    @property
    def vfov_deg(self) -> float:
        return float(np.degrees(2 * np.arctan((self.height / 2) / self.fy)))


def _transform(rotation: np.ndarray, translation: Sequence[float]) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = np.asarray(translation, dtype=float)
    return t


def look_at(eye: Sequence[float], target: Sequence[float], up: Sequence[float] = (0.0, 0.0, 1.0)) -> np.ndarray:
    """카메라 위치 eye에서 target을 바라볼 때 T_seat_cam (crate_seat ← 카메라 광학 프레임).

    영상의 위쪽이 up 방향을 향하도록 굴림을 정한다. 시선이 up과 평행하면 ValueError.
    """
    eye = np.asarray(eye, dtype=float)
    z = np.asarray(target, dtype=float) - eye
    norm = np.linalg.norm(z)
    if norm < 1e-9:
        raise ValueError("eye와 target이 같음")
    z /= norm
    x = np.cross(z, np.asarray(up, dtype=float))
    if np.linalg.norm(x) < 1e-6:
        raise ValueError("시선이 up 방향과 평행함 (다른 up을 지정)")
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return _transform(np.stack([x, y, z], axis=1), eye)


def pose_from_xyz_rpy(xyz: Sequence[float], rpy: Sequence[float]) -> np.ndarray:
    """T_seat_cam. rpy = (roll, pitch, yaw) rad, R = Rz(yaw)·Ry(pitch)·Rx(roll) (ROS 규칙).

    광학 프레임 자체의 자세를 넣는다 (crate_cam_link가 아니라 그 광학 프레임).
    """
    r, p, y = (float(v) for v in rpy)
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return _transform(rz @ ry @ rx, xyz)


def depth_to_meters(depth: np.ndarray, depth_scale: float = 0.001) -> np.ndarray:
    """정수형 깊이(16UC1, mm 등)는 depth_scale을 곱하고, 실수형(32FC1, m)은 그대로.

    0, 음수, NaN, inf는 측정 실패로 보고 NaN으로 바꾼다.
    """
    depth = np.asarray(depth)
    if np.issubdtype(depth.dtype, np.integer):
        out = depth.astype(np.float64) * depth_scale
    else:
        out = depth.astype(np.float64, copy=True)
    out[~np.isfinite(out) | (out <= 0)] = np.nan
    return out


class CameraModel:
    """핀홀 카메라 + crate_seat 기준 자세."""

    def __init__(self, intrinsics: Intrinsics, t_seat_cam: np.ndarray) -> None:
        t = np.asarray(t_seat_cam, dtype=float)
        if t.shape != (4, 4):
            raise ValueError(f"T_seat_cam은 4×4여야 함: {t.shape}")
        r = t[:3, :3]
        if not np.allclose(r.T @ r, np.eye(3), atol=_ROT_TOL) or abs(np.linalg.det(r) - 1) > _ROT_TOL:
            raise ValueError("T_seat_cam의 회전 부분이 회전행렬이 아님")
        if not np.allclose(t[3], [0, 0, 0, 1]):
            raise ValueError("T_seat_cam 마지막 행은 [0, 0, 0, 1]이어야 함")
        self.intrinsics = intrinsics
        self.t_seat_cam = t
        self._r = r
        self._p = t[:3, 3].copy()
        i = intrinsics
        u = np.arange(i.width, dtype=np.float64)
        v = np.arange(i.height, dtype=np.float64)
        uu, vv = np.meshgrid(u, v)
        # 깊이 1 m일 때의 카메라 프레임 점 (Z 깊이 규칙이므로 z 성분 = 1)
        self._rays = np.stack([(uu - i.cx) / i.fx, (vv - i.cy) / i.fy, np.ones_like(uu)], axis=-1)

    @property
    def position(self) -> np.ndarray:
        """crate_seat 기준 카메라 위치."""
        return self._p.copy()

    @property
    def rays(self) -> np.ndarray:
        """(H, W, 3) 픽셀별 깊이 1 m 점 (카메라 프레임)."""
        return self._rays

    def _check_depth(self, depth_m: np.ndarray) -> np.ndarray:
        depth_m = np.asarray(depth_m, dtype=np.float64)
        shape = (self.intrinsics.height, self.intrinsics.width)
        if depth_m.shape != shape:
            raise ValueError(f"깊이 영상 크기 {depth_m.shape} ≠ 내부 파라미터 {shape}")
        return depth_m

    def backproject_camera(self, depth_m: np.ndarray) -> np.ndarray:
        """깊이 영상 (H, W) m → 카메라 프레임 점 (H, W, 3). 무효 깊이(≤0, NaN, inf)는 NaN."""
        d = self._check_depth(depth_m).copy()
        d[~np.isfinite(d) | (d <= 0)] = np.nan
        return self._rays * d[..., None]

    def backproject(self, depth_m: np.ndarray) -> np.ndarray:
        """깊이 영상 (H, W) m → crate_seat 점 (H, W, 3). 무효 깊이는 NaN."""
        pc = self.backproject_camera(depth_m)
        return pc @ self._r.T + self._p

    def to_camera(self, points_seat: np.ndarray) -> np.ndarray:
        """crate_seat 점 (..., 3) → 카메라 프레임 점 (..., 3)."""
        return (np.asarray(points_seat, dtype=np.float64) - self._p) @ self._r

    def project(self, points_seat: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """crate_seat 점 (..., 3) → (u, v, z). 카메라 뒤(z ≤ 0)는 모두 NaN."""
        pc = self.to_camera(points_seat)
        z = pc[..., 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = self.intrinsics.fx * pc[..., 0] / z + self.intrinsics.cx
            v = self.intrinsics.fy * pc[..., 1] / z + self.intrinsics.cy
        behind = ~(z > 0)
        # 점 하나를 넣으면 0차원 배열 대신 스칼라로 돌려준다
        return (np.where(behind, np.nan, u)[()], np.where(behind, np.nan, v)[()], np.where(behind, np.nan, z)[()])

    def in_image(self, u: np.ndarray, v: np.ndarray) -> np.ndarray:
        """픽셀 좌표가 영상 안에 있는지 (NaN은 False)."""
        i = self.intrinsics
        u, v = np.asarray(u), np.asarray(v)
        with np.errstate(invalid="ignore"):
            return (u >= -0.5) & (u <= i.width - 0.5) & (v >= -0.5) & (v <= i.height - 0.5)


# ---------------------------------------------------------------------------
# 설정 읽기
# ---------------------------------------------------------------------------
def intrinsics_from_config(cfg: dict[str, Any]) -> Intrinsics:
    """config/crate_cam.yaml의 intrinsics: {width, height, hfov_deg, vfov_deg} 또는 {width, height, k}."""
    if "k" in cfg:
        return Intrinsics.from_k(cfg["k"], cfg["width"], cfg["height"])
    return Intrinsics.from_fov(int(cfg["width"]), int(cfg["height"]), float(cfg["hfov_deg"]), float(cfg["vfov_deg"]))


def pose_from_config(cfg: dict[str, Any]) -> np.ndarray:
    """mount: {mode: look_at, eye_m, target_m[, up]} 또는 {mode: xyz_rpy, xyz_m, rpy_rad}."""
    mode = cfg.get("mode", "look_at")
    if mode == "look_at":
        return look_at(cfg["eye_m"], cfg["target_m"], cfg.get("up", (0.0, 0.0, 1.0)))
    if mode == "xyz_rpy":
        return pose_from_xyz_rpy(cfg["xyz_m"], cfg["rpy_rad"])
    raise ValueError(f"mount.mode는 look_at 또는 xyz_rpy: {mode}")


def camera_from_config(cfg: dict[str, Any], robot: str, intrinsics: Intrinsics | None = None) -> CameraModel:
    """crate_cam.yaml 전체 내용 + 로봇 이름 → CameraModel.

    intrinsics를 주면(실행 중 CameraInfo) 설정 파일의 공칭값 대신 쓴다.
    """
    robots = cfg.get("robots", {})
    if robot not in robots:
        raise ValueError(f"crate_cam 설정에 {robot} 없음: {sorted(robots)}")
    intr = intrinsics or intrinsics_from_config(cfg["intrinsics"])
    return CameraModel(intr, pose_from_config(robots[robot]["mount"]))
