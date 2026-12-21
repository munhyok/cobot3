"""빈 상자(T0) 바닥 평면 맞춤과 자세·벽 점검 (설계 문서 8.4 T0, 5.1, 9.5).

    fit_floor_plane    : 바닥 점으로 평면 맞춤 → FloorPlane (높이 h = n·p + d)
    check_walls        : 안쪽 벽 네 면의 위치·각도 (보이는 벽만)
    check_empty_crate  : T0 전체 점검 → FloorCheckResult (READY 허용 여부, 오류 코드)

입력 점은 camera_model.CameraModel.backproject 결과(crate_seat, m)이며 NaN 점은 무시한다.
구역 편향 b_z는 height_map.py에서 계산한다 (높이맵 처리 단계를 빈 바닥에 적용한 결과이므로).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .error_codes import CAMERA_INVALID, CRATE_POSE_INVALID
from .types import CrateGeometry


class FloorPlaneError(ValueError):
    def __init__(self, code: str, message: str) -> None:
        super().__init__(f"{code}: {message}")
        self.code = code


@dataclass(frozen=True)
class FloorCheckParams:
    """T0 점검 파라미터 (설계 8.4, 5.1의 제안값)."""

    wall_margin: float = 0.020  # 평면 맞춤에 쓰는 바닥 점: 벽에서 이만큼 떨어진 점만
    z_band: float = 0.015  # 평면 맞춤에 쓰는 바닥 점: |z| < z_band
    inlier_residual: float = 0.005  # 두 번째 맞춤에서 뺄 잔차
    max_rms: float = 0.003  # 평면 잔차 RMS 상한 → 넘으면 CAMERA_INVALID
    min_points: int = 1000  # 평면 맞춤 최소 점 수
    max_offset: float = 0.005  # 바닥 높이 어긋남 상한 (원점에서)
    max_tilt_deg: float = 1.0  # 바닥 기울기 상한
    wall_band: float = 0.030  # 예상 벽 위치 ±이 안의 점을 벽 점으로
    wall_z_min: float = 0.020  # 벽 점 높이 하한 (바닥 제외)
    wall_top_clearance: float = 0.010  # 벽 점 높이 상한 = 상자 깊이 − 이 값 (테두리 윗면 제외)
    wall_min_points: int = 200  # 이보다 적으면 그 벽은 점검하지 않음 (보이지 않는 벽)
    max_wall_offset: float = 0.005  # 벽 위치 어긋남 상한
    max_wall_angle_deg: float = 1.0  # 벽 각도 어긋남 상한


@dataclass(frozen=True)
class FloorPlane:
    """바닥 평면. 높이 h(p) = n·p + d (위쪽이 양수, m)."""

    normal: tuple[float, float, float]
    d: float
    rms: float
    n_points: int

    def height(self, points: np.ndarray) -> np.ndarray:
        """점 (..., 3) → 바닥 평면까지의 부호 있는 거리 (...)."""
        return np.asarray(points, dtype=np.float64) @ np.asarray(self.normal) + self.d

    @property
    def offset(self) -> float:
        """crate_seat 원점 (0, 0)에서 평면의 z (예상 0)."""
        return -self.d / self.normal[2]

    @property
    def tilt_deg(self) -> float:
        return float(np.degrees(np.arccos(np.clip(self.normal[2], -1.0, 1.0))))


@dataclass(frozen=True)
class WallCheck:
    """벽 하나의 점검 결과.

    name: '+x', '-x', '+y', '-y' (crate_seat 기준 벽 방향)
    shift: 측정 위치 − 예상 위치 (벽 바깥 방향이 양수, m). 음수면 벽이 안쪽에 있음
    angle_deg: 벽 방향 어긋남
    checked: 점이 충분해 점검했는지 (False면 shift, angle_deg는 NaN)
    """

    name: str
    shift: float
    angle_deg: float
    n_points: int
    checked: bool
    ok: bool


@dataclass(frozen=True)
class FloorCheckResult:
    ok: bool
    error_code: str  # '' / CAMERA_INVALID / CRATE_POSE_INVALID
    message: str
    plane: FloorPlane | None
    walls: tuple[WallCheck, ...]


def _valid_points(points: np.ndarray) -> np.ndarray:
    p = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    return p[np.all(np.isfinite(p), axis=1)]


def _fit_plane(p: np.ndarray) -> tuple[np.ndarray, float]:
    c = p.mean(axis=0)
    _, _, vt = np.linalg.svd(p - c, full_matrices=False)
    n = vt[-1]
    if n[2] < 0:
        n = -n
    return n, float(-n @ c)


def fit_floor_plane(points: np.ndarray, crate: CrateGeometry,
                    params: FloorCheckParams | None = None) -> FloorPlane:
    """벽에서 떨어진 |z| < z_band 점으로 평면을 맞추고, 잔차가 큰 점을 빼고 한 번 더 맞춘다.

    점이 모자라거나 잔차 RMS가 크면 FloorPlaneError(CAMERA_INVALID).
    """
    params = params or FloorCheckParams()
    p = _valid_points(points)
    hx = crate.inner_x / 2 - params.wall_margin
    hy = crate.inner_y / 2 - params.wall_margin
    sel = p[(np.abs(p[:, 0]) <= hx) & (np.abs(p[:, 1]) <= hy) & (np.abs(p[:, 2]) < params.z_band)]
    if len(sel) < params.min_points:
        raise FloorPlaneError(CAMERA_INVALID, f"바닥 점 {len(sel)}개 < {params.min_points}")
    n, d = _fit_plane(sel)
    inl = sel[np.abs(sel @ n + d) <= params.inlier_residual]
    if len(inl) < params.min_points:
        raise FloorPlaneError(CAMERA_INVALID, f"평면 근처 점 {len(inl)}개 < {params.min_points}")
    n, d = _fit_plane(inl)
    rms = float(np.sqrt(np.mean((inl @ n + d) ** 2)))
    plane = FloorPlane((float(n[0]), float(n[1]), float(n[2])), d, rms, len(inl))
    if rms > params.max_rms:
        raise FloorPlaneError(CAMERA_INVALID, f"바닥 평면 잔차 RMS {rms * 1000:.1f} mm > {params.max_rms * 1000:.1f} mm")
    return plane


def check_walls(points: np.ndarray, crate: CrateGeometry, plane: FloorPlane | None = None,
                params: FloorCheckParams | None = None,
                camera_position: np.ndarray | None = None) -> tuple[WallCheck, ...]:
    """안쪽 벽 네 면의 위치·각도. 높이는 plane이 있으면 평면 기준, 없으면 z.

    camera_position(crate_seat)을 주면 안쪽 면이 카메라 반대쪽을 향하는 벽은 점검하지 않는다.
    (상자 바깥 위에 있는 카메라는 가까운 벽의 바깥 면을 보므로, 그 점을 안쪽 면으로 오인하지 않게)
    """
    params = params or FloorCheckParams()
    p = _valid_points(points)
    h = plane.height(p) if plane is not None else p[:, 2]
    in_height = (h >= params.wall_z_min) & (h <= crate.depth - params.wall_top_clearance)
    results = []
    for axis, half_len, half_other, name_axis in ((0, crate.inner_x / 2, crate.inner_y / 2, "x"),
                                                    (1, crate.inner_y / 2, crate.inner_x / 2, "y")):
        other = 1 - axis
        for sign in (1, -1):
            name = f"{'+' if sign > 0 else '-'}{name_axis}"
            # 안쪽 면(sign·x = half_len)은 상자 안쪽을 향함 → 카메라가 그 평면보다 안쪽에 있어야 보임
            if camera_position is not None and sign * float(camera_position[axis]) >= half_len:
                results.append(WallCheck(name, float("nan"), float("nan"), 0, False, True))
                continue
            near = (
                in_height
                & (np.abs(sign * p[:, axis] - half_len) <= params.wall_band)
                & (np.abs(p[:, other]) <= half_other - params.wall_margin)
            )
            w = p[near]
            if len(w) < params.wall_min_points:
                results.append(WallCheck(name, float("nan"), float("nan"), len(w), False, True))
                continue
            shift = float(np.median(sign * w[:, axis]) - half_len)
            # 벽 위치를 다른 축의 1차식으로 맞춘 기울기 → 각도
            a = np.polyfit(w[:, other], w[:, axis], 1)[0]
            angle = float(np.degrees(np.arctan(abs(a))))
            ok = abs(shift) <= params.max_wall_offset and angle <= params.max_wall_angle_deg
            results.append(WallCheck(name, shift, angle, len(w), True, ok))
    return tuple(results)


def check_empty_crate(points: np.ndarray, crate: CrateGeometry,
                      params: FloorCheckParams | None = None,
                      camera_position: np.ndarray | None = None) -> FloorCheckResult:
    """T0 점검. 바닥 평면 → 바닥 어긋남·기울기 → 벽 위치·각도.

    - 평면을 못 맞추면 CAMERA_INVALID
    - 바닥·벽이 어긋났거나, X 벽과 Y 벽을 하나씩도 못 보면 CRATE_POSE_INVALID
    camera_position: crate_seat 기준 카메라 위치 (CameraModel.position). 실제 사용 시 반드시 넘긴다.
    """
    params = params or FloorCheckParams()
    try:
        plane = fit_floor_plane(points, crate, params)
    except FloorPlaneError as e:
        return FloorCheckResult(False, e.code, str(e), None, ())

    walls = check_walls(points, crate, plane, params, camera_position)
    problems = []
    if abs(plane.offset) > params.max_offset:
        problems.append(f"바닥 높이 어긋남 {plane.offset * 1000:.1f} mm")
    if plane.tilt_deg > params.max_tilt_deg:
        problems.append(f"바닥 기울기 {plane.tilt_deg:.2f}°")
    for w in walls:
        if w.checked and not w.ok:
            problems.append(f"벽 {w.name} 위치 {w.shift * 1000:+.1f} mm, 각도 {w.angle_deg:.2f}°")
    seen_x = any(w.checked for w in walls if w.name.endswith("x"))
    seen_y = any(w.checked for w in walls if w.name.endswith("y"))
    if not (seen_x and seen_y):
        problems.append("X 벽과 Y 벽을 하나씩 이상 보지 못함")
    if problems:
        return FloorCheckResult(False, CRATE_POSE_INVALID, "; ".join(problems), plane, walls)
    return FloorCheckResult(True, "", "ok", plane, walls)
