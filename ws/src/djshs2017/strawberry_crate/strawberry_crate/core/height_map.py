"""구역 높이맵 (설계 문서 8.4 e~k, T0 구역 편향 b_z). 2026-12-12: 손목 카메라·채움 비율 방식으로 변경.

    HeightMapper.compute   : 역투영한 점 + T0 바닥 평면 → 구역 최고 높이·평균 높이·커버리지 (HeightMap)
    HeightMapper.zone_bias : 빈 상자(T0) 점으로 구역 편향 b_z

처리 순서
    e. 높이 h = 바닥 평면까지 거리. 딸기 마스크를 주면 마스크 밖 = 0, 마스크 경계(축소로 빠진 부분) = 버림
    f. 자기 가림: self_mask(그리퍼·쥔 딸기 픽셀)와 상자 안쪽 위로 깊이 + arm_margin보다 높은 점은 버린다
       (손목 카메라라 쥔 딸기·손가락이 영상에 들어오는 것이 정상). 버린 점이 상자 위 점의 max_high_fraction을
       넘으면 상자가 너무 많이 가려진 것이므로 측정 무효
       h < min_height, 상자 안쪽(벽 제외 폭 안쪽) 밖의 점은 버림
    g. 5 mm 격자 칸마다 최대 h
    h. 그림자 채우기: 빈 칸은 카메라 쪽으로 shadow_reach 안에 있는 측정 칸들의 최댓값 (항상 실제 이상)
    i. 격자에 3×3 중앙값 (빈 칸은 그대로)
    j. 구역 최고 높이 = 측정 창 최댓값 − b_z. 채워진 칸이 min_coverage 미만이면 UNKNOWN(NaN)
       → 놓는 높이(파지 위치 = 최고 높이 + 30 mm)와 가득 참(40 mm) 판정에 쓴다
    k. 구역 평균 높이 = 측정 창에서 min_fill_height 이상인 칸 높이의 합 ÷ 채워진 칸 수 (낮은 칸은 0으로 침)
       → 채움 비율(zone_selector: 평균 높이 ÷ fill_ref_height)의 재료. 딸기가 굴러 옆 칸으로 가면 그 칸 값이 오른다
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.lib.stride_tricks import sliding_window_view

from .depth_filter import nan_median3
from .error_codes import ARM_CLEARANCE_FAILED
from .floor_plane import FloorPlane
from .types import Rect, ZoneGrid


@dataclass(frozen=True)
class HeightMapParams:
    """높이맵 파라미터 (설계 8.4, 8.7 제안값)."""

    bin_size: float = 0.005  # 격자 칸 크기
    min_height: float = -0.010  # 이보다 낮은 점은 버림
    arm_margin: float = 0.050  # 상자 깊이 + 이 값보다 높은 점 = 팔
    max_high_fraction: float = 0.30  # 상자 위 점 중 버린 점(그리퍼·쥔 딸기)이 이 비율을 넘으면 측정 무효
    shadow_reach: float = 0.060  # 그림자 채우기 거리 (카메라 쪽)
    min_coverage: float = 0.60  # 구역 커버리지 하한
    mask_erode_px: int = 1  # 딸기 마스크 축소 픽셀 (경계 튐 제거)
    min_fill_height: float = 0.008  # 평균 높이 계산에서 이보다 낮은 칸은 0 (빈 바닥 잡음 제외)

    def __post_init__(self) -> None:
        if not self.bin_size > 0:
            raise ValueError(f"bin_size는 양수: {self.bin_size}")
        if not 0 < self.min_coverage <= 1:
            raise ValueError(f"min_coverage는 (0, 1]: {self.min_coverage}")
        if not 0 < self.max_high_fraction <= 1:
            raise ValueError(f"max_high_fraction은 (0, 1]: {self.max_high_fraction}")
        if self.mask_erode_px < 0 or self.shadow_reach < 0 or self.min_fill_height < 0:
            raise ValueError("mask_erode_px, shadow_reach, min_fill_height는 0 이상")


@dataclass(frozen=True)
class HeightMap:
    """높이맵 결과. 배열 i번째 = 구역 id i. 높이는 m, NaN = UNKNOWN.

    zone_raw_max: b_z를 빼기 전 값 (T0에서는 이것이 b_z)
    grid: 필터 후 5 mm 격자 (ny, nx), 빈 칸 NaN. grid[iy, ix] 칸 중심 = origin + (ix + ½, iy + ½)·bin_size
    measured / shadow_filled: 실제 측정된 칸 / 그림자 채우기로 채운 칸
    zone_mean_height: 구역 평균 높이 (채움 비율의 재료). UNKNOWN 구역은 NaN
    arm_in_view: 그리퍼·쥔 딸기가 상자를 너무 많이 가려 무효가 된 경우 True
    """

    zone_height: np.ndarray
    zone_coverage: np.ndarray
    zone_raw_max: np.ndarray
    zone_mean_height: np.ndarray
    valid: bool
    arm_in_view: bool
    error_code: str
    grid: np.ndarray
    measured: np.ndarray
    shadow_filled: np.ndarray
    origin: tuple[float, float]
    bin_size: float
    n_points: int

    @property
    def unknown(self) -> np.ndarray:
        return np.isnan(self.zone_height)


def erode_mask(mask: np.ndarray, radius: int) -> np.ndarray:
    """정사각형 (2r+1)×(2r+1) 침식. 영상 밖은 False로 본다."""
    m = np.asarray(mask, dtype=bool)
    if radius <= 0:
        return m.copy()
    k = 2 * radius + 1
    padded = np.pad(m, radius, mode="constant", constant_values=False)
    return sliding_window_view(padded, (k, k)).all(axis=(-1, -2))


class HeightMapper:
    """한 상자 종류의 구역 격자로 높이맵을 계산한다."""

    def __init__(self, grid: ZoneGrid, params: HeightMapParams | None = None) -> None:
        self.grid = grid
        self.params = params or HeightMapParams()
        b = self.params.bin_size
        w = grid.params.wall_exclusion
        self.area = Rect(-grid.crate.inner_x / 2 + w, grid.crate.inner_x / 2 - w,
                         -grid.crate.inner_y / 2 + w, grid.crate.inner_y / 2 - w)
        self.origin = (self.area.xmin, self.area.ymin)
        self.nx = int(np.ceil(self.area.width / b - 1e-9))
        self.ny = int(np.ceil(self.area.height / b - 1e-9))
        xc = self.origin[0] + (np.arange(self.nx) + 0.5) * b
        yc = self.origin[1] + (np.arange(self.ny) + 0.5) * b
        self.bin_x, self.bin_y = np.meshgrid(xc, yc)  # (ny, nx) 칸 중심

        def rect_mask(r: Rect) -> np.ndarray:
            return (self.bin_x >= r.xmin) & (self.bin_x <= r.xmax) & (self.bin_y >= r.ymin) & (self.bin_y <= r.ymax)

        self.cell_masks = [rect_mask(z.cell) for z in grid.zones]
        for z, m in zip(grid.zones, self.cell_masks):
            if not m.any():
                raise ValueError(f"구역 {z.id} 측정 창에 격자 칸이 없음")

    # ------------------------------------------------------------------
    def _shadow_fill(self, grid: np.ndarray, measured: np.ndarray, camera_xy: np.ndarray) -> np.ndarray:
        """빈 칸마다 카메라 쪽 방향으로 shadow_reach 안의 측정 칸 최댓값. 채울 값이 없으면 NaN."""
        b = self.params.bin_size
        steps = int(np.floor(self.params.shadow_reach / b + 1e-9))
        out = np.full(grid.shape, np.nan)
        empty = ~measured
        if steps == 0 or not empty.any():
            return out
        ex, ey = self.bin_x[empty], self.bin_y[empty]
        vx, vy = camera_xy[0] - ex, camera_xy[1] - ey
        norm = np.hypot(vx, vy)
        ok = norm > 1e-9
        ux = np.where(ok, vx / np.where(ok, norm, 1), 0.0)
        uy = np.where(ok, vy / np.where(ok, norm, 1), 0.0)
        k = np.arange(1, steps + 1) * b
        sx = ex[:, None] + ux[:, None] * k[None, :]
        sy = ey[:, None] + uy[:, None] * k[None, :]
        ix = np.floor((sx - self.origin[0]) / b).astype(int)
        iy = np.floor((sy - self.origin[1]) / b).astype(int)
        inside = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        ixc, iyc = np.clip(ix, 0, self.nx - 1), np.clip(iy, 0, self.ny - 1)
        vals = np.where(inside & measured[iyc, ixc], grid[iyc, ixc], -np.inf)
        best = vals.max(axis=1)
        best[~ok] = -np.inf
        out[empty] = np.where(np.isfinite(best), best, np.nan)
        return out

    def compute(self, points: np.ndarray, plane: FloorPlane, camera_position: np.ndarray,
                mask: np.ndarray | None = None, zone_bias: np.ndarray | None = None,
                self_mask: np.ndarray | None = None) -> HeightMap:
        """points: (H, W, 3) crate_seat 점 (NaN = 측정 실패). mask: (H, W) 딸기 마스크 (없으면 깊이만 사용).

        zone_bias: T0 구역 편향 b_z (구역 수 길이). 없으면 0.
        self_mask: (H, W) 그리퍼·쥔 딸기 픽셀 (True = 버림). 없으면 높이 기준으로만 버린다.
        """
        p = self.params
        n_zones = len(self.grid.zones)
        pts = np.asarray(points, dtype=np.float64)
        if pts.ndim != 3 or pts.shape[-1] != 3:
            raise ValueError(f"points는 (H, W, 3)이어야 함: {pts.shape}")
        bias = np.zeros(n_zones) if zone_bias is None else np.asarray(zone_bias, dtype=np.float64)
        if bias.shape != (n_zones,):
            raise ValueError(f"zone_bias 길이 {bias.shape} ≠ 구역 수 {n_zones}")

        h = plane.height(pts)  # (H, W)
        x, y = pts[..., 0], pts[..., 1]
        finite = np.isfinite(h)

        # f. 자기 가림 (마스크로 0을 만들기 전 높이)
        crate = self.grid.crate
        over_crate = finite & (np.abs(x) <= crate.inner_x / 2) & (np.abs(y) <= crate.inner_y / 2)
        own = over_crate & (h > crate.depth + p.arm_margin)
        if self_mask is not None:
            sm = np.asarray(self_mask, dtype=bool)
            if sm.shape != h.shape:
                raise ValueError(f"self_mask 크기 {sm.shape} ≠ 점 {h.shape}")
            own |= sm & finite
        n_over = int(np.count_nonzero(over_crate | own))
        if n_over and np.count_nonzero(own) > p.max_high_fraction * n_over:
            nan = np.full(n_zones, np.nan)
            empty_grid = np.full((self.ny, self.nx), np.nan)
            no = np.zeros((self.ny, self.nx), dtype=bool)
            return HeightMap(nan, np.zeros(n_zones), nan.copy(), nan.copy(), False, True, ARM_CLEARANCE_FAILED,
                             empty_grid, no, no.copy(), self.origin, p.bin_size, 0)
        h = np.where(own, np.nan, h)
        finite = np.isfinite(h)

        # e. 딸기 마스크
        if mask is not None:
            m = np.asarray(mask, dtype=bool)
            if m.shape != h.shape:
                raise ValueError(f"mask 크기 {m.shape} ≠ 점 {h.shape}")
            core = erode_mask(m, p.mask_erode_px)
            h = np.where(m, h, 0.0)
            h = np.where(m & ~core, np.nan, h)
            finite = np.isfinite(h)

        # f. 점 고르기
        a = self.area
        keep = finite & (h >= p.min_height) & (x >= a.xmin) & (x < a.xmax) & (y >= a.ymin) & (y < a.ymax)
        hv, xv, yv = h[keep], x[keep], y[keep]

        # g. 칸별 최댓값
        b = p.bin_size
        ix = np.clip(np.floor((xv - self.origin[0]) / b).astype(int), 0, self.nx - 1)
        iy = np.clip(np.floor((yv - self.origin[1]) / b).astype(int), 0, self.ny - 1)
        flat = np.full(self.ny * self.nx, -np.inf)
        np.maximum.at(flat, iy * self.nx + ix, hv)
        grid = flat.reshape(self.ny, self.nx)
        measured = np.isfinite(grid)
        grid[~measured] = np.nan

        # h. 그림자 채우기
        cam = np.asarray(camera_position, dtype=np.float64)
        fill = self._shadow_fill(grid, measured, cam[:2])
        shadow_filled = np.isfinite(fill)
        grid = np.where(shadow_filled, fill, grid)

        # i. 3×3 중앙값
        grid = nan_median3(grid)

        # j, k. 구역 최고 높이·평균 높이
        raw = np.full(n_zones, np.nan)
        cov = np.zeros(n_zones)
        mean = np.full(n_zones, np.nan)
        for i in range(n_zones):
            v = grid[self.cell_masks[i]]
            ok = np.isfinite(v)
            cov[i] = ok.mean()
            if cov[i] >= p.min_coverage:
                raw[i] = np.nanmax(v)
                vv = v[ok]
                mean[i] = float(np.where(vv >= p.min_fill_height, vv, 0.0).sum() / vv.size)

        return HeightMap(raw - bias, cov, raw, mean, True, False, "", grid, measured, shadow_filled,
                         self.origin, b, int(hv.size))

    def zone_bias(self, empty_points: np.ndarray, plane: FloorPlane, camera_position: np.ndarray,
                  mask: np.ndarray | None = None) -> np.ndarray:
        """T0 빈 상자에 같은 처리를 적용한 구역 최댓값 = b_z (설계 8.4 T0 6). UNKNOWN 구역은 NaN."""
        hm = self.compute(empty_points, plane, camera_position, mask)
        if not hm.valid:
            raise ValueError(f"T0 높이맵 무효: {hm.error_code}")
        return hm.zone_raw_max.copy()
