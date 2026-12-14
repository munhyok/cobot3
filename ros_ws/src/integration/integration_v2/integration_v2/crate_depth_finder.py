"""D455 Depth 기반 적재 상자 내부 빈 공간(최저 높이 셀) 자동 탐색 모듈 (순수 NumPy)."""

from __future__ import annotations

from typing import Any, Dict, Optional, Tuple

import numpy as np


def decode_depth_image_m(
    height: int, width: int, encoding: str, data: bytes
) -> Optional[np.ndarray]:
    """Decode ROS 2 Image (32FC1 or 16UC1 mm) into HxW float32 depth array in meters."""
    if height <= 0 or width <= 0 or not data:
        return None
    enc = encoding.strip().upper()
    if enc == '32FC1':
        arr = np.frombuffer(data, dtype=np.float32)
        if arr.size < height * width:
            return None
        return arr[: height * width].reshape((height, width))
    if enc in ('16UC1', 'MONO16'):
        arr = np.frombuffer(data, dtype=np.uint16)
        if arr.size < height * width:
            return None
        return arr[: height * width].reshape((height, width)).astype(np.float32) * 0.001
    return None


def find_emptiest_crate_slot(
    depth_m: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    T_base_cam: np.ndarray,
    crate_center_xyz: Tuple[float, float, float] = (0.94, 0.0, 0.06),
    rows: int = 3,
    cols: int = 3,
    spacing_x_m: float = 0.075,
    spacing_y_m: float = 0.075,
    release_height_m: float = 0.060,
    stride: int = 4,
    min_depth_m: float = 0.10,
    max_depth_m: float = 1.25,
    min_cell_pts: int = 5,
) -> Optional[Tuple[np.ndarray, Dict[str, Any]]]:
    """Build a 3D heightmap of the crate interior in `m0609_base` and pick the lowest (emptiest) cell.

    Returns:
        `(target_xyz_base, diag_dict)` or `None` if insufficient crate points are visible.
    """
    if depth_m is None or depth_m.ndim != 2 or fx <= 0.0 or fy <= 0.0:
        return None

    h, w = depth_m.shape
    vs = np.arange(0, h, max(1, int(stride)), dtype=np.float32)
    us = np.arange(0, w, max(1, int(stride)), dtype=np.float32)
    uu, vv = np.meshgrid(us, vs)
    dd = depth_m[0:h:max(1, int(stride)), 0:w:max(1, int(stride))].astype(np.float32)

    valid = np.isfinite(dd) & (dd >= min_depth_m) & (dd <= max_depth_m)
    if int(np.count_nonzero(valid)) < 20:
        return None

    u_v = uu[valid]
    v_v = vv[valid]
    d_v = dd[valid]

    x_c = (u_v - float(cx)) * d_v / float(fx)
    y_c = (v_v - float(cy)) * d_v / float(fy)
    z_c = d_v
    pts_cam = np.stack((x_c, y_c, z_c), axis=1)  # (N, 3)

    R = np.asarray(T_base_cam[:3, :3], dtype=np.float64)
    t = np.asarray(T_base_cam[:3, 3], dtype=np.float64)
    pts_base = pts_cam.astype(np.float64) @ R.T + t

    cx0, cy0, cz0 = (float(crate_center_xyz[0]), float(crate_center_xyz[1]), float(crate_center_xyz[2]))
    half_x = 0.5 * rows * spacing_x_m
    half_y = 0.5 * cols * spacing_y_m
    in_box = (
        (pts_base[:, 0] >= cx0 - half_x)
        & (pts_base[:, 0] <= cx0 + half_x)
        & (pts_base[:, 1] >= cy0 - half_y)
        & (pts_base[:, 1] <= cy0 + half_y)
        & (pts_base[:, 2] >= cz0 - 0.14)
        & (pts_base[:, 2] <= cz0 + 0.18)
    )
    box_pts = pts_base[in_box]
    if box_pts.shape[0] < 20:
        return None

    best_z = float('inf')
    best_cell: Optional[Tuple[int, int]] = None
    best_xy: Optional[Tuple[float, float]] = None
    cell_heights: Dict[str, float] = {}

    for r in range(rows):
        cell_x = cx0 + (r - (rows - 1) * 0.5) * spacing_x_m
        x_lo, x_hi = cell_x - 0.5 * spacing_x_m, cell_x + 0.5 * spacing_x_m
        for c in range(cols):
            cell_y = cy0 + (c - (cols - 1) * 0.5) * spacing_y_m
            y_lo, y_hi = cell_y - 0.5 * spacing_y_m, cell_y + 0.5 * spacing_y_m
            mask = (
                (box_pts[:, 0] >= x_lo)
                & (box_pts[:, 0] < x_hi)
                & (box_pts[:, 1] >= y_lo)
                & (box_pts[:, 1] < y_hi)
            )
            zs = box_pts[mask, 2]
            if zs.size < min_cell_pts:
                continue
            z_p80 = float(np.percentile(zs, 80))
            cell_heights[f'{r},{c}'] = round(z_p80, 4)
            if z_p80 < best_z:
                best_z = z_p80
                best_cell = (r, c)
                best_xy = (cell_x, cell_y)

    if best_cell is None or best_xy is None:
        return None

    # Release safely above the measured surface (clamped around nominal crate floor + release_height)
    nom_z = cz0 + release_height_m
    target_z = float(np.clip(best_z + release_height_m, nom_z - 0.03, nom_z + 0.08))
    target = np.array([best_xy[0], best_xy[1], target_z], dtype=float)
    diag = {
        'cell': best_cell,
        'z_surface_m': round(best_z, 4),
        'valid_pts': int(box_pts.shape[0]),
        'cells_seen': len(cell_heights),
        'cell_heights': cell_heights,
    }
    return target, diag
