"""OpenCV 초록 상자 테두리 실시간 검출 + D455 Depth 빈 공간 탐색 모듈 (순수 NumPy + OpenCV)."""

from __future__ import annotations

import math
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


def decode_rgb_image_bgr(
    height: int, width: int, step: int, encoding: str, data: bytes
) -> Optional[np.ndarray]:
    """Decode ROS 2 Image (rgb8/bgr8/rgba8/bgra8) into HxWx3 uint8 BGR array."""
    if height <= 0 or width <= 0 or not data:
        return None
    enc = encoding.strip().lower()
    if enc in ('rgb8', 'bgr8'):
        ch = 3
    elif enc in ('rgba8', 'bgra8'):
        ch = 4
    else:
        return None
    row_bytes = step if step >= width * ch else width * ch
    arr = np.frombuffer(data, dtype=np.uint8)
    if arr.size < height * row_bytes:
        return None
    img = arr[: height * row_bytes].reshape((height, row_bytes))[:, : width * ch].reshape((height, width, ch))
    if enc == 'rgb8':
        return img[:, :, ::-1].copy()
    if enc == 'rgba8':
        return img[:, :, 2::-1].copy()
    if enc == 'bgra8':
        return img[:, :, :3].copy()
    return img.copy()


def detect_green_crate_pose_3d(
    bgr: np.ndarray,
    depth_m: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    T_base_cam: np.ndarray,
    expected_center_xyz: Tuple[float, float, float] = (0.94, 0.0, 0.06),
    search_radius_xy_m: float = 0.45,
    wall_margin_m: float = 0.065,
    min_depth_m: float = 0.14,
    max_depth_m: float = 1.45,
    hsv_lower: Tuple[int, int, int] = (50, 100, 55),
    hsv_upper: Tuple[int, int, int] = (74, 255, 255),
    min_contour_area_px: float = 400.0,
    stride: int = 2,
    draw_debug: bool = False,
) -> Optional[Dict[str, Any]]:
    """OpenCV HSV로 형광 초록 수확 상자 테두리를 검출하고 Depth+TF로 실시간 3D 중심·회전각·안전 영역을 계산한다.

    실측 HSV (Isaac Sim final_test.usd):
      - 초록 수확 상자: H≈65, S≈164, V≈218 (형광 초록)
      - 덱 컨베이어 벨트: H≈82, S≈111 (청록 -> H>74로 배제)
      - 딸기 잎사귀: H≈48, S≈72 (저채도 -> S<120으로 배제)
    """
    try:
        import cv2
    except ImportError:
        return None

    if bgr is None or depth_m is None or depth_m.ndim != 2 or fx <= 0.0 or fy <= 0.0:
        return None

    dh, dw = depth_m.shape
    if bgr.shape[0] != dh or bgr.shape[1] != dw:
        bgr_aligned = cv2.resize(bgr, (dw, dh), interpolation=cv2.INTER_NEAREST)
    else:
        bgr_aligned = bgr

    hsv = cv2.cvtColor(bgr_aligned, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array(hsv_lower, dtype=np.uint8), np.array(hsv_upper, dtype=np.uint8))
    k_close = cv2.getStructuringElement(cv2.MORPH_RECT, (9, 9))
    k_open = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k_close)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k_open)

    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None

    R = np.asarray(T_base_cam[:3, :3], dtype=np.float64)
    t = np.asarray(T_base_cam[:3, 3], dtype=np.float64)
    ex0, ey0, ez0 = (float(expected_center_xyz[0]), float(expected_center_xyz[1]), float(expected_center_xyz[2]))

    # 가장 크고 예상 로더 위치(search_radius_xy_m 이내)에 있는 초록 상자 컨투어 선택
    cnts_sorted = sorted(cnts, key=cv2.contourArea, reverse=True)
    best_pack = None
    st = max(1, int(stride))
    for cnt in cnts_sorted[:5]:
        area = float(cv2.contourArea(cnt))
        if area < min_contour_area_px:
            break
        filled = np.zeros((dh, dw), dtype=np.uint8)
        cv2.drawContours(filled, [cnt], -1, 255, thickness=cv2.FILLED)

        sub_mask = filled[0:dh:st, 0:dw:st] > 0
        sub_d = depth_m[0:dh:st, 0:dw:st].astype(np.float32)
        valid = sub_mask & np.isfinite(sub_d) & (sub_d >= min_depth_m) & (sub_d <= max_depth_m)
        if int(np.count_nonzero(valid)) < 30:
            continue

        ys_idx, xs_idx = np.nonzero(valid)
        u_v = (xs_idx * st).astype(np.float32)
        v_v = (ys_idx * st).astype(np.float32)
        d_v = sub_d[valid]
        x_c = (u_v - float(cx)) * d_v / float(fx)
        y_c = (v_v - float(cy)) * d_v / float(fy)
        pts_base = np.stack((x_c, y_c, d_v), axis=1).astype(np.float64) @ R.T + t

        # 높이 및 예상 위치 필터로 온실 베드/배경 오검출 완전 차단
        in_z = (pts_base[:, 2] >= ez0 - 0.14) & (pts_base[:, 2] <= ez0 + 0.18)
        pts_base = pts_base[in_z]
        if pts_base.shape[0] < 30:
            continue

        med_xy = np.median(pts_base[:, :2], axis=0)
        if math.hypot(float(med_xy[0] - ex0), float(med_xy[1] - ey0)) > search_radius_xy_m:
            continue

        best_pack = (cnt, area, pts_base)
        break

    if best_pack is None:
        return None

    cnt, area, pts_base = best_pack

    # 회전 불변(radial) 이상치 제거(상위 2%만 제거) -> 회전된 4개 모서리 각도를 보존한 채 minAreaRect 피팅
    med_xy = np.median(pts_base[:, :2], axis=0)
    dists = np.linalg.norm(pts_base[:, :2] - med_xy, axis=1)
    core = pts_base[dists <= float(np.percentile(dists, 98))]
    if core.shape[0] < 20:
        core = pts_base

    pts_mm = (core[:, :2] * 1000.0).astype(np.float32).reshape((-1, 1, 2))
    (rcx_mm, rcy_mm), (rw_mm, rh_mm), angle_deg = cv2.minAreaRect(pts_mm)
    cx_live = float(rcx_mm) * 0.001
    cy_live = float(rcy_mm) * 0.001
    w_m = float(rw_mm) * 0.001
    h_m = float(rh_mm) * 0.001

    # 긴 변을 상자 로컬 +X축으로 정렬 (실제 수확 상자: 0.525 m x 0.330 m)
    if w_m >= h_m:
        len_m, wid_m = w_m, h_m
        yaw_rad = math.radians(float(angle_deg))
    else:
        len_m, wid_m = h_m, w_m
        yaw_rad = math.radians(float(angle_deg) + 90.0)
    # yaw를 (-pi/2, pi/2] 범위로 정규화 (180° 대칭 직사각형)
    yaw_rad = ((yaw_rad + 0.5 * math.pi) % math.pi) - 0.5 * math.pi

    # 상자 크기 검증 (부분 가림 허용하되 너무 작거나 거대한 오검출 차단)
    if min(len_m, wid_m) < 0.16 or max(len_m, wid_m) > 0.72:
        return None

    # 상자 바닥 높이(하위 15% 퍼센타일) + 테두리 안쪽 안전 영역 계산
    cz_floor = float(np.percentile(core[:, 2], 15))
    inner_len = float(np.clip(len_m - 2.0 * wall_margin_m, 0.14, 0.36))
    inner_wid = float(np.clip(wid_m - 2.0 * wall_margin_m, 0.12, 0.22))

    debug_img = None
    if draw_debug:
        debug_img = bgr_aligned.copy()
        cv2.drawContours(debug_img, [cnt], -1, (0, 255, 255), 2)
        rect_2d = cv2.minAreaRect(cnt)
        box_2d = np.int32(cv2.boxPoints(rect_2d))
        cv2.drawContours(debug_img, [box_2d], 0, (0, 165, 255), 2)
        c2d = (int(round(rect_2d[0][0])), int(round(rect_2d[0][1])))
        cv2.circle(debug_img, c2d, 5, (0, 0, 255), -1)
        label = (
            f'CRATE ({cx_live:+.2f},{cy_live:+.2f},{cz_floor:+.2f}) '
            f'yaw={math.degrees(yaw_rad):+.1f}deg {len_m:.2f}x{wid_m:.2f}m'
        )
        cv2.putText(debug_img, label, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)

    return {
        'center_xyz': (cx_live, cy_live, cz_floor),
        'yaw_rad': yaw_rad,
        'size_xy': (len_m, wid_m),
        'inner_size_xy': (inner_len, inner_wid),
        'area_px': area,
        'valid_pts': int(core.shape[0]),
        'debug_bgr': debug_img,
    }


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
    release_height_m: float = 0.055,
    stride: int = 4,
    min_depth_m: float = 0.14,
    max_depth_m: float = 1.45,
    min_cell_pts: int = 5,
    crate_yaw_rad: float = 0.0,
    inner_size_xy: Optional[Tuple[float, float]] = None,
) -> Optional[Tuple[np.ndarray, Dict[str, Any]]]:
    """Build an oriented 3D heightmap of the crate interior in `m0609_base` and pick the lowest (emptiest) cell.

    When `crate_yaw_rad` and `inner_size_xy` are supplied (from `detect_green_crate_pose_3d`),
    the 3x3 grid automatically rotates and shrinks inside the live detected crate walls.
    """
    if depth_m is None or depth_m.ndim != 2 or fx <= 0.0 or fy <= 0.0:
        return None

    h, w = depth_m.shape
    st = max(1, int(stride))
    vs = np.arange(0, h, st, dtype=np.float32)
    us = np.arange(0, w, st, dtype=np.float32)
    uu, vv = np.meshgrid(us, vs)
    dd = depth_m[0:h:st, 0:w:st].astype(np.float32)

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
    if inner_size_xy is not None:
        sx_cell = float(inner_size_xy[0]) / max(1, int(rows))
        sy_cell = float(inner_size_xy[1]) / max(1, int(cols))
    else:
        sx_cell = float(spacing_x_m)
        sy_cell = float(spacing_y_m)
    half_x = 0.5 * rows * sx_cell
    half_y = 0.5 * cols * sy_cell

    # 점들을 실시간 상자 로컬 좌표계(중심 cx0,cy0, 회전 crate_yaw_rad)로 변환
    cyaw, syaw = math.cos(float(crate_yaw_rad)), math.sin(float(crate_yaw_rad))
    dx_pts = pts_base[:, 0] - cx0
    dy_pts = pts_base[:, 1] - cy0
    lx_pts = cyaw * dx_pts + syaw * dy_pts
    ly_pts = -syaw * dx_pts + cyaw * dy_pts
    lz_pts = pts_base[:, 2]

    in_box = (
        (lx_pts >= -half_x)
        & (lx_pts <= half_x)
        & (ly_pts >= -half_y)
        & (ly_pts <= half_y)
        & (lz_pts >= cz0 - 0.14)
        & (lz_pts <= cz0 + 0.18)
    )
    lx_in, ly_in, lz_in = lx_pts[in_box], ly_pts[in_box], lz_pts[in_box]
    if lz_in.size < 20:
        return None

    best_z = float('inf')
    best_cell: Optional[Tuple[int, int]] = None
    best_local_xy: Optional[Tuple[float, float]] = None
    cell_heights: Dict[str, float] = {}

    for r in range(rows):
        cell_lx = (r - (rows - 1) * 0.5) * sx_cell
        x_lo, x_hi = cell_lx - 0.5 * sx_cell, cell_lx + 0.5 * sx_cell
        for c in range(cols):
            cell_ly = (c - (cols - 1) * 0.5) * sy_cell
            y_lo, y_hi = cell_ly - 0.5 * sy_cell, cell_ly + 0.5 * sy_cell
            mask = (lx_in >= x_lo) & (lx_in < x_hi) & (ly_in >= y_lo) & (ly_in < y_hi)
            zs = lz_in[mask]
            if zs.size < min_cell_pts:
                continue
            z_p80 = float(np.percentile(zs, 80))
            cell_heights[f'{r},{c}'] = round(z_p80, 4)
            if z_p80 < best_z:
                best_z = z_p80
                best_cell = (r, c)
                best_local_xy = (cell_lx, cell_ly)

    if best_cell is None or best_local_xy is None:
        return None

    # 상자 로컬 셀 중심 -> m0609_base 좌표 복원
    blx, bly = best_local_xy
    target_x = cx0 + cyaw * blx - syaw * bly
    target_y = cy0 + syaw * blx + cyaw * bly
    nom_z = cz0 + release_height_m
    target_z = float(np.clip(best_z + release_height_m, nom_z - 0.10, nom_z + 0.08))
    target = np.array([target_x, target_y, target_z], dtype=float)
    diag = {
        'cell': best_cell,
        'z_surface_m': round(best_z, 4),
        'valid_pts': int(lz_in.size),
        'cells_seen': len(cell_heights),
        'cell_heights': cell_heights,
        'crate_center': [round(cx0, 4), round(cy0, 4), round(cz0, 4)],
        'crate_yaw_deg': round(math.degrees(float(crate_yaw_rad)), 2),
    }
    return target, diag


def measure_slot_surface_z(
    depth_m: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    T_base_cam: np.ndarray,
    slot_xy: Tuple[float, float],
    z_min_m: float = -0.08,
    z_max_m: float = 0.24,
    patch_radius_m: float = 0.045,
    stride: int = 3,
    min_depth_m: float = 0.14,
    max_depth_m: float = 1.20,
    min_pts: int = 8,
) -> Optional[Tuple[float, int]]:
    """Measure live surface height (crate floor or top of berries) directly beneath `slot_xy` in `m0609_base`."""
    if depth_m is None or depth_m.ndim != 2 or fx <= 0.0 or fy <= 0.0:
        return None

    h, w = depth_m.shape
    st = max(1, int(stride))
    vs = np.arange(0, h, st, dtype=np.float32)
    us = np.arange(0, w, st, dtype=np.float32)
    uu, vv = np.meshgrid(us, vs)
    dd = depth_m[0:h:st, 0:w:st].astype(np.float32)

    valid = np.isfinite(dd) & (dd >= min_depth_m) & (dd <= max_depth_m)
    if int(np.count_nonzero(valid)) < min_pts:
        return None

    d_v = dd[valid]
    x_c = (uu[valid] - float(cx)) * d_v / float(fx)
    y_c = (vv[valid] - float(cy)) * d_v / float(fy)
    pts_cam = np.stack((x_c, y_c, d_v), axis=1)

    R = np.asarray(T_base_cam[:3, :3], dtype=np.float64)
    t = np.asarray(T_base_cam[:3, 3], dtype=np.float64)
    pts_base = pts_cam.astype(np.float64) @ R.T + t

    sx, sy = float(slot_xy[0]), float(slot_xy[1])
    pr = float(patch_radius_m)
    mask = (
        (pts_base[:, 0] >= sx - pr)
        & (pts_base[:, 0] <= sx + pr)
        & (pts_base[:, 1] >= sy - pr)
        & (pts_base[:, 1] <= sy + pr)
        & (pts_base[:, 2] >= float(z_min_m))
        & (pts_base[:, 2] <= float(z_max_m))
    )
    zs = pts_base[mask, 2]
    if zs.size < min_pts:
        return None
    return float(np.percentile(zs, 85)), int(zs.size)
