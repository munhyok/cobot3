"""Multi-frame median fusion & foreground-filtered stem depth refinement (munhyok side).

Refines 3D grasp points returned by /vision/get_grasp_point without modifying Hoteasik's code:
  1. Multi-frame median fusion: aggregates N consecutive GetGraspPoint calls by 3D proximity,
     computing elementwise median(x, y, z) and frame-to-frame sigma_mm.
  2. Foreground-filtered depth refinement: projects the stem point (above calyx) into the
     aligned /depth image, discards background pixels outside [z_ref - fg_near, z_ref + fg_far],
     and extracts the thin stem's true 3D depth along the camera ray.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

import numpy as np

from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat


@dataclass
class FusedTarget:
    berry_id: str
    xyz_base: np.ndarray
    confidence: float
    ripeness: float
    n_frames: int
    sigma_mm: float


def tf_to_matrix(tx: float, ty: float, tz: float, qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    T = np.eye(4, dtype=float)
    T[:3, :3] = quat_xyzw_to_rotmat([qx, qy, qz, qw])
    T[:3, 3] = [float(tx), float(ty), float(tz)]
    return T


def fuse_grasp_frames(
    frame_batches: Sequence[Sequence[tuple[str, np.ndarray, float, float]]],
    match_radius_m: float = 0.025,
) -> list[FusedTarget]:
    """Cluster 3D detections across frames by proximity and return median-fused targets.

    Each element of `frame_batches` is a list of `(berry_id, xyz_base, confidence, ripeness)`.
    """
    clusters: list[dict] = []
    for batch in frame_batches:
        for berry_id, xyz, conf, rip in batch:
            xyz = np.asarray(xyz, dtype=float)
            best_c = None
            best_d = match_radius_m
            for c in clusters:
                med = np.median(c["pts"], axis=0)
                d = float(np.linalg.norm(xyz - med))
                if d <= best_d:
                    best_d = d
                    best_c = c
            if best_c is None:
                clusters.append(
                    {
                        "berry_id": berry_id,
                        "pts": [xyz],
                        "confs": [float(conf)],
                        "rips": [float(rip)],
                    }
                )
            else:
                best_c["pts"].append(xyz)
                best_c["confs"].append(float(conf))
                best_c["rips"].append(float(rip))

    out: list[FusedTarget] = []
    for c in clusters:
        pts = np.vstack(c["pts"])
        med = np.median(pts, axis=0)
        sigma_mm = float(np.linalg.norm(np.std(pts, axis=0)) * 1000.0) if len(pts) > 1 else 0.0
        out.append(
            FusedTarget(
                berry_id=c["berry_id"],
                xyz_base=med,
                confidence=float(np.median(c["confs"])),
                ripeness=float(np.median(c["rips"])),
                n_frames=len(pts),
                sigma_mm=sigma_mm,
            )
        )

    out.sort(key=lambda t: (t.n_frames, t.confidence), reverse=True)
    return out


def refine_stem_depth_foreground(
    xyz_base: np.ndarray,
    depth_m: np.ndarray,
    K: np.ndarray,
    T_base_from_cam: np.ndarray,
    stem_probe_z_offset_m: float = 0.020,
    win: int = 3,
    fg_near_m: float = 0.035,
    fg_far_m: float = 0.040,
) -> tuple[np.ndarray, bool, str]:
    """Refine a base-frame grasp point's depth by sampling foreground stem pixels in /depth.

    Projects `xyz_base + [0, 0, stem_probe_z_offset_m]` into the camera image, filters out
    background pixels outside `[z_est - fg_near_m, z_est + fg_far_m]`, and uses the median
    of the foreground stem pixels to refine the 3D point along the camera ray.
    """
    T_cam_from_base = np.linalg.inv(T_base_from_cam)

    probe_base = np.asarray(xyz_base, dtype=float).copy()
    probe_base[2] += float(stem_probe_z_offset_m)
    p_cam = (T_cam_from_base @ np.append(probe_base, 1.0))[:3]
    z_est = float(p_cam[2])
    if z_est <= 0.05:
        return np.asarray(xyz_base, dtype=float), False, "behind_camera"

    fx, fy, cx, cy = float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])
    u = fx * p_cam[0] / z_est + cx
    v = fy * p_cam[1] / z_est + cy
    H, W = depth_m.shape[:2]
    ui, vi = int(round(u)), int(round(v))
    if not (0 <= ui < W and 0 <= vi < H):
        return np.asarray(xyz_base, dtype=float), False, "out_of_image"

    patch = depth_m[max(0, vi - win) : vi + win + 1, max(0, ui - win) : ui + win + 1]
    valid = patch[np.isfinite(patch) & (patch > 0.05)]
    if valid.size == 0:
        return np.asarray(xyz_base, dtype=float), False, "no_valid_depth"

    # Foreground filter: reject distant background pixels that overwhelm a thin 2-3 px stem
    fg = valid[(valid >= z_est - fg_near_m) & (valid <= z_est + fg_far_m)]
    if fg.size == 0:
        return np.asarray(xyz_base, dtype=float), False, f"no_fg_pixels(z_est={z_est:.3f}m)"

    # Take median of the closest 40% foreground pixels (locks onto the actual thin stem surface)
    fg_sorted = np.sort(fg)
    k_keep = max(1, int(np.ceil(fg_sorted.size * 0.4)))
    z_stem = float(np.median(fg_sorted[:k_keep]))

    # Back-project at refined stem depth, transform back to m0609_base, and remove probe Z offset
    p_cam_ref = np.array([(u - cx) * z_stem / fx, (v - cy) * z_stem / fy, z_stem], dtype=float)
    p_base_ref = (T_base_from_cam @ np.append(p_cam_ref, 1.0))[:3]
    p_base_ref[2] -= float(stem_probe_z_offset_m)

    delta_mm = float((z_stem - z_est) * 1000.0)
    return p_base_ref, True, f"fg_px={fg.size}/{valid.size}, dz={delta_mm:+.1f}mm (z={z_stem:.3f}m)"
