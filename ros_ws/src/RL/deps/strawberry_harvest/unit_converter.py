"""Single-point unit conversion utilities for Doosan M0609 (spec section 1.2).

ROS 2 interfaces use (m, rad, quaternion xyzw).
Doosan driver services use MoveJoint(deg) and MoveLine(mm + ZYZ deg).
"""

from __future__ import annotations

import math
from typing import Iterable

import numpy as np


def quat_xyzw_to_rotmat(q_xyzw: Iterable[float]) -> np.ndarray:
    x, y, z, w = [float(v) for v in q_xyzw]
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        raise ValueError("Zero-norm quaternion")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=float,
    )


def rotmat_to_quat_xyzw(R: np.ndarray) -> np.ndarray:
    tr = float(np.trace(R))
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=float)
    q /= np.linalg.norm(q)
    return q


def _rotmat_to_zyz_rad(R: np.ndarray) -> tuple[float, float, float]:
    c_beta = float(np.clip(R[2, 2], -1.0, 1.0))
    beta = math.acos(c_beta)
    if abs(math.sin(beta)) > 1e-7:
        alpha = math.atan2(R[1, 2], R[0, 2])
        gamma = math.atan2(R[2, 1], -R[2, 0])
    else:
        gamma = 0.0
        if c_beta > 0.0:
            alpha = math.atan2(R[1, 0], R[0, 0])
        else:
            alpha = math.atan2(-R[1, 0], -R[0, 0])
    return alpha, beta, gamma


def _zyz_rad_to_rotmat(alpha: float, beta: float, gamma: float) -> np.ndarray:
    ca, sa = math.cos(alpha), math.sin(alpha)
    cb, sb = math.cos(beta), math.sin(beta)
    cg, sg = math.cos(gamma), math.sin(gamma)
    rz1 = np.array([[ca, -sa, 0.0], [sa, ca, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cb, 0.0, sb], [0.0, 1.0, 0.0], [-sb, 0.0, cb]])
    rz2 = np.array([[cg, -sg, 0.0], [sg, cg, 0.0], [0.0, 0.0, 1.0]])
    return rz1 @ ry @ rz2


def to_dsr_posj(joints_rad: Iterable[float]) -> list[float]:
    """Convert 6 joint angles from rad to Doosan deg."""
    return [math.degrees(float(q)) for q in joints_rad]


def from_dsr_posj(joints_deg: Iterable[float]) -> list[float]:
    """Convert 6 joint angles from Doosan deg to rad."""
    return [math.radians(float(q)) for q in joints_deg]


def to_dsr_posx(pos_m: Iterable[float], quat_xyzw: Iterable[float], verify_deg: float = 0.1) -> list[float]:
    """Convert (xyz m, quat xyzw) -> Doosan posx [x_mm, y_mm, z_mm, A_deg, B_deg, C_deg] (ZYZ).

    Performs the 0.1 deg round-trip verification required by spec section 1.2.
    """
    x, y, z = [float(v) * 1000.0 for v in pos_m]
    R = quat_xyzw_to_rotmat(quat_xyzw)
    a, b, c = _rotmat_to_zyz_rad(R)

    # Round-trip check back to quaternion
    R_rt = _zyz_rad_to_rotmat(a, b, c)
    q_in = rotmat_to_quat_xyzw(R)
    q_rt = rotmat_to_quat_xyzw(R_rt)
    dot = float(np.clip(abs(np.dot(q_in, q_rt)), 0.0, 1.0))
    err_deg = math.degrees(2.0 * math.acos(dot))
    if err_deg > verify_deg:
        raise ValueError(f"ZYZ round-trip orientation error {err_deg:.4f} deg exceeds {verify_deg} deg")

    return [x, y, z, math.degrees(a), math.degrees(b), math.degrees(c)]


def from_dsr_posx(posx_mm_zyz_deg: Iterable[float]) -> tuple[np.ndarray, np.ndarray]:
    """Convert Doosan posx [x_mm, y_mm, z_mm, A_deg, B_deg, C_deg] -> (pos_m, quat_xyzw)."""
    vals = [float(v) for v in posx_mm_zyz_deg]
    pos_m = np.array(vals[:3], dtype=float) / 1000.0
    R = _zyz_rad_to_rotmat(math.radians(vals[3]), math.radians(vals[4]), math.radians(vals[5]))
    return pos_m, rotmat_to_quat_xyzw(R)
