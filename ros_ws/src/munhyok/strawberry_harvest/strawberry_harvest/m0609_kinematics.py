"""Pure-NumPy FK / Damped-Least-Squares IK for Doosan M0609 + RG2 Cutter.

Kinematic chain matches `isaac_ws/isaacpjt/M0609/robot/m0609_rg2.urdf` exactly
(base_link -> joint_1..6 -> link_6-gripper_center) so Step 1 ROS 2 nodes can run
standalone against `harvest_test --ros2-manual` before MoveIt 2 is attached in Step 2.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat, rotmat_to_quat_xyzw

ARM_JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
GRIPPER_JOINT = "finger_joint"
PAD_JOINTS = ["left_grip_pad_joint", "right_grip_pad_joint"]

# Elbow-up warm start matching harvest_test/run_harvest_unit_test.py
DEFAULT_WARM_START_RAD = np.radians([0.0, -25.0, 115.0, 0.0, 20.0, 90.0])

# Default horizontal approach orientation (+Z -> +X forward, +Y -> +Z up so blades sit above sponge pads)
# Note: xyzw order here (w=0.5, x=0.5, y=0.5, z=0.5 -> identical values in both orders)
DEFAULT_APPROACH_QUAT_XYZW = np.array([0.5, 0.5, 0.5, 0.5], dtype=float)


@dataclass(frozen=True)
class _JointSpec:
    xyz: tuple[float, float, float]
    rpy: tuple[float, float, float]
    lower: float
    upper: float


# Exact chain from m0609_rg2.urdf (all revolute joints rotate around local +Z)
_JOINTS: tuple[_JointSpec, ...] = (
    _JointSpec((0.0, 0.0, 0.1345), (0.0, 0.0, 0.0), -6.2832, 6.2832),
    _JointSpec((0.0, 0.0062, 0.0), (0.0, -1.571, -1.571), -6.2832, 6.2832),
    _JointSpec((0.411, 0.0, 0.0), (0.0, 0.0, 1.571), -2.618, 2.618),
    _JointSpec((0.0, -0.368, 0.0), (1.571, 0.0, 0.0), -6.2832, 6.2832),
    _JointSpec((0.0, 0.0, 0.0), (-1.571, 0.0, 0.0), -6.2832, 6.2832),
    _JointSpec((0.0, -0.121, 0.0), (1.571, 0.0, 0.0), -6.2832, 6.2832),
)
# Exact URDF chain from link_6 to closed slim 2-stage nipper sponge pad center (finger_joint ~ 1.13 rad):
# angle_bracket(0.00255) + gripper_body(0.04445) + finger_joint(0.07590) + knuckle_proj(0.0547) + pad(0.0660) = 0.2436 m
_TCP_OFFSET_Z = 0.244  # link_6 -> actual sponge pad grip center (m)


def _rpy_to_rotmat(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def _make_tf(xyz: tuple[float, float, float], rpy: tuple[float, float, float]) -> np.ndarray:
    T = np.eye(4, dtype=float)
    T[:3, :3] = _rpy_to_rotmat(*rpy)
    T[:3, 3] = xyz
    return T


def _rot_z(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    T = np.eye(4, dtype=float)
    T[0, 0], T[0, 1] = c, -s
    T[1, 0], T[1, 1] = s, c
    return T


_FIXED_TFS = tuple(_make_tf(j.xyz, j.rpy) for j in _JOINTS)
_TCP_TF = _make_tf((0.0, 0.0, _TCP_OFFSET_Z), (0.0, 0.0, 0.0))
_LOWERS = np.array([j.lower for j in _JOINTS], dtype=float)
_UPPERS = np.array([j.upper for j in _JOINTS], dtype=float)


def build_horizontal_approach_quat(target_xyz: np.ndarray, yaw_offset_deg: float = 0.0) -> np.ndarray:
    """Build gripper orientation (xyzw) with +Z horizontal toward target and +Y pointing UP (+World Z).

    Because RG2 blades sit at local +Y (+16.5 mm above sponge pads), keeping local +Y = [0, 0, 1]
    ensures the blades always cut ABOVE the gripped berry.
    """
    horiz = np.array([float(target_xyz[0]), float(target_xyz[1]), 0.0], dtype=float)
    norm = float(np.linalg.norm(horiz))
    if norm < 1e-6:
        z_axis = np.array([1.0, 0.0, 0.0], dtype=float)
    else:
        z_axis = horiz / norm

    if abs(yaw_offset_deg) > 1e-9:
        rad = math.radians(yaw_offset_deg)
        c, s = math.cos(rad), math.sin(rad)
        z_axis = np.array([c * z_axis[0] - s * z_axis[1], s * z_axis[0] + c * z_axis[1], 0.0])

    y_axis = np.array([0.0, 0.0, 1.0], dtype=float)
    x_axis = np.cross(y_axis, z_axis)
    x_axis /= np.linalg.norm(x_axis)
    R = np.column_stack([x_axis, y_axis, z_axis])
    return rotmat_to_quat_xyzw(R)


class M0609Kinematics:
    """FK, numerical DLS-IK, and Cartesian straight-line trajectory generator."""

    def forward_kinematics(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Return (pos_m, rotmat) of `gripper_center` in `m0609_base` frame."""
        T = np.eye(4, dtype=float)
        for idx in range(6):
            T = T @ _FIXED_TFS[idx] @ _rot_z(float(q[idx]))
        T = T @ _TCP_TF
        return T[:3, 3].copy(), T[:3, :3].copy()

    def link_positions(self, q: np.ndarray) -> np.ndarray:
        """Return (7, 3) array of [J1..J6, TCP] positions in `m0609_base` frame."""
        T = np.eye(4, dtype=float)
        pts = np.empty((7, 3), dtype=float)
        for idx in range(6):
            T = T @ _FIXED_TFS[idx] @ _rot_z(float(q[idx]))
            pts[idx] = T[:3, 3]
        pts[6] = (T @ _TCP_TF)[:3, 3]
        return pts

    def _geometric_jacobian(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        origins = []
        z_axes = []
        T = np.eye(4, dtype=float)
        for idx in range(6):
            T = T @ _FIXED_TFS[idx]
            origins.append(T[:3, 3].copy())
            z_axes.append(T[:3, 2].copy())
            T = T @ _rot_z(float(q[idx]))
        T_tcp = T @ _TCP_TF
        p_e = T_tcp[:3, 3].copy()
        R_e = T_tcp[:3, :3].copy()

        J = np.zeros((6, 6), dtype=float)
        for idx in range(6):
            z_i = z_axes[idx]
            J[:3, idx] = np.cross(z_i, p_e - origins[idx])
            J[3:, idx] = z_i
        return J, p_e, R_e

    def inverse_kinematics(
        self,
        target_pos: np.ndarray,
        target_quat_xyzw: np.ndarray,
        warm_start: np.ndarray | None = None,
        max_iter: int = 200,
        pos_tol: float = 1e-4,
        rot_tol: float = 1e-3,
        damping: float = 0.015,
    ) -> tuple[np.ndarray, bool]:
        """Solve 6-DOF IK for `gripper_center` via damped least squares."""
        q = np.array(DEFAULT_WARM_START_RAD if warm_start is None else warm_start, dtype=float).copy()
        p_des = np.array(target_pos, dtype=float)
        R_des = quat_xyzw_to_rotmat(target_quat_xyzw)

        eye6 = np.eye(6, dtype=float)
        for _ in range(max_iter):
            J, p_cur, R_cur = self._geometric_jacobian(q)
            e_pos = p_des - p_cur
            # Orientation error vector in base frame: 0.5 * sum(r_cur_i x r_des_i)
            e_rot = 0.5 * (
                np.cross(R_cur[:, 0], R_des[:, 0])
                + np.cross(R_cur[:, 1], R_des[:, 1])
                + np.cross(R_cur[:, 2], R_des[:, 2])
            )
            if float(np.linalg.norm(e_pos)) < pos_tol and float(np.linalg.norm(e_rot)) < rot_tol:
                return q, True

            err = np.concatenate([e_pos, e_rot])
            lam2 = (damping * damping) * eye6
            dq = J.T @ np.linalg.solve(J @ J.T + lam2, err)
            step_norm = float(np.linalg.norm(dq))
            if step_norm > 0.25:
                dq *= 0.25 / step_norm
            q = np.clip(q + dq, _LOWERS, _UPPERS)

        return q, False

    def plan_cartesian_line(
        self,
        start_pos: np.ndarray,
        end_pos: np.ndarray,
        quat_xyzw: np.ndarray,
        steps: int = 10,
        warm_start: np.ndarray | None = None,
    ) -> tuple[list[np.ndarray], bool]:
        """Compute a straight-line Cartesian joint path with continuous warm-starting."""
        q_seed = DEFAULT_WARM_START_RAD if warm_start is None else np.array(warm_start, dtype=float)
        path: list[np.ndarray] = []
        for k in range(steps + 1):
            frac = k / float(steps)
            pos = start_pos * (1.0 - frac) + end_pos * frac
            q, ok = self.inverse_kinematics(pos, quat_xyzw, warm_start=q_seed)
            if not ok:
                return [], False
            path.append(q)
            q_seed = q
        return path, True
