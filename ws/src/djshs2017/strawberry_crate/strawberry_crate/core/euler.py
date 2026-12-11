"""회전 표현 변환: 회전 행렬 ↔ 오일러 각 ↔ 쿼터니언 (numpy만).

    내부 계산은 4×4 행렬로 하고, 사람이 읽는 값·팔 명령은 오일러 각으로, ROS/Isaac 경계에서만 쿼터니언을 쓴다.

    RPY (ROS 규칙)      : (roll, pitch, yaw) rad,  R = Rz(yaw)·Ry(pitch)·Rx(roll)
                          pitch ∈ [−90°, 90°]. pitch = ±90°(짐벌락)에서는 roll = 0으로 두고 yaw에 몰아 준다.
    ZYZ (두산 posx 규칙): (A, B, C) deg,           R = Rz(A)·Ry(B)·Rz(C)
                          B ∈ [0°, 180°]. B = 0° 또는 180°(특이점)에서는 C = 0으로 두고 A에 몰아 준다.
    posx                : [x, y, z (mm), A, B, C (deg)] — 두산 movel에 그대로 넣는 값
    쿼터니언            : (x, y, z, w) (ROS 메시지 순서), w ≥ 0
    경계 함수           : ROS Pose 메시지·Isaac 자세 ↔ 4×4. 쿼터니언을 요구하는 API는 이 함수로만 드나든다
                          (pose_msg_to_matrix, fill_pose_msg, isaac_pose_to_matrix, matrix_to_isaac_orientation …)

    특이점에서는 각 두 개가 한 축을 돌리므로 (오일러 → 행렬 → 오일러)가 같은 숫자로 돌아오지 않을 수 있다.
    (행렬 → 오일러 → 행렬)은 항상 같은 행렬로 돌아온다.
"""

from __future__ import annotations

from typing import Sequence

import numpy as np

_SINGULAR = 1e-9  # 특이점 판정: cos(pitch) 또는 sin(B)가 이보다 작으면


# ---------------------------------------------------------------------------
# 기본 회전
# ---------------------------------------------------------------------------
def rot_x(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a: float) -> np.ndarray:
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rotation(r: np.ndarray) -> np.ndarray:
    m = np.asarray(r, dtype=float)
    if m.shape == (4, 4):
        m = m[:3, :3]
    if m.shape != (3, 3):
        raise ValueError(f"회전 행렬은 3×3 또는 4×4: {m.shape}")
    return m


# ---------------------------------------------------------------------------
# RPY (ROS 규칙, rad)
# ---------------------------------------------------------------------------
def rpy_to_matrix(rpy: Sequence[float]) -> np.ndarray:
    roll, pitch, yaw = (float(v) for v in rpy)
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)


def matrix_to_rpy(r: np.ndarray) -> np.ndarray:
    """회전 행렬(3×3 또는 4×4) → (roll, pitch, yaw) rad."""
    m = _rotation(r)
    cp = float(np.hypot(m[0, 0], m[1, 0]))  # |cos(pitch)|
    pitch = float(np.arctan2(-m[2, 0], cp))
    if cp < _SINGULAR:  # 짐벌락: roll = 0으로 고정
        return np.array([0.0, pitch, float(np.arctan2(-m[0, 1], m[1, 1]))])
    return np.array([float(np.arctan2(m[2, 1], m[2, 2])), pitch, float(np.arctan2(m[1, 0], m[0, 0]))])


# ---------------------------------------------------------------------------
# ZYZ (두산 규칙, deg)
# ---------------------------------------------------------------------------
def zyz_to_matrix(abc_deg: Sequence[float]) -> np.ndarray:
    a, b, c = (float(np.radians(v)) for v in abc_deg)
    return rot_z(a) @ rot_y(b) @ rot_z(c)


def matrix_to_zyz(r: np.ndarray) -> np.ndarray:
    """회전 행렬(3×3 또는 4×4) → (A, B, C) deg, B ∈ [0, 180]."""
    m = _rotation(r)
    sb = float(np.hypot(m[0, 2], m[1, 2]))  # sin(B) ≥ 0
    b = float(np.arctan2(sb, m[2, 2]))
    if sb < _SINGULAR:  # 툴 축이 베이스 Z와 나란함: C = 0으로 고정
        a, c = float(np.arctan2(-m[0, 1], m[1, 1])), 0.0
    else:
        a, c = float(np.arctan2(m[1, 2], m[0, 2])), float(np.arctan2(m[2, 1], -m[2, 0]))
    return np.degrees([a, b, c])


# ---------------------------------------------------------------------------
# 쿼터니언 (x, y, z, w) — ROS 메시지·Isaac 경계용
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
    m = _rotation(r)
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
    q = q / np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def quat_to_rpy(q_xyzw: Sequence[float]) -> np.ndarray:
    return matrix_to_rpy(quat_to_matrix(q_xyzw))


def rpy_to_quat(rpy: Sequence[float]) -> np.ndarray:
    return matrix_to_quat(rpy_to_matrix(rpy))


def quat_to_zyz(q_xyzw: Sequence[float]) -> np.ndarray:
    return matrix_to_zyz(quat_to_matrix(q_xyzw))


def zyz_to_quat(abc_deg: Sequence[float]) -> np.ndarray:
    return matrix_to_quat(zyz_to_matrix(abc_deg))


# ---------------------------------------------------------------------------
# 4×4 변환 ↔ 위치 + 오일러
# ---------------------------------------------------------------------------
def _transform(r: np.ndarray, xyz: Sequence[float]) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = r
    t[:3, 3] = np.asarray(xyz, dtype=float)
    return t


def _pose(t: np.ndarray) -> np.ndarray:
    m = np.asarray(t, dtype=float)
    if m.shape != (4, 4):
        raise ValueError(f"변환 행렬은 4×4: {m.shape}")
    return m


def xyz_rpy_to_matrix(xyz: Sequence[float], rpy: Sequence[float]) -> np.ndarray:
    return _transform(rpy_to_matrix(rpy), xyz)


def matrix_to_xyz_rpy(t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """4×4 → (xyz m, rpy rad)."""
    m = _pose(t)
    return m[:3, 3].copy(), matrix_to_rpy(m)


def matrix_to_posx(t: np.ndarray) -> np.ndarray:
    """4×4 (m) → 두산 posx [x, y, z (mm), A, B, C (deg)]."""
    m = _pose(t)
    return np.concatenate([m[:3, 3] * 1000.0, matrix_to_zyz(m)])


def posx_to_matrix(posx: Sequence[float]) -> np.ndarray:
    """두산 posx [x, y, z (mm), A, B, C (deg)] → 4×4 (m)."""
    p = np.asarray(posx, dtype=float)
    if p.shape != (6,):
        raise ValueError(f"posx는 값 6개: {p.shape}")
    return _transform(zyz_to_matrix(p[3:]), p[:3] / 1000.0)


# ---------------------------------------------------------------------------
# 경계: 쿼터니언을 요구하는 API (ROS geometry_msgs/Pose, Isaac get/set_world_poses)
#   다른 코드는 4×4 행렬이나 오일러 각만 다루고, 쿼터니언은 여기서만 만들고 푼다.
# ---------------------------------------------------------------------------
def pose_msg_to_matrix(pose) -> np.ndarray:
    """geometry_msgs/Pose (position, orientation 필드를 가진 객체) → 4×4."""
    p, o = pose.position, pose.orientation
    return _transform(quat_to_matrix((o.x, o.y, o.z, o.w)), (p.x, p.y, p.z))


def fill_pose_msg(pose, t: np.ndarray) -> None:
    """4×4 → geometry_msgs/Pose에 써 넣는다."""
    m = _pose(t)
    pose.position.x, pose.position.y, pose.position.z = (float(v) for v in m[:3, 3])
    o = pose.orientation
    o.x, o.y, o.z, o.w = (float(v) for v in matrix_to_quat(m))


def pose_msg_to_xyz_rpy(pose) -> tuple[np.ndarray, np.ndarray]:
    """geometry_msgs/Pose → (xyz m, rpy rad)."""
    return matrix_to_xyz_rpy(pose_msg_to_matrix(pose))


def fill_pose_msg_xyz_rpy(pose, xyz: Sequence[float], rpy: Sequence[float]) -> None:
    """(xyz m, rpy rad) → geometry_msgs/Pose에 써 넣는다."""
    fill_pose_msg(pose, xyz_rpy_to_matrix(xyz, rpy))


def isaac_pose_to_matrix(position: Sequence[float], orientation: Sequence[float]) -> np.ndarray:
    """Isaac get_world_pose(s)가 준 (위치, 자세 (w, x, y, z)) 한 쌍 → 4×4."""
    w, x, y, z = (float(v) for v in orientation)
    return _transform(quat_to_matrix((x, y, z, w)), position)


def matrix_to_isaac_orientation(r: np.ndarray) -> np.ndarray:
    """회전 행렬(3×3 또는 4×4) → Isaac set_world_pose(s)의 orientation 값 (w, x, y, z)."""
    x, y, z, w = matrix_to_quat(r)
    return np.array([w, x, y, z])


def rpy_to_isaac_orientation(rpy: Sequence[float]) -> np.ndarray:
    """(roll, pitch, yaw) rad → Isaac orientation 값."""
    return matrix_to_isaac_orientation(rpy_to_matrix(rpy))


def isaac_orientation_to_rpy(orientation: Sequence[float]) -> np.ndarray:
    """Isaac 자세 값 → (roll, pitch, yaw) rad."""
    return matrix_to_rpy(isaac_pose_to_matrix((0.0, 0.0, 0.0), orientation))
