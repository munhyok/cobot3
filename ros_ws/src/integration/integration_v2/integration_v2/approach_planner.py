"""카메라가 그리퍼보다 위에 있는 수확 접근 자세를 미리 계획한다.

strawberry_motion_node는 받은 자세로 직선 접근이 안 되면 roll 없는 기본 자세(카메라 아래)로
±10°, ±20° yaw를 다시 시도한다. 그 대체 경로로 넘어가지 않도록, 같은 조건(사전 접근 거리,
후퇴 거리, z 보정, 직선 분할 수, warm start)으로 여기서 먼저 계획해
roll을 적용한 yaw 후보 중 성공하는 자세만 보낸다.

v2: 접근 자세만이 아니라 움직이는 동안 전부 카메라가 그리퍼 위에 있는지 FK로 확인한다.
  관측 자세 -> 사전 접근(관절 직선 보간) -> 직선 접근 -> 직선 후퇴 -> 관측 자세 복귀(관절 직선 보간)
warm start는 관측 자세(코디네이터가 goal.backup_joints로 모션 노드에 같은 값을 넘김)라
IK 해가 관측 자세 근처로 나와 손목이 크게 돌지 않는다.
"""

from typing import Optional, Sequence, Tuple

import numpy as np
from strawberry_harvest.m0609_kinematics import build_horizontal_approach_quat
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat

from integration_v2.zone_config import roll_about_tool_z

YAW_OFFSETS_DEG = (0.0, 10.0, -10.0, 20.0, -20.0, 30.0, -30.0, 40.0, -40.0)   # 가까운 딸기(|j3|<=132°) 포함
TCP_OFFSET_Z_M = 0.244                              # m0609_kinematics: link_6 -> 그리퍼 중심
JOINT_CHECK_STEP_RAD = np.radians(3.0)              # 관절 보간 경로 검사 간격


def camera_height_above_gripper(
    kin, q: Sequence[float], cam_offset_link6: Sequence[float]
) -> float:
    """자세 q에서 (카메라 z - 그리퍼 중심 z), m. 양수면 카메라가 위."""
    p, rot = kin.forward_kinematics(np.asarray(q, dtype=float))
    off = np.asarray(cam_offset_link6, dtype=float) - np.array([0.0, 0.0, TCP_OFFSET_Z_M])
    return float((rot @ off)[2])


def min_camera_height_on_joint_line(
    kin, q_from: Sequence[float], q_to: Sequence[float], cam_offset_link6: Sequence[float]
) -> float:
    """관절 직선 보간 경로 전체에서 카메라 높이(그리퍼 기준)의 최솟값."""
    a = np.asarray(q_from, dtype=float)
    b = np.asarray(q_to, dtype=float)
    n = max(1, int(np.ceil(float(np.max(np.abs(b - a))) / JOINT_CHECK_STEP_RAD)))
    return min(camera_height_above_gripper(kin, a + (b - a) * (k / n), cam_offset_link6)
               for k in range(n + 1))


def min_camera_height_on_path(kin, path: Sequence[Sequence[float]], cam_offset_link6) -> float:
    """연속 관절 웨이포인트 경로(사이는 관절 직선 보간) 전체의 최솟값."""
    if len(path) == 1:
        return camera_height_above_gripper(kin, path[0], cam_offset_link6)
    return min(min_camera_height_on_joint_line(kin, path[i], path[i + 1], cam_offset_link6)
               for i in range(len(path) - 1))


def plan_camera_up_approach(
    kin,
    target_xyz: np.ndarray,
    roll_deg: float,
    pre_dist: float,
    retreat_dist: float,
    z_offset: float,
    steps: int,
    yaw_offsets_deg: Sequence[float] = YAW_OFFSETS_DEG,
    start_q: Optional[Sequence[float]] = None,
    cam_offset_link6: Optional[Sequence[float]] = None,
    min_camera_above_m: float = 0.0,
) -> Optional[Tuple[np.ndarray, float]]:
    """(접근 quaternion xyzw, 사용한 yaw 오프셋) 또는 None(카메라-위 자세로는 불가).

    start_q: 출발·복귀 관절 자세(관측 자세). 주면 IK warm start로 쓰고, cam_offset_link6도 주면
    출발 -> 접근 -> 후퇴 -> 복귀 전 구간에서 카메라가 그리퍼보다 min_camera_above_m 이상 위인지 확인한다.
    """
    adj = np.asarray(target_xyz, dtype=float).copy()
    adj[2] += z_offset
    warm = None if start_q is None else np.asarray(start_q, dtype=float)
    for yaw in yaw_offsets_deg:
        quat = np.array(roll_about_tool_z(
            build_horizontal_approach_quat(adj, yaw_offset_deg=yaw), roll_deg))
        approach_dir = quat_xyzw_to_rotmat(quat)[:, 2]
        path, ok = kin.plan_cartesian_line(
            adj - approach_dir * pre_dist, adj, quat, steps=steps, warm_start=warm)
        if not ok:
            continue
        back, ok = kin.plan_cartesian_line(
            adj, adj - approach_dir * retreat_dist, quat, steps=steps, warm_start=path[-1])
        if not ok:
            continue
        if cam_offset_link6 is not None:
            moves = list(path) + list(back)
            if warm is not None:
                moves = [warm] + moves + [warm]
            if min_camera_height_on_path(kin, moves, cam_offset_link6) < min_camera_above_m:
                continue
        return quat, float(yaw)
    return None
