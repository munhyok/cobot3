"""카메라가 그리퍼보다 위에 있는 수확 접근 자세를 미리 계획한다.

strawberry_motion_node는 받은 자세로 직선 접근이 안 되면 roll 없는 기본 자세(카메라 아래)로
±10°, ±20° yaw를 다시 시도한다. 그 대체 경로로 넘어가지 않도록, 같은 조건(사전 접근 거리,
후퇴 거리, z 보정, 직선 분할 수, 기본 warm start)으로 여기서 먼저 계획해
roll을 적용한 yaw 후보 중 성공하는 자세만 보낸다.
"""

from typing import Optional, Sequence, Tuple

import numpy as np
from strawberry_harvest.m0609_kinematics import build_horizontal_approach_quat
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat

from strawberry_zone_harvest.zone_config import roll_about_tool_z

YAW_OFFSETS_DEG = (0.0, 10.0, -10.0, 20.0, -20.0)   # strawberry_motion_node와 같은 순서


def plan_camera_up_approach(
    kin,
    target_xyz: np.ndarray,
    roll_deg: float,
    pre_dist: float,
    retreat_dist: float,
    z_offset: float,
    steps: int,
    yaw_offsets_deg: Sequence[float] = YAW_OFFSETS_DEG,
) -> Optional[Tuple[np.ndarray, float]]:
    """(접근 quaternion xyzw, 사용한 yaw 오프셋) 또는 None(카메라-위 자세로는 불가)."""
    adj = np.asarray(target_xyz, dtype=float).copy()
    adj[2] += z_offset
    for yaw in yaw_offsets_deg:
        quat = np.array(roll_about_tool_z(
            build_horizontal_approach_quat(adj, yaw_offset_deg=yaw), roll_deg))
        approach_dir = quat_xyzw_to_rotmat(quat)[:, 2]
        path, ok = kin.plan_cartesian_line(adj - approach_dir * pre_dist, adj, quat, steps=steps)
        if not ok:
            continue
        _, ok = kin.plan_cartesian_line(
            adj, adj - approach_dir * retreat_dist, quat, steps=steps, warm_start=path[-1])
        if ok:
            return quat, float(yaw)
    return None
