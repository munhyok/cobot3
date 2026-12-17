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

from typing import Dict, Optional, Sequence, Tuple

import numpy as np
from strawberry_harvest.m0609_kinematics import build_horizontal_approach_quat
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat

from integration_rl.zone_config import roll_about_tool_z

YAW_OFFSETS_DEG = (0.0, 10.0, -10.0, 20.0, -20.0, 30.0, -30.0, 40.0, -40.0)   # 가까운 딸기(|j3|<=132°) 포함
TCP_OFFSET_Z_M = 0.244                              # m0609_kinematics: link_6 -> 그리퍼 중심
JOINT_CHECK_STEP_RAD = np.radians(3.0)              # 관절 보간 경로 검사 간격
DEFAULT_OPP_BED_WALL_Y_M = 0.56                     # 반대편 베드 벽까지 기본 안전 거리 (1.30m 통로 기준)
DEFAULT_LINK_CLEARANCE_M = 0.055                    # M0609 팔꿈치/손목 외경 반경 여유


def estimate_bed_wall_y_m(
    depth_m: np.ndarray,
    K: np.ndarray,
    T_base_cam: np.ndarray,
    side_sign: float,
    x_window_m: float = 0.45,
    z_band_m: Tuple[float, float] = (0.05, 0.48),
    min_y_m: float = 0.34,
    max_y_m: float = 0.80,
    stride: int = 6,
    min_pts: int = 40,
) -> Optional[float]:
    """스캔 시점의 D455 Depth 프레임에서 타겟 쪽 실제 베드 벽면 거리(|y|, m0609_base 기준)를 추정한다.

    앞으로 삐져나온 소수의 잎·줄기 노이즈를 무시하기 위해 하위 30% 퍼센타일을 사용한다.
    """
    if depth_m is None or depth_m.ndim != 2 or K is None:
        return None
    fx, fy, cx, cy = float(K[0, 0]), float(K[1, 1]), float(K[0, 2]), float(K[1, 2])
    if fx <= 0.0 or fy <= 0.0:
        return None

    h, w = depth_m.shape
    st = max(1, int(stride))
    vs = np.arange(0, h, st, dtype=np.float32)
    us = np.arange(0, w, st, dtype=np.float32)
    uu, vv = np.meshgrid(us, vs)
    dd = depth_m[0:h:st, 0:w:st].astype(np.float32)
    valid = np.isfinite(dd) & (dd >= 0.16) & (dd <= 1.15)
    if int(np.count_nonzero(valid)) < min_pts:
        return None

    d_v = dd[valid]
    x_c = (uu[valid] - cx) * d_v / fx
    y_c = (vv[valid] - cy) * d_v / fy
    pts_cam = np.stack((x_c, y_c, d_v), axis=1).astype(np.float64)

    R = np.asarray(T_base_cam[:3, :3], dtype=np.float64)
    t = np.asarray(T_base_cam[:3, 3], dtype=np.float64)
    pts_base = pts_cam @ R.T + t

    s = 1.0 if float(side_sign) >= 0.0 else -1.0
    sy = s * pts_base[:, 1]
    mask = (
        (np.abs(pts_base[:, 0]) <= float(x_window_m))
        & (pts_base[:, 2] >= float(z_band_m[0]))
        & (pts_base[:, 2] <= float(z_band_m[1]))
        & (sy >= float(min_y_m))
        & (sy <= float(max_y_m))
    )
    vals = sy[mask]
    if vals.size < min_pts:
        return None
    # 하위 30% 퍼센타일: 잎사귀 소수 점은 걸러내고 실제 베드 전면 거리 포착
    wall_y = float(np.percentile(vals, 30))
    return float(np.clip(wall_y, 0.42, 0.72))


def path_link_corridor_metrics(
    kin,
    path: Sequence[Sequence[float]],
    side_sign: float,
) -> Dict[str, float]:
    """접근 경로 전 구간에서 팔꿈치(J3)·손목(J5/J6)·그리퍼(TCP)의 통로 여유와 팔 전개도를 계산한다."""
    s = 1.0 if float(side_sign) >= 0.0 else -1.0
    max_arm_y = -1e9
    max_opp_y = -1e9
    ext_vals = []
    pre_tcp_y = -1e9
    for idx, q in enumerate(path):
        qa = np.asarray(q, dtype=float)
        pts = kin.link_positions(qa)  # (7, 3): J1..J6, TCP
        # 팔꿈치(J3=2) ~ 손목(J6=5)이 타겟 베드 쪽으로 얼마나 튀어나가는지
        arm_y = float(np.max(s * pts[2:6, 1]))
        # J2(1) ~ TCP(6) 전체가 반대편 베드(-s 방향)로 얼마나 튀어나가는지
        opp_y = float(np.max(-s * pts[1:, 1]))
        max_arm_y = max(max_arm_y, arm_y)
        max_opp_y = max(max_opp_y, opp_y)
        if idx == 0:
            pre_tcp_y = float(s * pts[6, 1])
        # 팔이 펼쳐질수록 |J2|가 커지거나 |J3|가 180°에서 멀어짐 -> 접힌 자세(높은 |J3|)를 선호
        ext_vals.append(abs(float(qa[1])) + max(0.0, np.pi - abs(float(qa[2]))))
    return {
        'max_arm_y': max_arm_y,
        'max_opp_y': max_opp_y,
        'pre_tcp_y': pre_tcp_y,
        'mean_extension': float(np.mean(ext_vals)) if ext_vals else 0.0,
    }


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
    bed_wall_y_m: Optional[float] = None,
    opp_bed_wall_y_m: float = DEFAULT_OPP_BED_WALL_Y_M,
    link_clearance_m: float = DEFAULT_LINK_CLEARANCE_M,
    prefer_compact: bool = True,
) -> Optional[Tuple[np.ndarray, float]]:
    """(접근 quaternion xyzw, 사용한 yaw 오프셋) 또는 None(안전한 접근 불가).

    - 전 링크(팔꿈치 J3~손목 J6·TCP) FK로 타겟 베드 및 반대편 베드 침범 각도를 자동 배제한다.
    - `bed_wall_y_m`가 주어지면(예: 스캔 Depth 실측 베드 벽 거리) 베드가 가까울수록
      팔이 덜 펼쳐지고 베드와 여유가 가장 큰 각도를 자동 선택한다.
    """
    adj = np.asarray(target_xyz, dtype=float).copy()
    adj[2] += z_offset
    warm = None if start_q is None else np.asarray(start_q, dtype=float)
    side_sign = 1.0 if float(adj[1]) >= 0.0 else -1.0
    has_link_fk = hasattr(kin, 'link_positions')

    best_cand: Optional[Tuple[float, np.ndarray, float]] = None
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

        score = 0.002 * abs(float(yaw))
        if has_link_fk:
            metrics = path_link_corridor_metrics(kin, list(path) + list(back), side_sign)
            # 1) 반대편 베드 침범 원천 차단 (팔꿈치/손목이 뒤쪽 베드에 닿지 않도록)
            if metrics['max_opp_y'] > (float(opp_bed_wall_y_m) - float(link_clearance_m)):
                continue
            # 2) 타겟 베드 벽 거리(Depth 실측 또는 설정값) 기준 팔꿈치/손목 간섭 차단
            if bed_wall_y_m is not None:
                wall_lim = float(bed_wall_y_m) - float(link_clearance_m)
                if metrics['max_arm_y'] > wall_lim:
                    continue
                # 사전 접근점(pre_pos) 자체가 베드 벽 깊숙이 박히는 각도 배제
                if metrics['pre_tcp_y'] > float(bed_wall_y_m) + 0.04:
                    continue
            if prefer_compact:
                # 베드 여유 극대화(팔꿈치/손목 |y| 최소화) + 팔 덜 펼침(높은 |J3|) 우선 점수
                score = (
                    3.0 * metrics['max_arm_y']
                    + 2.0 * metrics['max_opp_y']
                    + 0.35 * metrics['mean_extension']
                    + 0.002 * abs(float(yaw))
                )
            else:
                return quat, float(yaw)
        elif not prefer_compact:
            return quat, float(yaw)

        if best_cand is None or score < best_cand[0]:
            best_cand = (score, quat, float(yaw))

    if best_cand is None:
        return None
    return best_cand[1], best_cand[2]
