"""RL 접근 정책을 ROS 에서 돌리기 위한 순수 numpy 계산 (ROS 의존 없음, 단위 테스트 대상).

학습 환경(~/shared/strawberry_hrl/RL, HarvestV4Env)과 같은 정의를 따른다.
- 관측 40차원 순서: hrl_harvest/env_logic.py assemble_obs / OBS_SLICES
- 행동 → TCP 목표: env_logic.ee_targets_from_action (위치 Δ·pos_scale, 월드 Z 축 yaw Δ·yaw_scale, TCP 중심 회전)
- link_6 목표 범위: harvest_v4_env._pre_physics_step 의 pos_min/pos_max
- 접근 성공: env_logic.approach_success (거리 ≤ tol, |yaw 오차| ≤ yaw_tol), 카메라 기준: cam_z − TCP_z ≥ min

가상 프레임(virtual frame)
  학습 환경에서는 로봇 로컬 +x 가 항상 베드 쪽(J1 ≈ 0)이었다. 통합 시뮬레이션에서는 베드가 m0609_base 의 ±y 쪽이고
  (관측 자세 J1 = ±90°, zones_mir250_4bed.yaml), 그대로 넣으면 학습 때 보지 못한 관측이 된다.
  J1 축 = 베이스 z 축이므로, 베이스 프레임을 z 축으로 θ 만큼 돌린 가상 프레임(베드 = +x)에서 관측을 만들고
  행동을 다시 베이스로 돌리면 기구학적으로 같은 문제가 된다 (J1 도 θ 만큼 빼서 넣는다).
"""
from __future__ import annotations

import math

import numpy as np

TCP_OFFSET = 0.244                              # link_6 → 그리퍼 중심 (m0609_kinematics._TCP_OFFSET_Z)
CAM_OFFSET = np.array([-0.0115, 0.0450, 0.0526])  # link_6 → D455 컬러 카메라 (학습 환경 harvest_env.CAM_OFFSET)
OBS_DIM = 40
K_OBST = 4
LINK6_LO = (0.12, -0.55, -0.20)                 # 학습 환경 link_6 목표 하한 (가상 프레임)
LINK6_HI = (0.82, 0.55, 0.65)                   # 상한
EZ = np.array([0.0, 0.0, 1.0])


def rot_z(theta: float) -> np.ndarray:
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def side_angle(target_base: np.ndarray, mode: str = "side") -> float:
    """가상 프레임 회전각 θ. side: 목표 y 부호로 ±90° (베드 방향), target: 목표 방향 그대로, none: 0."""
    if mode == "side":
        return math.copysign(math.pi / 2.0, float(target_base[1])) if abs(float(target_base[1])) > 1e-9 else 0.0
    if mode == "target":
        return math.atan2(float(target_base[1]), float(target_base[0]))
    if mode == "none":
        return 0.0
    raise ValueError(f"rl_frame_mode 는 side|target|none: {mode!r}")


def to_virtual(p_base: np.ndarray, theta: float) -> np.ndarray:
    """베이스 프레임 점/벡터 [..., 3] → 가상 프레임."""
    return np.asarray(p_base, dtype=float) @ rot_z(theta)        # = (R(−θ) p)ᵀ


def from_virtual(p_virt: np.ndarray, theta: float) -> np.ndarray:
    return np.asarray(p_virt, dtype=float) @ rot_z(theta).T


def tool_state(q: np.ndarray, kin) -> dict:
    """관절각 → TCP·자세·카메라 (모두 m0609_base). kin = M0609Kinematics (FK = gripper_center, 회전은 link_6 와 같음)."""
    tcp, R = kin.forward_kinematics(np.asarray(q, dtype=float))
    fwd = R[:, 2]
    link6 = tcp - TCP_OFFSET * fwd
    cam = link6 + R @ CAM_OFFSET
    return {"tcp": tcp, "R": R, "fwd": fwd, "link6": link6, "cam": cam,
            "yaw": math.atan2(float(fwd[1]), float(fwd[0])), "cam_above": float(cam[2] - tcp[2])}


def build_obs(q, qd, finger, st, target, obst, obst_valid, snap_age, theta, holding, min_cam_above) -> np.ndarray:
    """관측 40차원 (가상 프레임). obst: 미숙 딸기 위치 [4,3] (베이스), obst_valid: [4] bool."""
    q = np.asarray(q, dtype=float).copy()
    q[0] = wrap_angle(q[0] - theta)
    tcp_v = to_virtual(st["tcp"], theta)
    tgt_v = to_virtual(np.asarray(target, dtype=float), theta)
    yaw_v = wrap_angle(st["yaw"] - theta)
    v = np.asarray(obst_valid, dtype=bool).astype(float)[:, None]
    rel = to_virtual(np.asarray(obst, dtype=float), theta) - tgt_v[None, :]
    obst_block = np.concatenate([rel * v, v], axis=1).reshape(-1)       # [4×4] = (x,y,z,유효)
    out = np.concatenate([
        q, np.asarray(qd, dtype=float), tcp_v,
        [math.sin(yaw_v), math.cos(yaw_v)], [float(finger)], tgt_v - tcp_v, obst_block,
        [float(snap_age)], [st["cam_above"] - float(min_cam_above)], [1.0 if holding else 0.0],
    ]).astype(np.float32)
    assert out.shape == (OBS_DIM,), out.shape
    return out


def action_to_tcp_target(action, st, theta, pos_scale, yaw_scale, link6_lo=LINK6_LO, link6_hi=LINK6_HI):
    """행동 (Δx,Δy,Δz,Δyaw,trigger) ∈[−1,1] (가상 프레임) → (TCP 목표 위치, 자세 R) (베이스 프레임).
    학습 환경과 같이 link_6 목표를 가상 프레임 박스로 자른 뒤 TCP 로 되돌린다."""
    a = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
    R_new = rot_z(a[3] * yaw_scale) @ st["R"]
    tcp_new = st["tcp"] + from_virtual(a[:3] * pos_scale, theta)
    l6_v = to_virtual(tcp_new - TCP_OFFSET * R_new[:, 2], theta)
    l6_v = np.minimum(np.maximum(l6_v, np.asarray(link6_lo)), np.asarray(link6_hi))
    tcp_new = from_virtual(l6_v, theta) + TCP_OFFSET * R_new[:, 2]
    return tcp_new, R_new


def approach_check(st, target, tol_m, yaw_tol_rad, min_cam_above) -> dict:
    """학습 환경과 같은 접근 성공·카메라 판정. yaw 오차 = 툴 yaw − (베이스→목표 수평 방향)."""
    target = np.asarray(target, dtype=float)
    dist = float(np.linalg.norm(st["tcp"] - target))
    yaw_err = wrap_angle(st["yaw"] - math.atan2(float(target[1]), float(target[0])))
    return {"dist": dist, "yaw_err": yaw_err,
            "success": dist <= tol_m and abs(yaw_err) <= yaw_tol_rad,
            "cam_below": st["cam_above"] < min_cam_above}


def select_obstacles(points, ripeness, target, unripe_threshold, same_berry_radius, fruit_center_offset, k=K_OBST):
    """비전 검출 결과 → 목표 근처 미숙 딸기 k 개 (베이스 프레임). 반환: (pos [k,3], valid [k] bool).
    - ripeness < unripe_threshold 만 미숙으로 본다
    - 목표와 same_berry_radius 안 = 목표 자신 → 제외
    - 검출 위치는 꼭지 근처 파지점 → z − fruit_center_offset 로 과실 중심 근사
    """
    pos = np.zeros((k, 3))
    valid = np.zeros(k, dtype=bool)
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    rip = np.asarray(ripeness, dtype=float).reshape(-1)
    if len(pts) == 0:
        return pos, valid
    target = np.asarray(target, dtype=float)
    keep = (rip < unripe_threshold) & (np.linalg.norm(pts - target, axis=1) > same_berry_radius)
    cand = pts[keep].copy()
    cand[:, 2] -= fruit_center_offset
    order = np.argsort(np.linalg.norm(cand - target, axis=1))[:k]
    pos[: len(order)] = cand[order]
    valid[: len(order)] = True
    return pos, valid


RETRYABLE_APPROACH = ("CAMERA_BELOW", "TIMEOUT", "IK_FAIL")


def should_retry_approach(status: str, attempt: int, max_attempts: int) -> bool:
    """RL 접근 실패 후 다시 할지. attempt = 방금 끝난 시도 번호(1부터), max_attempts = 총 시도 수.
    카메라 위반·시간 초과·IK 연속 실패만 다시 한다 (관절 상태를 못 읽는 경우 등은 다시 해도 같음)."""
    return status in RETRYABLE_APPROACH and attempt < max_attempts


def limit_joint_step(q_from, q_to, max_step_rad: float) -> np.ndarray:
    """관절 변화량 중 가장 큰 것이 max_step_rad 를 넘으면 **모든 관절을 같은 비율로** 줄인다 (진동 방지).
    관절마다 따로 자르면 관절 사이 비율이 깨져 손목 각도가 틀어진다 (기구학 폐루프: 15°/s 에서 개별 자르기 cam_below 20/20,
    같은 비율 줄이기 성공 20/20). max_step_rad ≤ 0 이면 자르지 않음."""
    q_from = np.asarray(q_from, dtype=float)
    d = np.asarray(q_to, dtype=float) - q_from
    m = float(np.max(np.abs(d))) if d.size else 0.0
    if max_step_rad <= 0.0 or m <= max_step_rad:
        return q_from + d
    return q_from + d * (max_step_rad / m)


def smooth_action(prev, new, alpha: float) -> np.ndarray:
    """행동 지수 평활: alpha·new + (1−alpha)·prev. alpha=1 이면 끔, prev=None 이면 new 그대로."""
    new = np.asarray(new, dtype=float)
    if prev is None or alpha >= 1.0:
        return new.copy()
    return alpha * new + (1.0 - alpha) * np.asarray(prev, dtype=float)


# RL 접근 성공 뒤 절단 전 처리
#   rule_line : 남은 거리(≤ 허용치)를 규칙 기반 직선으로 목표까지 진입 (2.5 cm 허용치 모델용, 기본)
#   none      : RL 이 멈춘 곳에서 바로 절단 (허용치를 줄여 다시 학습한 B 모델용)
FINAL_MODES = ("rule_line", "none")


def check_final_mode(mode: str) -> str:
    m = str(mode).strip().lower()
    if m not in FINAL_MODES:
        raise ValueError(f"rl_final_mode 는 {FINAL_MODES} 중 하나: {mode!r}")
    return m


def final_entry_needed(mode: str, dist_m: float, min_dist_m: float = 0.002) -> bool:
    return check_final_mode(mode) == "rule_line" and dist_m > min_dist_m


# 학습 리셋 IK seed (RL/envs/harvest_env.py HarvestEnvCfg.ik_seed_deg). 학습 때 팔은 이 가지(손목 J4 ≈ 0°)에서 시작했다.
TRAINING_IK_SEED_DEG = (-2.3, -26.7, 139.3, -6.1, -22.7, 95.6)


def training_ik_seed(theta: float) -> np.ndarray:
    """학습 리셋 IK seed 를 베드 방향 θ 만큼 J1 으로 돌린 값 (베이스 프레임용 warm start)."""
    q = np.radians(np.array(TRAINING_IK_SEED_DEG, dtype=float))
    q[0] += theta
    return q


def is_training_branch(q) -> bool:
    """학습과 같은 손목 가지인지 (J4 가 ±90° 안). 같은 툴 자세라도 손목이 뒤집힌 가지(J4 ≈ ±180°)는
    정책이 본 적 없는 관절 입력이라 접근이 발산한다 (기구학 폐루프: 뒤집힌 가지 timeout, 정상 가지 51 스텝 성공)."""
    return abs(wrap_angle(float(np.asarray(q)[3]))) < math.pi / 2


# 모델 파일 위치 (우선순위): rl_model_path 파라미터 → <ws>/src/RL/RL_integration/ → 패키지 share/models/
DEFAULT_MODEL_NAME = "pc2_v4_oc_seed7.npz"
WORKSPACE_MODEL_DIR = ("src", "RL", "RL_integration")


def resolve_model_path(param_path: str, share_dir, model_name: str = DEFAULT_MODEL_NAME):
    """→ (경로, 출처 'param'|'workspace'|'package'). share_dir = <ws>/install/integration_rl/share/integration_rl.
    워크스페이스 RL 폴더(ros_ws/src/RL/RL_integration)를 먼저 보고, 없으면 패키지에 들어 있는 복사본을 쓴다."""
    from pathlib import Path

    if str(param_path).strip():
        p = Path(str(param_path)).expanduser()
        if not p.is_file():
            raise FileNotFoundError(f"rl_model_path 파일이 없습니다: {p}")
        return p, "param"
    share = Path(share_dir)
    ws = share.parents[3] if len(share.parents) > 3 else share
    cand = ws.joinpath(*WORKSPACE_MODEL_DIR, model_name)
    if cand.is_file():
        return cand, "workspace"
    pkg = share / "models" / model_name
    if pkg.is_file():
        return pkg, "package"
    raise FileNotFoundError(f"모델이 없습니다: {cand} / {pkg}")
