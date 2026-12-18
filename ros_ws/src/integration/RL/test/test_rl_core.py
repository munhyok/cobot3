"""integration_rl.rl_core 단위 테스트 (ROS·Isaac 불필요, numpy + m0609_kinematics)."""
import math

import numpy as np
import pytest

from integration_rl import rl_core as C
from strawberry_harvest.m0609_kinematics import DEFAULT_WARM_START_RAD, M0609Kinematics, build_horizontal_approach_quat
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat

KIN = M0609Kinematics()
# +y(왼쪽 베드) 쪽 IK 시작값: 기본 warm start 에서 J1 만 +90°
SEED_LEFT = np.array(DEFAULT_WARM_START_RAD, dtype=float) + np.array([math.pi / 2, 0, 0, 0, 0, 0])
# 도달 가능한 목표 (사전 접근점 10 cm 앞도 J3 한계 안)
TARGET_LEFT = np.array([0.0, 0.70, 0.26])


# ---------------------------------------------------------------- 기준 프레임 (베드 쪽)
def test_side_angle_modes():
    assert C.side_angle(np.array([0.05, 0.60, 0.25]), "side") == pytest.approx(math.pi / 2)
    assert C.side_angle(np.array([0.05, -0.60, 0.25]), "side") == pytest.approx(-math.pi / 2)
    assert C.side_angle(np.array([0.60, 0.0, 0.25]), "none") == 0.0
    assert C.side_angle(np.array([0.3, 0.3, 0.0]), "target") == pytest.approx(math.pi / 4)
    with pytest.raises(ValueError):
        C.side_angle(np.zeros(3), "bogus")


def test_to_from_virtual_roundtrip():
    p = np.array([0.1, 0.62, 0.24])
    th = math.pi / 2
    v = C.to_virtual(p, th)
    assert v == pytest.approx([0.62, -0.1, 0.24])     # 베드가 +x 가 됨
    assert C.from_virtual(v, th) == pytest.approx(p)


# ---------------------------------------------------------------- 툴 상태 (FK)
def test_tool_state_matches_fk_and_horizontal_camera_up():
    target = TARGET_LEFT
    quat = build_horizontal_approach_quat(target)
    q, ok = KIN.inverse_kinematics(target - 0.10 * np.array([0, 1, 0]), quat, warm_start=SEED_LEFT)
    assert ok
    st = C.tool_state(q, KIN)
    pos, R = KIN.forward_kinematics(q)
    assert st["tcp"] == pytest.approx(pos)
    assert st["fwd"] == pytest.approx(R[:, 2])
    assert st["yaw"] == pytest.approx(math.pi / 2, abs=1e-3)       # +y 를 향함
    assert 0.03 < st["cam_above"] < 0.07                           # 수평 자세 카메라 여유 (~4.7 cm)


# ---------------------------------------------------------------- 관측 40차원
def _obs_args(theta=0.0):
    q = np.array([0.1, -0.4, 1.9, 0.0, 0.3, 1.6])
    qd = np.array([0.01, 0.0, -0.02, 0.0, 0.0, 0.0])
    st = C.tool_state(q, KIN)
    target = st["tcp"] + np.array([0.08, 0.01, 0.0])
    obst = np.array([[0.02, 0.03, 0.0], [0, 0, 0], [0, 0, 0], [0, 0, 0]]) + target
    valid = np.array([True, False, False, False])
    return dict(q=q, qd=qd, finger=0.9, st=st, target=target, obst=obst, obst_valid=valid,
                snap_age=1.5, theta=theta, holding=False, min_cam_above=0.02)


def test_build_obs_layout_theta0():
    a = _obs_args(0.0)
    o = C.build_obs(**a)
    assert o.shape == (40,)
    assert o[0:6] == pytest.approx(a["q"])
    assert o[6:12] == pytest.approx(a["qd"])
    assert o[12:15] == pytest.approx(a["st"]["tcp"])
    assert o[15:17] == pytest.approx([math.sin(a["st"]["yaw"]), math.cos(a["st"]["yaw"])])
    assert o[17] == pytest.approx(0.9)
    assert o[18:21] == pytest.approx(a["target"] - a["st"]["tcp"])
    assert o[21:25] == pytest.approx([0.02, 0.03, 0.0, 1.0])
    assert o[25:37] == pytest.approx(np.zeros(12))                  # 무효 슬롯 = 0
    assert o[37] == pytest.approx(1.5)
    assert o[38] == pytest.approx(a["st"]["cam_above"] - 0.02)
    assert o[39] == 0.0


def test_build_obs_rotation_invariance():
    """같은 자세를 J1 로 θ 돌린 것은 가상 프레임에서 같은 관측이어야 한다 (J1 축 = 베이스 z)."""
    a = _obs_args(0.0)
    o0 = C.build_obs(**a)
    th = math.pi / 2
    q_rot = a["q"].copy(); q_rot[0] += th
    st_rot = C.tool_state(q_rot, KIN)
    Rz = C.rot_z(th)
    b = dict(a, q=q_rot, st=st_rot, target=Rz @ a["target"], obst=(Rz @ a["obst"].T).T, theta=th)
    o1 = C.build_obs(**b)
    assert o1 == pytest.approx(o0, abs=1e-6)


# ---------------------------------------------------------------- 행동 → TCP 목표
def test_action_zero_keeps_pose():
    st = C.tool_state(np.array([1.6, -0.4, 1.9, 0.0, 0.3, 1.6]), KIN)
    tcp, R = C.action_to_tcp_target(np.zeros(5), st, math.pi / 2, 0.01, 0.05)
    assert tcp == pytest.approx(st["tcp"])
    assert R == pytest.approx(st["R"])


def test_action_moves_in_virtual_frame_and_yaws_about_world_z():
    st = C.tool_state(np.array([1.6, -0.4, 1.9, 0.0, 0.3, 1.6]), KIN)
    th = math.pi / 2
    a = np.array([1.0, 0.0, 0.0, 1.0, 0.0])                         # 가상 +x (베드 쪽) 1 cm, yaw +0.05
    tcp, R = C.action_to_tcp_target(a, st, th, 0.01, 0.05)
    assert tcp - st["tcp"] == pytest.approx([0.0, 0.01, 0.0], abs=1e-9)   # 베이스 +y
    assert R == pytest.approx(C.rot_z(0.05) @ st["R"])
    assert np.linalg.norm(tcp - st["tcp"]) == pytest.approx(0.01)


def test_action_clipped_to_unit_box():
    st = C.tool_state(np.array([1.6, -0.4, 1.9, 0.0, 0.3, 1.6]), KIN)
    t1, _ = C.action_to_tcp_target(np.array([5.0, 0, 0, 0, 0]), st, math.pi / 2, 0.01, 0.05)
    assert np.linalg.norm(t1 - st["tcp"]) == pytest.approx(0.01)


def test_action_link6_clamped_to_training_box():
    """학습 환경처럼 link_6 목표를 가상 프레임 [0.12..0.82, ±0.55, −0.20..0.65] 로 자른다."""
    st = C.tool_state(np.array([0.0, -0.4, 1.9, 0.0, 0.3, 0.0]), KIN)
    l6_before = st["link6"]
    lo, hi = (0.12, -0.55, l6_before[2] + 0.05), (0.82, 0.55, l6_before[2] + 0.06)   # z 띠를 위로 옮김
    tcp, R = C.action_to_tcp_target(np.zeros(5), st, 0.0, 0.01, 0.05, link6_lo=lo, link6_hi=hi)
    l6 = tcp - C.TCP_OFFSET * R[:, 2]
    assert l6[2] == pytest.approx(lo[2])
    assert l6[0] == pytest.approx(l6_before[0]) and l6[1] == pytest.approx(l6_before[1])


# ---------------------------------------------------------------- 판정
def test_approach_check():
    target = TARGET_LEFT
    quat = build_horizontal_approach_quat(target)
    q, ok = KIN.inverse_kinematics(target, quat, warm_start=SEED_LEFT)
    assert ok
    st = C.tool_state(q, KIN)
    chk = C.approach_check(st, target, tol_m=0.025, yaw_tol_rad=math.radians(10), min_cam_above=0.02)
    assert chk["success"] and not chk["cam_below"]
    assert chk["dist"] < 1e-3 and abs(chk["yaw_err"]) < 1e-3


# ---------------------------------------------------------------- 미숙 딸기 선택 (비전)
def test_select_obstacles():
    target = np.array([0.0, 0.62, 0.24])
    pts = np.array([
        [0.0, 0.62, 0.245],   # 목표 자신 (2 cm 안) → 제외
        [0.05, 0.62, 0.26],   # 미숙, 가까움
        [0.20, 0.62, 0.26],   # 미숙, 멂
        [0.03, 0.60, 0.25],   # 완숙 → 제외
        [0.04, 0.63, 0.22],   # 미숙
    ])
    ripe = np.array([0.9, 0.2, 0.1, 0.9, 0.3])
    pos, valid = C.select_obstacles(pts, ripe, target, unripe_threshold=0.5,
                                    same_berry_radius=0.02, fruit_center_offset=0.02, k=4)
    assert pos.shape == (4, 3) and valid.tolist() == [True, True, True, False]
    # 가까운 순, 과실 중심 보정(z − 0.02)
    assert pos[0] == pytest.approx([0.05, 0.62, 0.24])     # 거리 5.0 cm
    assert pos[1] == pytest.approx([0.04, 0.63, 0.20])     # 거리 5.7 cm
    assert pos[2] == pytest.approx([0.20, 0.62, 0.24])
    assert pos[3] == pytest.approx([0, 0, 0])


def test_select_obstacles_empty():
    pos, valid = C.select_obstacles(np.zeros((0, 3)), np.zeros(0), np.zeros(3), 0.5, 0.02, 0.02)
    assert pos.shape == (4, 3) and not valid.any()


# ---------------------------------------------------------------- 접근 재시도 판단
@pytest.mark.parametrize("status,attempt,max_attempts,expect", [
    ("CAMERA_BELOW", 1, 3, True),
    ("TIMEOUT", 2, 3, True),
    ("IK_FAIL", 1, 3, True),
    ("TIMEOUT", 3, 3, False),          # 총 3번 다 씀
    ("SUCCESS", 1, 3, False),          # 성공은 재시도 아님
    ("NO_JOINT_STATES", 1, 3, False),  # 상태를 못 읽는 건 다시 해도 소용없음
    ("TIMEOUT", 1, 1, False),          # 재시도 끔 (총 1번)
])
def test_should_retry_approach(status, attempt, max_attempts, expect):
    assert C.should_retry_approach(status, attempt, max_attempts) is expect


# ---------------------------------------------------------------- 진동 방지: 관절 스텝 제한 · 행동 평활
def test_limit_joint_step_scales_all_joints_uniformly():
    q0 = np.zeros(6)
    q1 = np.radians([10.0, -0.2, 0.3, -5.0, 0.0, 0.49])
    out = C.limit_joint_step(q0, q1, math.radians(0.5))          # 최대 10° → 0.5° : 모든 관절 × 0.05
    assert np.degrees(out) == pytest.approx([0.5, -0.01, 0.015, -0.25, 0.0, 0.0245])


def test_limit_joint_step_small_step_unchanged():
    q1 = np.radians([0.3, -0.2, 0.1, 0, 0, 0])
    assert C.limit_joint_step(np.zeros(6), q1, math.radians(0.5)) == pytest.approx(q1)


def test_limit_joint_step_disabled_when_nonpositive():
    q1 = np.radians([10.0, 0, 0, 0, 0, 0])
    assert C.limit_joint_step(np.zeros(6), q1, 0.0) == pytest.approx(q1)


def test_smooth_action():
    prev = np.array([1.0, 0, 0, 0, 0]); new = np.array([-1.0, 0, 0, 0, 0])
    assert C.smooth_action(prev, new, 1.0) == pytest.approx(new)           # 1.0 = 끔
    assert C.smooth_action(prev, new, 0.5) == pytest.approx([0.0, 0, 0, 0, 0])
    assert C.smooth_action(None, new, 0.5) == pytest.approx(new)           # 첫 스텝


# ---------------------------------------------------------------- 최종 진입 모드 (B 모델 대비 파라미터)
def test_final_modes():
    assert C.check_final_mode("rule_line") == "rule_line"
    assert C.check_final_mode(" NONE ") == "none"
    with pytest.raises(ValueError):
        C.check_final_mode("straight")


@pytest.mark.parametrize("mode,dist,expect", [
    ("rule_line", 0.024, True),
    ("rule_line", 0.001, False),     # 이미 목표 (2 mm 이하) → 생략
    ("none", 0.024, False),          # B 모델(좁은 허용치)용: RL 이 멈춘 곳에서 바로 절단
])
def test_final_entry_needed(mode, dist, expect):
    assert C.final_entry_needed(mode, dist) is expect


# ---------------------------------------------------------------- 손목 가지(branch): 학습과 같은 관절 배치
def test_training_branch_detection():
    assert C.is_training_branch(np.radians([88.5, -3.6, 138.5, -2.2, -44.9, 91.6]))
    assert not C.is_training_branch(np.radians([88.5, -3.6, 138.5, -182.2, 44.9, 271.6]))   # 손목 뒤집힘
    assert not C.is_training_branch(np.radians([0, 0, 0, 178.0, 0, 0]))


def test_training_seed_rotated_by_theta():
    s0 = C.training_ik_seed(0.0)
    s1 = C.training_ik_seed(math.pi / 2)
    assert np.degrees(s0) == pytest.approx([-2.3, -26.7, 139.3, -6.1, -22.7, 95.6])   # 학습 리셋 IK seed
    assert s1[0] == pytest.approx(s0[0] + math.pi / 2) and s1[1:] == pytest.approx(s0[1:])


def test_replan_with_training_seed_fixes_flipped_wrist():
    target = TARGET_LEFT
    quat = build_horizontal_approach_quat(target)
    path, ok = KIN.plan_cartesian_line(target - 0.10 * np.array([0, 1, 0]), target, quat, steps=10, warm_start=None)
    assert ok and not C.is_training_branch(path[0])            # warm start 없으면 뒤집힌 가지
    path2, ok2 = KIN.plan_cartesian_line(target - 0.10 * np.array([0, 1, 0]), target, quat, steps=10,
                                         warm_start=C.training_ik_seed(C.side_angle(target, "side")))
    assert ok2 and C.is_training_branch(path2[0])


# ---------------------------------------------------------------- 모델 경로 (ros_ws/src/RL/RL_integration 우선)
def _ws(tmp_path):
    share = tmp_path / "install" / "integration_rl" / "share" / "integration_rl"
    (share / "models").mkdir(parents=True)
    return tmp_path, share


def test_model_path_prefers_workspace_rl_folder(tmp_path):
    ws, share = _ws(tmp_path)
    (share / "models" / "pc2_v4_oc_seed7.npz").write_bytes(b"pkg")
    rl = ws / "src" / "RL" / "RL_integration"; rl.mkdir(parents=True)
    (rl / "pc2_v4_oc_seed7.npz").write_bytes(b"ws")
    path, src = C.resolve_model_path("", share)
    assert path == rl / "pc2_v4_oc_seed7.npz" and src == "workspace"


def test_model_path_falls_back_to_package_copy(tmp_path):
    _, share = _ws(tmp_path)
    (share / "models" / "pc2_v4_oc_seed7.npz").write_bytes(b"pkg")
    path, src = C.resolve_model_path("", share)
    assert path == share / "models" / "pc2_v4_oc_seed7.npz" and src == "package"


def test_model_path_explicit_param_wins(tmp_path):
    _, share = _ws(tmp_path)
    f = tmp_path / "b_model.npz"; f.write_bytes(b"b")
    assert C.resolve_model_path(str(f), share) == (f, "param")


def test_model_path_missing_raises(tmp_path):
    _, share = _ws(tmp_path)
    with pytest.raises(FileNotFoundError):
        C.resolve_model_path("", share)
    with pytest.raises(FileNotFoundError):
        C.resolve_model_path(str(tmp_path / "nope.npz"), share)
