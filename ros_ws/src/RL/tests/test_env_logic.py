import math

import pytest
import torch

from hrl_harvest.config import load_config
from hrl_harvest.env_logic import (
    OBS_DIM,
    OBS_SLICES,
    OC_CUT,
    OC_HIGH,
    OC_RETRACT,
    CutScript,
    approach_success,
    assemble_obs,
    ee_targets_from_action,
    in_safe_zone,
    obstacle_layout,
    oc_transition,
    quat_apply,
    quat_from_yaw,
    sample_grades,
    sample_start_points,
    snapshot_error,
    tool_frame,
    update_snapshot,
)
from hrl_harvest.geometry import corridor_occupancy, occlusion_grade

CFG = load_config()
DT = 1.0 / 30.0


def gen(seed=0):
    g = torch.Generator()
    g.manual_seed(seed)
    return g


# ---- observation layout ----
def _obs_inputs(n=2, k=4):
    return dict(
        joint_pos=torch.full((n, 6), 0.1), joint_vel=torch.full((n, 6), 0.2),
        ee_pos=torch.tensor([[1.0, 2.0, 3.0]] * n), ee_yaw=torch.full((n,), math.pi / 2),
        gripper=torch.full((n,), 0.9), target_pos=torch.tensor([[1.5, 2.0, 3.0]] * n),
        snap_pos=torch.tensor([[[1.6, 2.0, 3.0]] * k] * n), snap_valid=torch.tensor([[True, False, True, False]] * n),
        snap_age=torch.full((n,), 0.5), cam_above=torch.full((n,), 0.05),
        holding=torch.tensor([True, False]), min_camera_above=0.02,
    )


def test_obs_layout_dim_and_slices():
    assert OBS_DIM == CFG.obs_dim == 40
    covered = []
    for s in OBS_SLICES.values():
        covered += list(range(40))[s]
    assert sorted(covered) == list(range(40))


def test_assemble_obs_values():
    o = assemble_obs(**_obs_inputs())
    assert o.shape == (2, 40)
    assert torch.allclose(o[0, OBS_SLICES["joint_pos"]], torch.full((6,), 0.1))
    assert torch.allclose(o[0, OBS_SLICES["ee_pos"]], torch.tensor([1.0, 2.0, 3.0]))
    assert torch.allclose(o[0, OBS_SLICES["ee_yaw_sincos"]], torch.tensor([1.0, 0.0]), atol=1e-6)
    assert torch.allclose(o[0, OBS_SLICES["target_rel"]], torch.tensor([0.5, 0.0, 0.0]))
    obst = o[0, OBS_SLICES["obstacles"]].view(4, 4)
    # 슬롯 = (목표 기준 상대위치 3, 유효 1); 무효 슬롯은 0
    assert torch.allclose(obst[0], torch.tensor([0.1, 0.0, 0.0, 1.0]), atol=1e-6)
    assert torch.allclose(obst[1], torch.zeros(4))
    assert o[0, OBS_SLICES["snap_age"]].item() == pytest.approx(0.5)
    assert o[0, OBS_SLICES["cam_above_margin"]].item() == pytest.approx(0.03)
    assert o[0, OBS_SLICES["holding"]].item() == 1.0 and o[1, OBS_SLICES["holding"]].item() == 0.0


# ---- quaternion / tool frame / action ----
def test_quat_yaw_rotation():
    q = quat_from_yaw(torch.tensor([math.pi / 2]))
    v = quat_apply(q, torch.tensor([[1.0, 0.0, 0.0]]))
    assert torch.allclose(v, torch.tensor([[0.0, 1.0, 0.0]]), atol=1e-6)


def test_tool_frame_identity():
    q = torch.tensor([[1.0, 0.0, 0.0, 0.0]])
    grip, cam, fwd, yaw = tool_frame(torch.zeros(1, 3), q, 0.244, (-0.0115, -0.0550, 0.0526))
    assert torch.allclose(grip, torch.tensor([[0.0, 0.0, 0.244]]))
    assert torch.allclose(cam, torch.tensor([[-0.0115, -0.0550, 0.0526]]))
    assert torch.allclose(fwd, torch.tensor([[0.0, 0.0, 1.0]]))
    assert yaw.shape == (1,)


def test_ee_targets_keep_tcp_on_pure_yaw():
    # 툴 +Z 가 +X (수평) 를 향하는 자세: y축 기준 +90°
    q = torch.tensor([[math.cos(math.pi / 4), 0.0, math.sin(math.pi / 4), 0.0]])
    p = torch.tensor([[0.2, 0.0, 0.5]])
    a = torch.tensor([[0.0, 0.0, 0.0, 1.0, 0.0]])
    pos_t, quat_t = ee_targets_from_action(a, p, q, pos_scale=0.01, yaw_scale=0.1, tcp_offset=0.244)
    tcp0, _, _, yaw0 = tool_frame(p, q, 0.244, (0.0, 0.0, 0.0))
    tcp1, _, _, yaw1 = tool_frame(pos_t, quat_t, 0.244, (0.0, 0.0, 0.0))
    assert torch.allclose(tcp0, tcp1, atol=1e-6)  # yaw 는 TCP 를 축으로 돈다
    assert (yaw1 - yaw0).item() == pytest.approx(0.1, abs=1e-5)


def test_ee_targets_translation_clipped():
    q = torch.tensor([[1.0, 0.0, 0.0, 0.0]])
    p = torch.zeros(1, 3)
    pos_t, quat_t = ee_targets_from_action(torch.tensor([[5.0, -1.0, 0.5, 0.0, 1.0]]), p, q, 0.01, 0.1, 0.244)
    assert torch.allclose(pos_t, torch.tensor([[0.01, -0.01, 0.005]]), atol=1e-7)
    assert torch.allclose(quat_t, q)


# ---- snapshot ----
def test_snapshot_update_only_masked_with_noise_and_dropout():
    n, k = 2000, 4
    true = torch.zeros(n, k, 3)
    valid = torch.ones(n, k, dtype=torch.bool)
    mask = torch.zeros(n, dtype=torch.bool)
    mask[: n // 2] = True
    old_pos = torch.full((n, k, 3), 9.0)
    old_valid = torch.zeros(n, k, dtype=torch.bool)
    old_age = torch.full((n,), 3.0)
    pos, val, age = update_snapshot(old_pos, old_valid, old_age, true, valid, mask, 0.005, 0.1, gen(1))
    m = n // 2
    assert torch.all(pos[m:] == 9.0) and not val[m:].any() and torch.all(age[m:] == 3.0)
    assert torch.all(age[:m] == 0.0)
    assert pos[:m].std().item() == pytest.approx(0.005, rel=0.1)
    assert (1.0 - val[:m].float().mean().item()) == pytest.approx(0.1, abs=0.02)


def test_snapshot_respects_true_invalid_and_seed():
    true = torch.zeros(3, 4, 3)
    tv = torch.tensor([[True, False, True, False]] * 3)
    m = torch.ones(3, dtype=torch.bool)
    a = update_snapshot(torch.zeros(3, 4, 3), tv, torch.zeros(3), true, tv, m, 0.005, 0.0, gen(7))
    b = update_snapshot(torch.zeros(3, 4, 3), tv, torch.zeros(3), true, tv, m, 0.005, 0.0, gen(7))
    assert torch.equal(a[0], b[0])
    assert torch.equal(a[1], tv)


def test_snapshot_error_roi_and_missing():
    tgt = torch.zeros(1, 3)
    true = torch.tensor([[[0.03, 0, 0], [0.0, 0.04, 0], [0.5, 0, 0], [0, 0, 0]]])
    tv = torch.tensor([[True, True, True, False]])
    snap = true.clone()
    snap[0, 0, 0] += 0.01
    sv = torch.tensor([[True, False, True, False]])  # 1번은 누락 → roi_radius 로 계산
    e = snapshot_error(snap, sv, true, tv, tgt, roi_radius=0.05)
    assert e.item() == pytest.approx((0.01 + 0.05) / 2)
    assert snapshot_error(snap, sv, true, torch.zeros_like(tv), tgt, 0.05).item() == 0.0


# ---- cut script ----
def test_cut_script_sequence():
    cs = CutScript(2, "cpu", CFG, timeout_s=1.0)
    finger = torch.tensor([0.9, 0.9])
    tgt, done, fail = cs.step(finger, DT)
    assert torch.allclose(tgt, torch.full((2,), CFG.nipper_open_rad)) and not done.any()
    cs.start(torch.tensor([True, False]))
    steps = 0
    while cs.state[0] == CutScript.PREGRASP:
        tgt, done, fail = cs.step(finger, DT)
        if cs.state[0] == CutScript.PREGRASP:
            assert tgt[0].item() == pytest.approx(CFG.pregrasp_rad)
        steps += 1
    assert steps == round(CFG.pregrasp_hold_s / DT)
    assert tgt[0].item() == pytest.approx(CFG.cut_rad) and tgt[1].item() == pytest.approx(CFG.nipper_open_rad)
    tgt, done, fail = cs.step(torch.tensor([1.12, 0.9]), DT)
    assert not done.any()
    tgt, done, fail = cs.step(torch.tensor([CFG.cut_threshold_rad, 0.9]), DT)
    assert done.tolist() == [True, False] and not fail.any()
    tgt, done, _ = cs.step(torch.tensor([1.15, 0.9]), DT)
    assert not done.any() and cs.state[0] == CutScript.DONE  # 이벤트는 1회
    assert tgt[0].item() == pytest.approx(CFG.cut_rad)


def test_cut_script_timeout_fails_then_reset():
    cs = CutScript(1, "cpu", CFG, timeout_s=0.5)
    cs.start(torch.tensor([True]))
    fails = []
    for _ in range(60):
        _, _, f = cs.step(torch.tensor([1.0]), DT)
        fails.append(bool(f[0]))
    assert sum(fails) == 1 and cs.state[0] == CutScript.FAILED
    cs.reset(torch.tensor([0]))
    assert cs.state[0] == CutScript.IDLE


# ---- OC transitions ----
def _oc(phase, **kw):
    n = len(phase)
    z = torch.zeros(n, dtype=torch.bool)
    args = dict(named=True, active=torch.full((n,), 2), approach_ok=z, captured=z, push_clear=z,
                cut_done=z, cut_failed=z)
    args.update(kw)
    return oc_transition(torch.tensor(phase), **args)


def test_oc_approach_success_starts_cut_without_decision():
    ph, dec, start = _oc([OC_HIGH, OC_HIGH], approach_ok=torch.tensor([True, False]))
    assert ph.tolist() == [OC_CUT, OC_HIGH] and start.tolist() == [True, False] and not dec.any()


def test_oc_named_approach_needs_active_approach():
    ph, _, start = _oc([OC_HIGH], active=torch.tensor([1]), approach_ok=torch.tensor([True]))
    assert ph.tolist() == [OC_HIGH] and not start.any()
    ph, _, start = _oc([OC_HIGH], named=False, active=torch.tensor([-1]), approach_ok=torch.tensor([True]))
    assert ph.tolist() == [OC_CUT] and start.all()


def test_oc_option_end_events_need_decision_only_named():
    act = torch.tensor([0, 1, 2])
    cap = torch.tensor([True, True, True])
    clr = torch.tensor([False, True, False])
    _, dec, _ = _oc([OC_HIGH] * 3, active=act, captured=cap, push_clear=clr)
    assert dec.tolist() == [True, True, False]
    _, dec, _ = _oc([OC_HIGH] * 3, named=False, active=act, captured=cap, push_clear=clr)
    assert not dec.any()


def test_oc_cut_outcomes():
    t, f = torch.tensor([True, False]), torch.tensor([False, True])
    ph, dec, _ = _oc([OC_CUT, OC_CUT], cut_done=t, cut_failed=f)
    assert ph.tolist() == [OC_RETRACT, OC_HIGH] and dec.tolist() == [False, True]
    ph, dec, _ = _oc([OC_CUT, OC_CUT], named=False, cut_done=t, cut_failed=f)
    assert ph.tolist() == [OC_HIGH, OC_HIGH] and dec.tolist() == [True, True]


def test_oc_retract_phase_stays():
    ph, dec, _ = _oc([OC_RETRACT], approach_ok=torch.tensor([True]), captured=torch.tensor([True]))
    assert ph.tolist() == [OC_RETRACT] and not dec.any()


# ---- sampling / success ----
def test_sample_grades_only_from_curriculum():
    g = sample_grades(500, (0, 2), gen(3), "cpu")
    assert set(g.tolist()) == {0, 2}


def test_start_points_within_spread():
    grasp = torch.tensor([[0.46, 0.0, 0.45]]).repeat(1000, 1)
    d = torch.tensor([[1.0, 0.0, 0.0]]).repeat(1000, 1)
    p = sample_start_points(grasp, d, 0.10, 0.03, gen(4))
    off = p - (grasp - 0.10 * d)
    assert off.abs().max().item() <= 0.03 + 1e-6 and off.abs().max().item() > 0.02
    p0 = sample_start_points(grasp, d, 0.10, 0.0, gen(4))
    assert torch.allclose(p0, grasp - 0.10 * d)


@pytest.mark.parametrize("grade", [0, 1, 2, 3])
def test_obstacle_layout_yields_requested_grade(grade):
    n, k, R = 300, 4, 0.015
    r = CFG.nipper_half_width + CFG.corridor_margin
    grasp = torch.tensor([[0.46, 0.0, 0.45]]).repeat(n, 1)
    pre = grasp - torch.tensor([0.10, 0.0, 0.0])
    grades = torch.full((n,), grade)
    pos, active = obstacle_layout(grasp, pre, grades, k, r, R, gen(grade))
    assert pos.shape == (n, k, 3) and active.shape == (n, k)
    occ = corridor_occupancy(pre, grasp, pos, R, active, r)
    assert torch.all(occlusion_grade(occ, CFG.grade_bounds) == grade)
    assert not active[:, 2:].any()
    # 장애물 과실이 목표 과실과 겹치지 않음
    assert (torch.linalg.norm(pos - grasp[:, None], dim=-1)[active] > 2 * R).all()


def test_approach_success_and_safe_zone():
    tol = math.radians(CFG.approach_yaw_tol_deg)
    ok = approach_success(torch.tensor([0.01, 0.011, 0.005]), torch.tensor([0.0, 0.0, tol + 0.01]), CFG)
    assert ok.tolist() == [True, False, False]
    z = in_safe_zone(torch.tensor([[0.30, 0, 0], [0.31, 0, 0]]), torch.tensor([True, True]), 0.45, 0.15)
    assert z.tolist() == [True, False]
    assert not in_safe_zone(torch.tensor([[0.0, 0, 0]]), torch.tensor([False]), 0.45, 0.15).any()
