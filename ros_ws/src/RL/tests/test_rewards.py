import math

import pytest
import torch

from hrl_harvest.config import load_config
from hrl_harvest.rewards import (
    OPTION_CALL_COST,
    camera_below_penalty,
    reward_approach,
    reward_high,
    reward_observe,
    reward_push,
    reward_retract,
)

F = dict(dtype=torch.float64)
cfg = load_config()


def T(x, **kw):
    return torch.tensor(x, **kw)


def test_approach_success_gives_positive_bonus():
    grip = T([[0.0, 0.0, 0.0]], **F)
    tgt = T([[0.01, 0.0, 0.0]], **F)
    r = reward_approach(grip, tgt, T([0.0], **F), T([False]), cfg)
    assert r.shape == (1,)
    assert r.item() == pytest.approx(5.0, abs=1e-12)


def test_approach_shaping_monotonic_with_distance():
    tgt = torch.zeros(4, 3, dtype=torch.float64)
    grip = T([[0.20, 0.0, 0.0], [0.10, 0.0, 0.0], [0.03, 0.0, 0.0], [0.005, 0.0, 0.0]], **F)
    r = reward_approach(grip, tgt, torch.zeros(4, **F), torch.zeros(4, dtype=torch.bool), cfg)
    assert r[0].item() == pytest.approx(-0.7)
    assert r[0].item() < r[1].item() < r[2].item() < 0.0 < r[3].item()


def test_approach_yaw_and_contact():
    grip = torch.zeros(3, 3, dtype=torch.float64)
    tgt = torch.zeros(3, 3, dtype=torch.float64)
    yaw = T([math.radians(10.0) - 1e-9, math.radians(45.0), 0.0], **F)
    r = reward_approach(grip, tgt, yaw, T([False, False, True]), cfg)
    # idx 0: within dist & yaw tol -> +5.0
    # idx 1: within dist tol, yaw 45 deg (outside 10 deg tol) -> no bonus, -0.3 * 0.5 = -0.15
    # idx 2: within dist & yaw tol (+5.0) minus contact penalty (-0.5) = +4.5
    assert r.tolist() == pytest.approx([5.0, -0.15, 4.5])


def test_push_shaping_and_no_far_penalty():
    # d >= 0.04 should give +5.0 (including 0.046+! No penalty for pushing farther), and d < 0.04 increases monotonically
    d = T([0.01, 0.025, 0.039, 0.04, 0.06], **F)
    r = reward_push(d, torch.zeros(5, **F), torch.zeros(5, dtype=torch.bool), cfg)
    assert r[0].item() < r[1].item() < r[2].item() < 0.0
    assert r[3].item() == pytest.approx(5.0)
    assert r[4].item() == pytest.approx(5.0)


def test_push_occupancy_alignment_and_contact():
    d = T([0.042, 0.042, 0.042], **F)
    occ = T([0.4, 0.0, 0.0], **F)
    r = reward_push(d, T([0.0, math.radians(45.0), 0.0], **F), T([False, False, True]), cfg, occupancy=occ)
    # idx 0: occ > 0 -> not cleared yet (-0.7 * 0.2 = -0.14)
    # idx 1: occ == 0 -> cleared (+5.0) + yaw penalty (-0.15) = 4.85
    # idx 2: occ == 0 -> cleared (+5.0) - target contact (0.5) = 4.5
    assert r.tolist() == pytest.approx([-0.14, 4.85, 4.5])


def test_retract_shaping_and_bonus():
    # Without dist_to_safe
    r = reward_retract(T([True, True, False, True]), T([False, True, False, False]), T([False, False, False, True]))
    assert r.tolist() == pytest.approx([5.0, 4.0, -1.0, 4.5])

    # With dist_to_safe: closer to safe zone yields higher reward
    d_safe = T([0.15, 0.075, 0.01, 0.0], **F)
    r_prog = reward_retract(T([False, False, False, True]), torch.zeros(4, dtype=torch.bool), torch.zeros(4, dtype=torch.bool), dist_to_safe=d_safe)
    assert r_prog[0].item() < r_prog[1].item() < r_prog[2].item() < 0.0 < r_prog[3].item()


def test_observe_valid_capture_positive_and_violation_worse_than_waiting():
    r_ok = reward_observe(T([True]), T([0]), 0.01, T([0.0]))
    r_err = reward_observe(T([True]), T([0]), 0.01, T([0.25]))
    r_bad = reward_observe(T([True]), T([8]), 0.01, T([0.25]))
    r_step = reward_observe(T([False]), T([0]), 0.01, T([0.25]))
    assert r_ok.item() == pytest.approx(3.0)
    assert r_err.item() == pytest.approx(2.75)
    assert r_step.item() == pytest.approx(-0.01)
    # 180 steps of waiting (-1.80) must be strictly better than immediate bad capture (-3.0) to prevent 1-step suicide
    assert r_bad.item() == pytest.approx(-3.0)
    assert r_bad.item() < 180 * r_step.item()


def test_camera_below_terminates():
    pen, term = camera_below_penalty(T([0.019, 0.02], **F), cfg)
    assert term.tolist() == [True, False]
    assert pen.tolist() == [5.0, 0.0]
    assert term.dtype == torch.bool


def test_reward_high():
    assert reward_high(T([True, False])).tolist() == [5.0, -1.0]


def test_push_more_costly_than_approach():
    assert OPTION_CALL_COST["push"] > OPTION_CALL_COST["approach"]


def test_float32_dtype_follows_input():
    r = reward_approach(torch.zeros(2, 3), torch.zeros(2, 3), torch.zeros(2), torch.zeros(2, dtype=torch.bool), cfg)
    assert r.dtype == torch.float32 and r.shape == (2,)
