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


def test_approach_success_zero():
    grip = T([[0.0, 0.0, 0.0]], **F)
    tgt = T([[0.01, 0.0, 0.0]], **F)
    r = reward_approach(grip, tgt, T([0.0], **F), T([False]), cfg)
    assert r.shape == (1,)
    assert r.item() == pytest.approx(0.0, abs=1e-12)


def test_approach_far_is_minus_07():
    grip = T([[0.0, 0.0, 0.0]], **F)
    tgt = T([[0.5, 0.0, 0.0]], **F)
    r = reward_approach(grip, tgt, T([0.0], **F), T([False]), cfg)
    assert r.item() == pytest.approx(-0.7)


def test_approach_yaw_and_contact():
    grip = torch.zeros(3, 3, dtype=torch.float64)
    tgt = torch.zeros(3, 3, dtype=torch.float64)
    yaw = T([math.radians(10.0) - 1e-9, math.radians(11.0), 0.0], **F)
    r = reward_approach(grip, tgt, yaw, T([False, False, True]), cfg)
    assert r.tolist() == pytest.approx([0.0, -0.3, -0.5])


def test_push_window():
    d = T([0.04, 0.045, 0.039, 0.046], **F)
    r = reward_push(d, torch.zeros(4, **F), torch.zeros(4, dtype=torch.bool), cfg)
    assert r.tolist() == pytest.approx([0.0, 0.0, -0.7, -0.7])


def test_push_target_contact_and_yaw():
    d = T([0.042, 0.042], **F)
    r = reward_push(d, T([math.radians(20), 0.0], **F), T([False, True]), cfg)
    assert r.tolist() == pytest.approx([-0.3, -0.5])


def test_retract():
    t, f = T([True, True, False, True]), T([False, True, False, False])
    r = reward_retract(t, T([False, True, False, False]), T([False, False, False, True]))
    assert r.tolist() == pytest.approx([0.0, -1.0, -1.0, -0.5])
    assert f.dtype == torch.bool


def test_observe_valid_capture_zero():
    r = reward_observe(T([True]), T([0]), 0.01, T([0.0]))
    assert r.item() == 0.0


def test_observe_valid_capture_minus_obstacle_err():
    r = reward_observe(T([True]), T([0]), 0.01, T([0.25]))
    assert r.item() == pytest.approx(-0.25)


def test_observe_violation_capture_minus_one():
    r = reward_observe(T([True]), T([8]), 0.01, T([0.25]))
    assert r.item() == -1.0


def test_observe_step_cost():
    r = reward_observe(T([False]), T([0]), 0.01, T([0.25]))
    assert r.item() == pytest.approx(-0.01)


def test_camera_below_terminates():
    pen, term = camera_below_penalty(T([0.019, 0.02], **F), cfg)
    assert term.tolist() == [True, False]
    assert pen.tolist() == [5.0, 0.0]
    assert term.dtype == torch.bool


def test_reward_high():
    assert reward_high(T([True, False])).tolist() == [0.0, -1.0]


def test_push_more_costly_than_approach():
    assert OPTION_CALL_COST["push"] > OPTION_CALL_COST["approach"]


def test_float32_dtype_follows_input():
    r = reward_approach(torch.zeros(2, 3), torch.zeros(2, 3), torch.zeros(2), torch.zeros(2, dtype=torch.bool), cfg)
    assert r.dtype == torch.float32 and r.shape == (2,)
