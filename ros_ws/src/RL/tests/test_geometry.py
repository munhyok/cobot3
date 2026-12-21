import math

import pytest
import torch

from hrl_harvest.config import load_config
from hrl_harvest.geometry import (
    camera_above_gripper,
    corridor_occupancy,
    observe_violations,
    occlusion_grade,
)

CFG = load_config()
F64 = torch.float64


def _occ(obs, rad, valid, start=(0, 0, 0), goal=(0, 0, 1.0), r=0.05):
    n = 1
    s = torch.tensor([start], dtype=F64)
    g = torch.tensor([goal], dtype=F64)
    o = torch.tensor([obs], dtype=F64).reshape(n, -1, 3)
    rr = torch.tensor([rad], dtype=F64).reshape(n, -1)
    v = torch.tensor([valid]).reshape(n, -1)
    return corridor_occupancy(s, g, o, rr, v, r)


def test_grade_none_when_no_obstacles():
    occ = _occ([[0, 0, 0.5]] * 2, [0.1, 0.1], [False, False])
    assert occ.item() == 0.0
    assert occlusion_grade(occ).item() == 0


def test_obstacle_on_axis_full_block():
    occ = _occ([[0, 0, 0.5]], [0.05], [True])
    assert occ.item() == pytest.approx(1.0)
    assert occlusion_grade(occ).item() == 3


def test_obstacle_behind_goal_ignored():
    occ = _occ([[0, 0, 1.5]], [0.2], [True])
    assert occ.item() == 0.0
    occ = _occ([[0, 0, -0.5]], [0.2], [True])
    assert occ.item() == 0.0


def test_partial_overlap_and_sum_clamped():
    # d=0.08, r=0.05, rho=0.05 -> (0.1-0.08)/0.1 = 0.2
    occ = _occ([[0.08, 0, 0.5]], [0.05], [True])
    assert occ.item() == pytest.approx(0.2)
    occ = _occ([[0.08, 0, 0.5]] * 6, [0.05] * 6, [True] * 6)
    assert occ.item() == pytest.approx(1.0)


def test_grade_boundaries():
    occ = torch.tensor([0, 0.1, 0.30, 0.60, 0.61], dtype=F64)
    assert occlusion_grade(occ).tolist() == [0, 1, 2, 2, 3]
    assert occlusion_grade(occ).dtype == torch.long


def test_camera_above_gripper():
    c = torch.tensor([[0, 0, 0.5]], dtype=F64)
    g = torch.tensor([[0, 0, 0.2]], dtype=F64)
    assert camera_above_gripper(c, g).item() == pytest.approx(0.3)


def _viol(dist=0.6, forward=(0, 0, 1.0), speed=0.0, above=0.1, los=False, kin=False,
          half_fov=math.radians(30)):
    cam = torch.zeros(1, 3, dtype=F64)
    fwd = torch.tensor([forward], dtype=F64)
    tgt = torch.tensor([[0, 0, dist]], dtype=F64)
    return observe_violations(
        cam, fwd, tgt,
        torch.tensor([speed], dtype=F64), torch.tensor([above], dtype=F64),
        torch.tensor([los]), torch.tensor([kin]), half_fov, CFG,
    ).item()


def test_observe_distance_boundaries_inclusive():
    assert _viol(dist=CFG.d_min) == 0
    assert _viol(dist=CFG.d_max) == 0
    assert _viol(dist=CFG.d_min - 1e-3) == 1
    assert _viol(dist=1.001) == 2


def test_observe_each_violation_bit():
    assert _viol() == 0
    assert _viol(dist=CFG.d_min - 0.05) == 1
    assert _viol(dist=1.5) == 2
    assert _viol(forward=(1.0, 0, 0)) == 4
    assert _viol(los=True) == 8
    assert _viol(above=0.0) == 16
    assert _viol(kin=True) == 32
    assert _viol(speed=0.05) == 64


def test_batch_shapes():
    N, K = 5, 4
    s, g = torch.zeros(N, 3), torch.tensor([[0, 0, 1.0]]).repeat(N, 1)
    occ = corridor_occupancy(s, g, torch.rand(N, K, 3), torch.rand(N, K) * 0.1,
                             torch.ones(N, K, dtype=torch.bool), 0.05)
    assert occ.shape == (N,)
    assert occlusion_grade(occ).shape == (N,)
    fwd = torch.tensor([[0, 0, 1.0]]).repeat(N, 1)
    v = observe_violations(s, fwd, g, torch.zeros(N), torch.ones(N),
                           torch.zeros(N, dtype=torch.bool),
                           torch.zeros(N, dtype=torch.bool), 0.5, CFG)
    assert v.shape == (N,)
