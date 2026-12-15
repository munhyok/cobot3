import torch

from hrl_harvest.config import Option, load_config
from hrl_harvest.vg import SKIP, SuccessEma, rule_option, vg_episode_count


def test_vg_decreases_with_epoch():
    a = vg_episode_count(0, 0.0, 100)
    b = vg_episode_count(50, 0.0, 100)
    c = vg_episode_count(200, 0.0, 100)
    assert a > b > c


def test_vg_decreases_with_success():
    assert vg_episode_count(50, 0.0, 100) > vg_episode_count(50, 0.5, 100) > vg_episode_count(50, 1.0, 100)


def test_vg_bounds():
    for e in (0, 10, 50, 500):
        for s in (0.0, 0.3, 1.0):
            v = vg_episode_count(e, s, 64)
            assert isinstance(v, int) and 0 <= v <= 64


def test_ema_blends_from_zero():
    ema = SuccessEma(alpha=0.1)
    assert abs(ema.update(1.0) - 0.1) < 1e-9
    assert abs(ema.update(1.0) - 0.19) < 1e-9


def test_config_vg_defaults():
    c = load_config()
    assert (c.vg_a_max, c.vg_a_min, c.vg_k, c.vg_tau0, c.vg_lam, c.vg_ema_alpha) == (0.9, 0.1, 0.1, 50, 2.0, 0.1)


def _rule(kin, grade, stale):
    return rule_option(torch.tensor(kin), torch.tensor(grade), torch.tensor(stale))


def test_rule_kinematic_fail_skips():
    assert _rule([False], [3], [True]) == [SKIP]


def test_rule_stale_goes_observe():
    assert _rule([True], [3], [True]) == [Option.OBSERVE]


def test_rule_heavy_goes_push():
    assert _rule([True, True], [2, 3], [False, False]) == [Option.PUSH, Option.PUSH]


def test_rule_no_occlusion_goes_approach():
    assert _rule([True], [0], [False]) == [Option.APPROACH]


def test_rule_light_goes_approach():
    assert _rule([True], [1], [False]) == [Option.APPROACH]
