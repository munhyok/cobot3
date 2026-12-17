"""integration_rl.rl_policy (numpy .npz 추론) 테스트. 패키지에 들어 있는 실제 모델 파일을 읽는다."""
from pathlib import Path

import numpy as np
import pytest

from integration_rl.rl_policy import NpzPolicy

MODEL = Path(__file__).resolve().parents[1] / "models" / "pc2_v4_oc_seed7.npz"


@pytest.fixture(scope="module")
def pol():
    return NpzPolicy(MODEL)


def test_meta(pol):
    m = pol.meta
    assert pol.kind == "oc" and pol.num_options == 3
    assert m["obs_dim"] == 40 and m["act_dim"] == 5 and m["activation"] == "elu"
    assert m["option_names"] == ["observe", "push", "approach"]
    assert m["action"]["pos_scale_m"] == pytest.approx(0.01)
    assert m["action"]["yaw_scale_rad"] == pytest.approx(0.05)
    assert m["source"] == "pc2_v4_oc_seed7.pt"


def test_shapes_and_finite(pol):
    x = np.random.default_rng(0).standard_normal(40).astype(np.float32) * 0.1
    a = pol.action(x, 2)
    assert a.shape == (5,) and np.isfinite(a).all()
    assert pol.option_logits(x).shape == (3,)
    assert pol.choose_option(x) in (0, 1, 2)
