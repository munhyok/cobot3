import pytest
import torch
from torch import nn

from hrl_harvest.config import SELECTABLE
from hrl_harvest.ppoc import (
    OptionActor,
    OptionCritic,
    load_named_option_actors,
    load_option_actor,
)

N, OBS, ACT = 8, 40, 5


def _batch(model, n=N, k=3):
    torch.manual_seed(0)
    obs = torch.randn(n, OBS)
    out = model.step(obs, torch.zeros(n, dtype=torch.long), torch.ones(n, dtype=torch.bool), None)
    return {
        "obs": obs,
        "next_obs": torch.randn(n, OBS),
        "option": out["option"],
        "action": out["action"],
        "logp_action": out["logp_action"],
        "logp_option": out["logp_option"],
        "returns": torch.randn(n),
        "new_choice": out["new_choice"],
        "forced": out["forced"],
        "done": torch.zeros(n, dtype=torch.bool),
    }


def _actor_grads(model):
    return [p.grad for a in model.option_actors for p in a.parameters()]


def test_shapes():
    m = OptionCritic(OBS, ACT, 3)
    obs = torch.randn(N, OBS)
    assert m.pi_omega(obs).shape == (N, 3)
    b = m.beta(obs)
    assert b.shape == (N, 3) and (b >= 0).all() and (b <= 1).all()
    assert m.q_omega(obs).shape == (N, 3)
    mean, log_std = m.act(obs, torch.randint(0, 3, (N,)))
    assert mean.shape == (N, ACT)
    assert log_std.shape[-1] == ACT
    out = m.step(obs, torch.zeros(N, dtype=torch.long), torch.ones(N, dtype=torch.bool), None)
    for k in ("option", "terminated", "action", "logp_action", "logp_option", "value", "forced", "new_choice"):
        assert k in out
    assert out["action"].shape == (N, ACT)
    assert out["option"].shape == (N,) and out["option"].dtype == torch.long
    for k in ("logp_action", "logp_option", "value"):
        assert out[k].shape == (N,)


def test_frozen_options_get_no_grad():
    actors = [OptionActor(OBS, ACT) for _ in range(3)]
    m = OptionCritic(OBS, ACT, 3, option_actors=actors, freeze_options=True)
    loss = m.ppoc_loss(_batch(m))
    loss["total"].backward()
    assert all(g is None for g in _actor_grads(m))
    assert all(p.grad is not None for p in m.pi_head.parameters())
    assert all(p.grad is not None for p in m.beta_head.parameters())
    assert all(p.grad is not None for p in m.q_head.parameters())
    for k in ("total", "pi_omega", "beta", "critic", "action"):
        assert k in loss


@pytest.mark.parametrize("k", [2, 4])
def test_pure_mode_trains_options(k):
    m = OptionCritic(OBS, ACT, k)
    m.ppoc_loss(_batch(m, k=k))["total"].backward()
    grads = _actor_grads(m)
    assert any(g is not None and g.abs().sum() > 0 for g in grads)


def test_forced_option_respected():
    m = OptionCritic(OBS, ACT, 3)
    forced = torch.full((N,), -1, dtype=torch.long)
    forced[0] = 1
    for _ in range(10):
        out = m.step(torch.randn(N, OBS), torch.zeros(N, dtype=torch.long),
                     torch.zeros(N, dtype=torch.bool), forced)
        assert out["option"][0].item() == 1
        assert out["forced"][0].item() and not out["forced"][1:].any()


def test_keep_option_until_termination():
    m = OptionCritic(OBS, ACT, 3)
    with torch.no_grad():
        m.beta_head[-1].bias.fill_(-1e4)
    prev = torch.randint(0, 3, (N,))
    for _ in range(10):
        out = m.step(torch.randn(N, OBS), prev, torch.zeros(N, dtype=torch.bool), None)
        assert torch.equal(out["option"], prev)
        assert not out["terminated"].any() and not out["new_choice"].any()


def test_named_mode_missing_option_ckpt_raises(tmp_path):
    with pytest.raises(FileNotFoundError) as e:
        load_named_option_actors(tmp_path, OBS, ACT)
    msg = str(e.value)
    for name in ("observe", "push", "approach"):
        assert name in msg


def _fake_rsl_ckpt(path, std=None):
    seq = OptionActor(OBS, ACT).actor
    for p in seq.parameters():
        nn.init.normal_(p)
    sd = {f"actor.{k}": v.clone() for k, v in seq.state_dict().items()}
    sd["critic.0.weight"] = torch.randn(4, OBS)
    if std is not None:
        sd["std"] = std
    torch.save({"model_state_dict": sd, "iter": 10}, path)
    return seq.state_dict()


def test_load_option_actor_matches_saved_weights(tmp_path):
    std = torch.full((ACT,), 0.5)
    saved = _fake_rsl_ckpt(tmp_path / "pc1_push_seed0.pt", std=std)
    actor = load_option_actor(tmp_path, SELECTABLE[1], OBS, ACT)
    for k, v in actor.actor.state_dict().items():
        assert torch.equal(v, saved[k])
    assert torch.allclose(actor.log_std, torch.log(std))


def test_load_named_option_actors_order_and_partial_missing(tmp_path):
    saved = {o: _fake_rsl_ckpt(tmp_path / f"pc2_{o.value}_seed1.pt") for o in SELECTABLE}
    actors = load_named_option_actors(tmp_path, OBS, ACT)
    assert len(actors) == 3
    for a, o in zip(actors, SELECTABLE):
        assert torch.equal(a.actor[0].weight, saved[o]["0.weight"])
        assert torch.equal(a.log_std, torch.zeros(ACT))
    (tmp_path / "pc2_push_seed1.pt").unlink()
    with pytest.raises(FileNotFoundError, match="push"):
        load_named_option_actors(tmp_path, OBS, ACT)
