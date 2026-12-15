"""PPOC (Option-Critic + PPO clip) 네트워크와 손실. 모든 연산은 배치 torch, 장치 무관.

named 모드(K=3): 옵션 actor 는 RSL-RL PPO 로 따로 사전학습 후 고정, π_Ω·β·Q_Ω 만 학습.
pure 모드(K=2|4): 옵션 actor 까지 처음부터 학습.

step(...) 출력 키 (모두 [N], action 만 [N, act_dim]):
  option      long  이번 스텝에 실행할 옵션
  terminated  bool  β(s, prev_option) 표본이 종료를 냈는지 (is_first 인 환경은 False)
  new_choice  bool  옵션을 새로 골랐는지 (is_first | terminated | forced)
  forced      bool  VG 규칙 옵션(forced_option != -1)을 썼는지 → π_Ω 손실에서 제외
  action, logp_action  옵션 정책 가우시안 표본과 그 로그확률(차원 합)
  logp_option π_Ω(option | s) 로그확률 (강제·유지 스텝도 계산)
  value       Q_Ω(s, option)          v_omega  V(s) = Σ softmax(π_Ω)·Q_Ω
  beta        β(s, option)  (러너의 U(s',o) = (1-β)Q + βV 부트스트랩용)

ppoc_loss(batch) 가 요구하는 batch 키 (B = 배치 크기):
  obs [B,obs_dim], next_obs [B,obs_dim], option [B] long, action [B,act_dim],
  logp_action [B], logp_option [B]  (롤아웃 시점 값),
  returns [B]  (러너가 계산한 GAE 리턴 G), new_choice [B] bool, forced [B] bool,
  done [B] bool  (이 스텝 뒤 에피소드 종료 → β 손실에서 제외)
"""
from pathlib import Path

import torch
from torch import nn
from torch.distributions import Categorical, Normal

from hrl_harvest.config import SELECTABLE, Option
from hrl_harvest.naming import find_option_checkpoints


def _mlp(in_dim: int, out_dim: int, hidden) -> nn.Sequential:
    layers, d = [], in_dim
    for h in hidden:
        layers += [nn.Linear(d, h), nn.ELU()]
        d = h
    layers.append(nn.Linear(d, out_dim))
    return nn.Sequential(*layers)


class OptionActor(nn.Module):
    """RSL-RL ActorCritic.actor 와 같은 인덱스의 MLP(Linear 0,2,4,6) + 옵션별 log_std."""

    def __init__(self, obs_dim: int, act_dim: int, hidden=(256, 256, 256)):
        super().__init__()
        self.actor = _mlp(obs_dim, act_dim, hidden)
        self.log_std = nn.Parameter(torch.zeros(act_dim))

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return self.actor(obs)


def _masked_mean(x: torch.Tensor, mask: torch.Tensor) -> torch.Tensor:
    m = mask.to(x.dtype)
    return (x * m).sum() / m.sum().clamp(min=1.0)


def _ppo_clip(logp_new, logp_old, adv, clip):
    ratio = torch.exp(logp_new - logp_old)
    return -torch.min(ratio * adv, ratio.clamp(1.0 - clip, 1.0 + clip) * adv)


class OptionCritic(nn.Module):
    def __init__(self, obs_dim: int, act_dim: int, num_options: int, hidden=(256, 256),
                 option_actors: "list[nn.Module] | None" = None, freeze_options: bool = True):
        super().__init__()
        self.num_options, self.act_dim = num_options, act_dim
        self.pi_head = _mlp(obs_dim, num_options, hidden)
        self.beta_head = _mlp(obs_dim, num_options, hidden)
        self.q_head = _mlp(obs_dim, num_options, hidden)
        if option_actors is None:
            option_actors = [OptionActor(obs_dim, act_dim) for _ in range(num_options)]
            freeze_options = False
        elif len(option_actors) != num_options:
            raise ValueError(f"option_actors {len(option_actors)}개 != num_options {num_options}")
        self.option_actors = nn.ModuleList(option_actors)
        if freeze_options:
            for p in self.option_actors.parameters():
                p.requires_grad_(False)
        self.options_trainable = any(p.requires_grad for p in self.option_actors.parameters())

    # ---- 헤드 ----
    def pi_omega(self, obs):
        return self.pi_head(obs)

    def beta(self, obs):
        return torch.sigmoid(self.beta_head(obs))

    def q_omega(self, obs):
        return self.q_head(obs)

    def act(self, obs, option):
        """(mean [N,act_dim], log_std [N,act_dim]) — log_std 는 옵션별이라 환경마다 다르다."""
        means = torch.stack([a(obs) for a in self.option_actors])  # [K,N,A]
        zeros = torch.zeros(self.act_dim, device=obs.device)
        log_stds = torch.stack([getattr(a, "log_std", zeros) for a in self.option_actors])  # [K,A]
        idx = torch.arange(obs.shape[0], device=obs.device)
        return means[option, idx], log_stds[option]

    @staticmethod
    def _v(logits, q):
        return (torch.softmax(logits, -1) * q).sum(-1)

    # ---- 롤아웃 ----
    @torch.no_grad()
    def step(self, obs, prev_option, is_first, forced_option=None) -> dict:
        n = obs.shape[0]
        logits, beta, q = self.pi_omega(obs), self.beta(obs), self.q_omega(obs)
        prev = prev_option.clamp(0, self.num_options - 1).unsqueeze(-1)
        term = torch.bernoulli(beta.gather(-1, prev).squeeze(-1)).bool() & ~is_first
        if forced_option is None:
            forced_option = torch.full((n,), -1, dtype=torch.long, device=obs.device)
        forced = forced_option != -1
        new_choice = is_first | term | forced
        dist = Categorical(logits=logits)
        option = torch.where(new_choice, dist.sample(), prev_option)
        option = torch.where(forced, forced_option, option)
        mean, log_std = self.act(obs, option)
        pd = Normal(mean, log_std.exp())
        action = pd.sample()
        o = option.unsqueeze(-1)
        return {
            "option": option, "terminated": term, "new_choice": new_choice, "forced": forced,
            "action": action, "logp_action": pd.log_prob(action).sum(-1),
            "logp_option": dist.log_prob(option), "value": q.gather(-1, o).squeeze(-1),
            "v_omega": self._v(logits, q), "beta": beta.gather(-1, o).squeeze(-1),
        }

    # ---- 손실 ----
    def ppoc_loss(self, batch: dict, clip=0.2, xi=0.01, ent_omega=0.01, ent_action=0.0) -> dict:
        obs, nobs, o = batch["obs"], batch["next_obs"], batch["option"].unsqueeze(-1)
        logits, q = self.pi_omega(obs), self.q_omega(obs)
        q_so = q.gather(-1, o).squeeze(-1)
        G = batch["returns"]

        critic = ((q_so - G) ** 2).mean()

        dist = Categorical(logits=logits)
        adv_omega = (q_so - self._v(logits, q)).detach()
        pi_mask = batch["new_choice"] & ~batch["forced"]
        pg = _ppo_clip(dist.log_prob(o.squeeze(-1)), batch["logp_option"], adv_omega, clip)
        entropy_omega = dist.entropy().mean()
        pi_omega = _masked_mean(pg, pi_mask) - ent_omega * entropy_omega

        nq = self.q_omega(nobs)
        b_next = self.beta(nobs).gather(-1, o).squeeze(-1)
        adv_beta = (nq.gather(-1, o).squeeze(-1) - self._v(self.pi_omega(nobs), nq) + xi).detach()
        beta = _masked_mean(b_next * adv_beta, ~batch["done"])

        if self.options_trainable:
            mean, log_std = self.act(obs, o.squeeze(-1))
            pd = Normal(mean, log_std.exp())
            adv_a = (G - q_so).detach()
            a_loss = _ppo_clip(pd.log_prob(batch["action"]).sum(-1), batch["logp_action"], adv_a, clip)
            action = a_loss.mean() - ent_action * pd.entropy().sum(-1).mean()
        else:
            action = torch.zeros((), device=obs.device)

        return {"total": critic + pi_omega + beta + action, "pi_omega": pi_omega, "beta": beta,
                "critic": critic, "action": action, "entropy_omega": entropy_omega.detach()}


# ---- named 모드 체크포인트 로딩 ----
def load_option_actor(shared_dir: Path, option: Option, obs_dim: int, act_dim: int) -> OptionActor:
    option = Option(option)
    found = find_option_checkpoints(Path(shared_dir), [option])
    if option not in found:
        raise FileNotFoundError(f"missing option checkpoints: {[option.value]}")
    sd = torch.load(found[option], map_location="cpu")["model_state_dict"]
    actor = OptionActor(obs_dim, act_dim)
    actor.actor.load_state_dict({k[len("actor."):]: v for k, v in sd.items() if k.startswith("actor.")})
    with torch.no_grad():
        if "log_std" in sd:
            actor.log_std.copy_(sd["log_std"].expand(act_dim))
        elif "std" in sd:
            actor.log_std.copy_(torch.log(sd["std"]).expand(act_dim))
    return actor


def load_named_option_actors(shared_dir: Path, obs_dim: int, act_dim: int) -> list:
    found = find_option_checkpoints(Path(shared_dir), SELECTABLE)
    missing = [o.value for o in SELECTABLE if o not in found]
    if missing:
        raise FileNotFoundError(f"missing option checkpoints: {missing}")
    return [load_option_actor(shared_dir, o, obs_dim, act_dim) for o in SELECTABLE]
