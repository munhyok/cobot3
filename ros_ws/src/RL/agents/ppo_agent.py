"""Pure-PyTorch GPU PPO Actor-Critic with running observation normalization."""

from __future__ import annotations

from typing import Tuple

import torch
import torch.nn as nn
from torch.distributions import Normal


class RunningNorm(nn.Module):
    """GPU-based Welford running mean/std normalizer saved inside .pt checkpoints."""

    def __init__(self, obs_dim: int, clip_obs: float = 10.0) -> None:
        super().__init__()
        self.clip_obs = clip_obs
        self.register_buffer("mean", torch.zeros(obs_dim, dtype=torch.float32))
        self.register_buffer("var", torch.ones(obs_dim, dtype=torch.float32))
        self.register_buffer("count", torch.tensor(1e-4, dtype=torch.float32))

    @torch.no_grad()
    def update(self, x: torch.Tensor) -> None:
        batch_mean = x.mean(dim=0)
        batch_var = x.var(dim=0, unbiased=False)
        batch_count = float(x.shape[0])

        delta = batch_mean - self.mean
        tot_count = self.count + batch_count
        new_mean = self.mean + delta * (batch_count / tot_count)
        m_a = self.var * self.count
        m_b = batch_var * batch_count
        m2 = m_a + m_b + (delta ** 2) * (self.count * batch_count / tot_count)
        self.mean.copy_(new_mean)
        self.var.copy_(torch.clamp(m2 / tot_count, min=1e-6))
        self.count.copy_(tot_count)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        normed = (x - self.mean) / torch.sqrt(self.var + 1e-6)
        return torch.clamp(normed, -self.clip_obs, self.clip_obs)


def _mlp(in_dim: int, hidden: Tuple[int, ...], out_dim: int) -> nn.Sequential:
    layers = []
    d = in_dim
    for h in hidden:
        layers.extend([nn.Linear(d, h), nn.ELU()])
        d = h
    layers.append(nn.Linear(d, out_dim))
    return nn.Sequential(*layers)


class PPOActorCritic(nn.Module):
    """Gaussian Actor + Value Critic with embedded RunningNorm."""

    def __init__(self, obs_dim: int = 36, act_dim: int = 4, hidden: Tuple[int, ...] = (256, 256, 128)) -> None:
        super().__init__()
        self.obs_norm = RunningNorm(obs_dim)
        self.actor_mean = _mlp(obs_dim, hidden, act_dim)
        self.critic = _mlp(obs_dim, hidden, 1)
        self.log_std = nn.Parameter(torch.full((act_dim,), -0.5))

    def get_value(self, obs: torch.Tensor) -> torch.Tensor:
        return self.critic(self.obs_norm(obs)).squeeze(-1)

    def act(self, obs: torch.Tensor, deterministic: bool = False) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        x = self.obs_norm(obs)
        mean = torch.tanh(self.actor_mean(x))
        std = torch.exp(torch.clamp(self.log_std, -3.0, 0.5))
        dist = Normal(mean, std)
        action = mean if deterministic else dist.sample()
        log_prob = dist.log_prob(action).sum(dim=-1)
        value = self.critic(x).squeeze(-1)
        return action, log_prob, value

    def evaluate_actions(self, obs: torch.Tensor, actions: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        x = self.obs_norm(obs)
        mean = torch.tanh(self.actor_mean(x))
        std = torch.exp(torch.clamp(self.log_std, -3.0, 0.5))
        dist = Normal(mean, std)
        log_prob = dist.log_prob(actions).sum(dim=-1)
        entropy = dist.entropy().sum(dim=-1)
        value = self.critic(x).squeeze(-1)
        return log_prob, entropy, value
