"""Task 9/10: Option pretraining (observe|push|approach|retract) on HarvestEnv with GPU PPO.

Saves checkpoints in RSL-RL compatible format (`model_state_dict` with `actor.*` and `log_std`)
so `hrl_harvest.ppoc.load_option_actor()` loads them directly without tensordict.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
import time

RL_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RL_ROOT))
sys.path.insert(0, str(RL_ROOT / "deps"))


def main() -> None:
    parser = argparse.ArgumentParser(description="Pretrain single HRL option on HarvestEnv")
    parser.add_argument("--option", required=True, choices=("observe", "push", "approach", "retract"))
    parser.add_argument("--pc", type=int, required=True, choices=(1, 2))
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--num_envs", type=int, default=256)
    parser.add_argument("--max_iterations", type=int, default=300)
    parser.add_argument("--n_steps", type=int, default=32)
    parser.add_argument("--lr", type=float, default=3e-4)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--resume", action="store_true", help="Resume from saved checkpoint if interrupted")
    args = parser.parse_args()

    from isaaclab.app import AppLauncher

    simulation_app = AppLauncher({"headless": args.headless}).app

    import torch
    import torch.nn as nn
    from torch.distributions import Normal
    from torch.utils.tensorboard import SummaryWriter

    from envs.harvest_env import (
        HarvestApproachEnvCfg,
        HarvestEnv,
        HarvestObserveEnvCfg,
        HarvestPushEnvCfg,
        HarvestRetractEnvCfg,
    )
    from hrl_harvest.naming import export_checkpoint, run_name
    from hrl_harvest.ppoc import OptionActor, _mlp

    cfg_map = {
        "observe": HarvestObserveEnvCfg,
        "push": HarvestPushEnvCfg,
        "approach": HarvestApproachEnvCfg,
        "retract": HarvestRetractEnvCfg,
    }
    torch.manual_seed(args.seed)
    cfg = cfg_map[args.option](num_envs=args.num_envs)
    cfg.seed = args.seed
    env = HarvestEnv(cfg)
    device = env.device

    rname = run_name(args.pc, args.option, args.seed)
    log_dir = RL_ROOT / "logs" / rname
    ckpt_dir = RL_ROOT / "checkpoints"
    log_dir.mkdir(parents=True, exist_ok=True)
    ckpt_dir.mkdir(parents=True, exist_ok=True)
    ckpt_path = ckpt_dir / f"{rname}.pt"
    resume_path = ckpt_dir / f"{rname}_resume.pt"
    writer = SummaryWriter(str(log_dir))

    actor = OptionActor(cfg.observation_space, cfg.action_space, hidden=(256, 256, 256)).to(device)
    critic = _mlp(cfg.observation_space, 1, (256, 256, 256)).to(device)
    optimizer = torch.optim.Adam(list(actor.parameters()) + list(critic.parameters()), lr=args.lr, eps=1e-5)

    start_it = 1
    best_rew = -1e9
    total_steps = 0
    if args.resume:
        src = resume_path if resume_path.is_file() else ckpt_path
        if not src.is_file():
            raise FileNotFoundError(f"재개할 체크포인트가 없습니다: {src}")
        data = torch.load(str(src), map_location=device, weights_only=False)
        actor.load_state_dict(data["model_state_dict"])
        if "critic_state_dict" in data:
            critic.load_state_dict(data["critic_state_dict"])
        if "optimizer_state_dict" in data:
            optimizer.load_state_dict(data["optimizer_state_dict"])
        best_rew = float(data.get("best_rew", best_rew))
        total_steps = int(data.get("total_steps", 0))
        start_it = int(data.get("iteration", 0)) + 1
        print(f"[RESUME] Loaded {src} (start_it={start_it}, best_rew={best_rew:+.4f})", flush=True)

    n_envs = args.num_envs
    n_steps = args.n_steps
    batch_size = n_envs * n_steps
    minibatch_size = min(2048, max(256, batch_size // 4))
    gamma, gae_lambda, clip_coef, ent_coef, vf_coef = 0.99, 0.95, 0.2, 0.005, 0.5

    obs_buf = torch.zeros((n_steps, n_envs, cfg.observation_space), device=device)
    act_buf = torch.zeros((n_steps, n_envs, cfg.action_space), device=device)
    logp_buf = torch.zeros((n_steps, n_envs), device=device)
    rew_buf = torch.zeros((n_steps, n_envs), device=device)
    done_buf = torch.zeros((n_steps, n_envs), device=device)
    val_buf = torch.zeros((n_steps, n_envs), device=device)

    obs = env.reset()[0]["policy"]
    t0 = time.perf_counter()
    last_it = start_it - 1

    def _save_ckpt(path: Path, iteration: int = 0) -> None:
        sd = {f"actor.{k}": v.detach().cpu() for k, v in actor.actor.state_dict().items()}
        sd["log_std"] = actor.log_std.detach().cpu()
        torch.save(
            {
                "model_state_dict": sd,
                "critic_state_dict": {k: v.detach().cpu() for k, v in critic.state_dict().items()},
                "optimizer_state_dict": optimizer.state_dict(),
                "best_rew": best_rew,
                "total_steps": total_steps,
                "iteration": iteration,
                "option": args.option,
                "pc": args.pc,
                "seed": args.seed,
            },
            str(path),
        )

    try:
        for it in range(start_it, args.max_iterations + 1):
            for step in range(n_steps):
                with torch.no_grad():
                    mean = actor(obs)
                    std = torch.clamp(actor.log_std, -3.0, 0.5).exp()
                    pd = Normal(mean, std)
                    action = pd.sample()
                    logp = pd.log_prob(action).sum(dim=-1)
                    val = critic(obs).squeeze(-1)

                next_obs_dict, reward, terminated, truncated, _ = env.step(action)
                done = terminated | truncated

                obs_buf[step] = obs
                act_buf[step] = action
                logp_buf[step] = logp
                rew_buf[step] = reward
                done_buf[step] = done.float()
                val_buf[step] = val

                obs = torch.nan_to_num(next_obs_dict["policy"], nan=0.0, posinf=10.0, neginf=-10.0)
                total_steps += n_envs

            with torch.no_grad():
                next_val = critic(obs).squeeze(-1)
                advantages = torch.zeros_like(rew_buf)
                last_gae = 0.0
                for t in reversed(range(n_steps)):
                    next_nt = 1.0 - done_buf[t]
                    nv = next_val if t == n_steps - 1 else val_buf[t + 1]
                    delta = rew_buf[t] + gamma * nv * next_nt - val_buf[t]
                    last_gae = delta + gamma * gae_lambda * next_nt * last_gae
                    advantages[t] = last_gae
                returns = advantages + val_buf

            b_obs = obs_buf.reshape(-1, cfg.observation_space)
            b_act = act_buf.reshape(-1, cfg.action_space)
            b_logp = logp_buf.reshape(-1)
            b_adv = (advantages.reshape(-1) - advantages.mean()) / (advantages.std() + 1e-8)
            b_ret = returns.reshape(-1)

            idx = torch.randperm(batch_size, device=device)
            for _ in range(5):
                for s in range(0, batch_size, minibatch_size):
                    mb = idx[s : s + minibatch_size]
                    mean = actor(b_obs[mb])
                    std = torch.clamp(actor.log_std, -3.0, 0.5).exp()
                    pd = Normal(mean, std)
                    new_logp = pd.log_prob(b_act[mb]).sum(dim=-1)
                    new_val = critic(b_obs[mb]).squeeze(-1)
                    ratio = torch.exp(new_logp - b_logp[mb])
                    pg_loss = -torch.min(ratio * b_adv[mb], ratio.clamp(1.0 - clip_coef, 1.0 + clip_coef) * b_adv[mb]).mean()
                    v_loss = 0.5 * ((new_val - b_ret[mb]) ** 2).mean()
                    loss = pg_loss + vf_coef * v_loss - ent_coef * pd.entropy().sum(dim=-1).mean()
                    optimizer.zero_grad()
                    loss.backward()
                    nn.utils.clip_grad_norm_(list(actor.parameters()) + list(critic.parameters()), 1.0)
                    optimizer.step()

            elapsed = time.perf_counter() - t0
            fps = total_steps / max(elapsed, 1e-6)
            mean_rew = float(rew_buf.mean().item())
            writer.add_scalar("train/mean_step_reward", mean_rew, total_steps)
            writer.add_scalar("train/fps", fps, total_steps)

            if it == 1 or it % 10 == 0 or it == args.max_iterations:
                print(f"[{rname} it={it:03d}/{args.max_iterations}] steps={total_steps:,} fps={fps:,.0f} rew={mean_rew:+.4f}", flush=True)

            last_it = it
            if mean_rew >= best_rew:
                best_rew = mean_rew
                _save_ckpt(ckpt_path, iteration=it)
            if it % 10 == 0 or it == args.max_iterations:
                _save_ckpt(resume_path, iteration=it)
    finally:
        if last_it >= start_it:
            _save_ckpt(resume_path, iteration=last_it)

    shared_dir = os.environ.get("RL_SHARED_DIR")
    if shared_dir:
        dst = export_checkpoint(ckpt_path, Path(shared_dir), rname)
        print(f"[EXPORT] {dst}", flush=True)

    print(f"[DONE] Saved {ckpt_path} (best_rew={best_rew:+.4f})", flush=True)
    writer.close()
    env.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
