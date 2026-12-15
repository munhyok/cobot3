"""PC2 Isaac Lab GPU PPO training script for O1 (Push-Aside) and O3 (Safe Retract)."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time

RL_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(RL_ROOT))


def main() -> None:
    parser = argparse.ArgumentParser(description="PC2 M0609 O1/O3 GPU PPO Trainer")
    parser.add_argument("--task", default="o1_push", choices=("o1_push", "o3_retract"))
    parser.add_argument("--num_envs", type=int, default=256)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--max_iterations", type=int, default=200)
    parser.add_argument("--n_steps", type=int, default=64)
    parser.add_argument("--lr", type=float, default=3e-4)
    parser.add_argument("--run_name", type=str, default=None)
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()

    from isaaclab.app import AppLauncher

    app_launcher = AppLauncher({"headless": args.headless})
    simulation_app = app_launcher.app

    import torch
    import torch.nn as nn
    from torch.utils.tensorboard import SummaryWriter

    from agents.ppo_agent import PPOActorCritic
    from envs.m0609_pc2_env import M0609PC2Env, M0609PC2EnvCfg

    torch.manual_seed(args.seed)
    cfg = M0609PC2EnvCfg()
    cfg.task_mode = args.task
    cfg.scene.num_envs = args.num_envs
    cfg.seed = args.seed

    env = M0609PC2Env(cfg=cfg)
    device = env.device

    run_name = args.run_name or f"pc2_{args.task}_s{args.seed}"
    log_dir = RL_ROOT / "logs" / run_name
    ckpt_dir = RL_ROOT / "checkpoints" / run_name
    log_dir.mkdir(parents=True, exist_ok=True)
    ckpt_dir.mkdir(parents=True, exist_ok=True)
    writer = SummaryWriter(str(log_dir))

    policy = PPOActorCritic(obs_dim=cfg.observation_space, act_dim=cfg.action_space).to(device)
    optimizer = torch.optim.Adam(policy.parameters(), lr=args.lr, eps=1e-5)

    n_envs = args.num_envs
    n_steps = args.n_steps
    batch_size = n_envs * n_steps
    minibatch_size = min(2048, batch_size // 4)
    gamma, gae_lambda, clip_coef, ent_coef, vf_coef = 0.99, 0.95, 0.2, 0.005, 0.5

    obs_buf = torch.zeros((n_steps, n_envs, cfg.observation_space), device=device)
    act_buf = torch.zeros((n_steps, n_envs, cfg.action_space), device=device)
    logp_buf = torch.zeros((n_steps, n_envs), device=device)
    rew_buf = torch.zeros((n_steps, n_envs), device=device)
    done_buf = torch.zeros((n_steps, n_envs), device=device)
    val_buf = torch.zeros((n_steps, n_envs), device=device)

    obs_dict, _ = env.reset()
    obs = obs_dict["policy"]
    best_sr = -1.0
    total_steps = 0
    t0 = time.perf_counter()

    for it in range(1, args.max_iterations + 1):
        succ_count = 0
        cam_viol_count = 0
        done_count = 0

        for step in range(n_steps):
            policy.obs_norm.update(obs)
            with torch.no_grad():
                action, logp, val = policy.act(obs)
            next_obs_dict, reward, terminated, truncated, _ = env.step(action)
            done = terminated | truncated

            obs_buf[step] = obs
            act_buf[step] = action
            logp_buf[step] = logp
            rew_buf[step] = reward
            done_buf[step] = done.float()
            val_buf[step] = val

            if done.any():
                done_count += int(done.sum().item())
                succ_count += int((env.last_ep_success & done).sum().item())
                cam_viol_count += int((env.last_ep_cam_viol & done).sum().item())

            obs = next_obs_dict["policy"]
            total_steps += n_envs

        with torch.no_grad():
            next_val = policy.get_value(obs)
            advantages = torch.zeros_like(rew_buf)
            last_gae = 0.0
            for t in reversed(range(n_steps)):
                next_nonterminal = 1.0 - done_buf[t]
                next_values = next_val if t == n_steps - 1 else val_buf[t + 1]
                delta = rew_buf[t] + gamma * next_values * next_nonterminal - val_buf[t]
                last_gae = delta + gamma * gae_lambda * next_nonterminal * last_gae
                advantages[t] = last_gae
            returns = advantages + val_buf

        b_obs = obs_buf.reshape(-1, cfg.observation_space)
        b_act = act_buf.reshape(-1, cfg.action_space)
        b_logp = logp_buf.reshape(-1)
        b_adv = advantages.reshape(-1)
        b_ret = returns.reshape(-1)
        b_adv = (b_adv - b_adv.mean()) / (b_adv.std() + 1e-8)

        idx = torch.randperm(batch_size, device=device)
        for _epoch in range(5):
            for start in range(0, batch_size, minibatch_size):
                mb = idx[start : start + minibatch_size]
                new_logp, entropy, new_val = policy.evaluate_actions(b_obs[mb], b_act[mb])
                ratio = torch.exp(new_logp - b_logp[mb])
                pg_loss1 = -b_adv[mb] * ratio
                pg_loss2 = -b_adv[mb] * torch.clamp(ratio, 1.0 - clip_coef, 1.0 + clip_coef)
                pg_loss = torch.max(pg_loss1, pg_loss2).mean()
                v_loss = 0.5 * ((new_val - b_ret[mb]) ** 2).mean()
                loss = pg_loss + vf_coef * v_loss - ent_coef * entropy.mean()

                optimizer.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(policy.parameters(), 1.0)
                optimizer.step()

        elapsed = time.perf_counter() - t0
        fps = total_steps / max(elapsed, 1e-6)
        mean_rew = float(rew_buf.mean().item())
        sr = (100.0 * succ_count / max(done_count, 1)) if done_count > 0 else 0.0
        cam_rate = (100.0 * cam_viol_count / max(done_count, 1)) if done_count > 0 else 0.0

        writer.add_scalar("train/mean_step_reward", mean_rew, total_steps)
        writer.add_scalar("train/success_rate_pct", sr, total_steps)
        writer.add_scalar("train/cam_violation_pct", cam_rate, total_steps)
        writer.add_scalar("train/fps", fps, total_steps)

        if it % 5 == 0 or it == 1:
            print(
                f"[{run_name} it={it:03d}/{args.max_iterations}] steps={total_steps:,} fps={fps:,.0f} "
                f"rew={mean_rew:+.3f} succ={sr:.1f}% cam_viol={cam_rate:.1f}%",
                flush=True,
            )

        if sr >= best_sr and done_count > 0:
            best_sr = sr
            torch.save({"model": policy.state_dict(), "task": args.task, "seed": args.seed}, str(ckpt_dir / "best.pt"))

    torch.save({"model": policy.state_dict(), "task": args.task, "seed": args.seed}, str(ckpt_dir / "last.pt"))
    print(f"[DONE] Saved checkpoints to {ckpt_dir} (best_sr={best_sr:.1f}%)", flush=True)
    writer.close()
    env.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
