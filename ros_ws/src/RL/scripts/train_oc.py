"""Task 10: High-level Option-Critic (PPOC) runner in named or pure mode on HarvestOCEnvCfg."""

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
    parser = argparse.ArgumentParser(description="Train Option-Critic (named or pure) on HarvestEnv")
    parser.add_argument("--mode", default="named", choices=("named", "pure"))
    parser.add_argument("--num_options", type=int, default=3)
    parser.add_argument("--pc", type=int, required=True, choices=(1, 2))
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--num_envs", type=int, default=128)
    parser.add_argument("--max_iterations", type=int, default=300)
    parser.add_argument("--n_steps", type=int, default=32)
    parser.add_argument("--lr", type=float, default=3e-4)
    parser.add_argument("--xi", type=float, default=0.01)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--resume", action="store_true", help="Resume from saved checkpoint if interrupted")
    args = parser.parse_args()

    from isaaclab.app import AppLauncher

    simulation_app = AppLauncher({"headless": args.headless}).app

    import torch
    import torch.nn as nn
    from torch.utils.tensorboard import SummaryWriter

    from envs.harvest_env import HarvestEnv, HarvestOCEnvCfg
    from hrl_harvest.config import load_config
    from hrl_harvest.naming import export_checkpoint, run_name
    from hrl_harvest.ppoc import OptionCritic, load_named_option_actors
    from hrl_harvest.vg import vg_ratio

    torch.manual_seed(args.seed)
    hrl_cfg = load_config()
    is_named = args.mode == "named"
    num_options = 3 if is_named else int(args.num_options)
    if not is_named and num_options not in (2, 4):
        raise ValueError("pure mode requires --num_options 2 or 4")

    cfg = HarvestOCEnvCfg(num_envs=args.num_envs, auto_retract=is_named)
    cfg.seed = args.seed
    env = HarvestEnv(cfg)
    device = env.device

    option_actors = None
    if is_named:
        shared_dir = Path(os.environ.get("RL_SHARED_DIR", str(RL_ROOT / "checkpoints")))
        option_actors = load_named_option_actors(shared_dir, cfg.observation_space, cfg.action_space)

    oc = OptionCritic(
        obs_dim=cfg.observation_space,
        act_dim=cfg.action_space,
        num_options=num_options,
        option_actors=option_actors,
        freeze_options=is_named,
    ).to(device)
    optimizer = torch.optim.Adam([p for p in oc.parameters() if p.requires_grad], lr=args.lr, eps=1e-5)

    oc_tag = "oc_named" if is_named else f"oc_pure{num_options}"
    rname = run_name(args.pc, oc_tag, args.seed)
    log_dir = RL_ROOT / "logs" / rname
    ckpt_dir = RL_ROOT / "checkpoints"
    log_dir.mkdir(parents=True, exist_ok=True)
    ckpt_dir.mkdir(parents=True, exist_ok=True)
    ckpt_path = ckpt_dir / f"{rname}.pt"
    resume_path = ckpt_dir / f"{rname}_resume.pt"
    writer = SummaryWriter(str(log_dir))

    start_it = 1
    ema_sr = 0.0
    total_steps = 0
    if args.resume:
        src = resume_path if resume_path.is_file() else ckpt_path
        if not src.is_file():
            raise FileNotFoundError(f"재개할 체크포인트가 없습니다: {src}")
        data = torch.load(str(src), map_location=device, weights_only=False)
        oc.load_state_dict(data["model_state_dict"])
        if "optimizer_state_dict" in data:
            optimizer.load_state_dict(data["optimizer_state_dict"])
        ema_sr = float(data.get("ema_sr", 0.0))
        total_steps = int(data.get("total_steps", 0))
        start_it = int(data.get("iteration", 0)) + 1
        print(f"[RESUME] Loaded {src} (start_it={start_it}, ema_sr={ema_sr:.3f})", flush=True)

    n_envs, n_steps = args.num_envs, args.n_steps
    obs_buf = torch.zeros((n_steps, n_envs, cfg.observation_space), device=device)
    nobs_buf = torch.zeros((n_steps, n_envs, cfg.observation_space), device=device)
    act_buf = torch.zeros((n_steps, n_envs, cfg.action_space), device=device)
    opt_buf = torch.zeros((n_steps, n_envs), dtype=torch.long, device=device)
    logpa_buf = torch.zeros((n_steps, n_envs), device=device)
    logpo_buf = torch.zeros((n_steps, n_envs), device=device)
    rew_buf = torch.zeros((n_steps, n_envs), device=device)
    done_buf = torch.zeros((n_steps, n_envs), device=device)
    val_buf = torch.zeros((n_steps, n_envs), device=device)
    nc_buf = torch.zeros((n_steps, n_envs), dtype=torch.bool, device=device)
    forced_buf = torch.zeros((n_steps, n_envs), dtype=torch.bool, device=device)

    obs = env.reset()[0]["policy"]
    prev_opt = torch.zeros(n_envs, dtype=torch.long, device=device)
    is_first = torch.ones(n_envs, dtype=torch.bool, device=device)
    t0 = time.perf_counter()
    gamma, gae_lambda = 0.99, 0.95
    last_it = start_it - 1

    def _save_oc(path: Path, iteration: int = 0) -> None:
        torch.save(
            {
                "model_state_dict": oc.state_dict(),
                "optimizer_state_dict": optimizer.state_dict(),
                "ema_sr": ema_sr,
                "total_steps": total_steps,
                "iteration": iteration,
                "mode": args.mode,
                "num_options": num_options,
            },
            str(path),
        )

    try:
        for it in range(start_it, args.max_iterations + 1):
            d_ratio = vg_ratio(it - 1, ema_sr, hrl_cfg) if is_named else 0.0
            use_vg = (torch.rand(n_envs, device=device) < d_ratio) if is_named else torch.zeros(n_envs, dtype=torch.bool, device=device)
            ep_succ_sum, ep_done_sum = 0, 0

            for step in range(n_steps):
                forced_opt = torch.full((n_envs,), -1, dtype=torch.long, device=device)
                if is_named and hasattr(env, "get_rule_options"):
                    rule_opts = env.get_rule_options()
                    forced_opt = torch.where(use_vg & is_first, rule_opts, forced_opt)

                out = oc.step(obs, prev_opt, is_first, forced_option=forced_opt)
                if is_named and hasattr(env, "set_active_option"):
                    env.set_active_option(out["option"])

                next_obs_dict, reward, terminated, truncated, extras = env.step(out["action"])
                done = terminated | truncated
                nobs = torch.nan_to_num(next_obs_dict["policy"], nan=0.0, posinf=10.0, neginf=-10.0)

                obs_buf[step] = obs
                nobs_buf[step] = nobs
                act_buf[step] = out["action"]
                opt_buf[step] = out["option"]
                logpa_buf[step] = out["logp_action"]
                logpo_buf[step] = out["logp_option"]
                rew_buf[step] = reward
                done_buf[step] = done.float()
                val_buf[step] = out["value"]
                nc_buf[step] = out["new_choice"]
                forced_buf[step] = out["forced"]

                if done.any():
                    ep_done_sum += int(done.sum().item())
<<<<<<< Updated upstream
                    ep_succ_sum += int((reward > -0.5).sum().item())
=======
                    ep_succ = extras.get("harvest_success", reward > 0.0).bool()
                    ep_succ_sum += int((ep_succ & done).sum().item())
>>>>>>> Stashed changes

                prev_opt = out["option"]
                is_first = done | extras.get("decision_needed", torch.zeros_like(done))
                obs = nobs
                total_steps += n_envs

            if ep_done_sum > 0:
                ema_sr = (1.0 - hrl_cfg.vg_ema_alpha) * ema_sr + hrl_cfg.vg_ema_alpha * (ep_succ_sum / ep_done_sum)

            with torch.no_grad():
                next_out = oc.step(obs, prev_opt, is_first)
                u_next = (1.0 - next_out["beta"]) * next_out["value"] + next_out["beta"] * next_out["v_omega"]
                advantages = torch.zeros_like(rew_buf)
                last_gae = 0.0
                for t in reversed(range(n_steps)):
                    nt = 1.0 - done_buf[t]
                    nv = u_next if t == n_steps - 1 else val_buf[t + 1]
                    delta = rew_buf[t] + gamma * nv * nt - val_buf[t]
                    last_gae = delta + gamma * gae_lambda * nt * last_gae
                    advantages[t] = last_gae
                returns = advantages + val_buf

            batch = {
                "obs": obs_buf.reshape(-1, cfg.observation_space),
                "next_obs": nobs_buf.reshape(-1, cfg.observation_space),
                "option": opt_buf.reshape(-1),
                "action": act_buf.reshape(-1, cfg.action_space),
                "logp_action": logpa_buf.reshape(-1),
                "logp_option": logpo_buf.reshape(-1),
                "returns": returns.reshape(-1),
                "new_choice": nc_buf.reshape(-1),
                "forced": forced_buf.reshape(-1),
                "done": done_buf.reshape(-1).bool(),
            }
            losses = oc.ppoc_loss(batch, xi=args.xi)
            optimizer.zero_grad()
            losses["total"].backward()
            nn.utils.clip_grad_norm_(oc.parameters(), 1.0)
            optimizer.step()

            fps = total_steps / max(time.perf_counter() - t0, 1e-6)
            writer.add_scalar("oc/total_loss", float(losses["total"].item()), total_steps)
            writer.add_scalar("oc/ema_sr", ema_sr, total_steps)
            if it == 1 or it % 10 == 0 or it == args.max_iterations:
                print(
                    f"[{rname} it={it:03d}/{args.max_iterations}] steps={total_steps:,} fps={fps:,.0f} "
                    f"loss={losses['total'].item():.4f} ema_sr={ema_sr:.3f} vg_D={d_ratio:.2f}",
                    flush=True,
                )

            last_it = it
            if it % 10 == 0 or it == args.max_iterations:
                _save_oc(resume_path, iteration=it)
    finally:
        if last_it >= start_it:
            _save_oc(resume_path, iteration=last_it)

    _save_oc(ckpt_path, iteration=last_it)
    shared_dir = os.environ.get("RL_SHARED_DIR")
    if shared_dir:
        export_checkpoint(ckpt_path, Path(shared_dir), rname)
    print(f"[DONE] Saved {ckpt_path}", flush=True)
    writer.close()
    env.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
