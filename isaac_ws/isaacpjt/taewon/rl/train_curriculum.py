"""M0609 4단계 커리큘럼 RL 학습 및 평가 스크립트 (설계서 v2.1).

사용 예시:
  # Stage 1 (SAC, VecNormalize, 검증 100시드 EvalCallback 포함)
  ~/isaacsim/python.sh isaac_ws/isaacpjt/taewon/rl/train_curriculum.py --stage 1 --timesteps 30000

  # Stage 2A -> 2B -> 2C (이전 단계 모델 + VecNormalize 통계 이어 학습)
  ~/isaacsim/python.sh isaac_ws/isaacpjt/taewon/rl/train_curriculum.py --stage 2A --load stage1 --timesteps 40000

  # 테스트 세트 평가 (100 고정 시드)
  ~/isaacsim/python.sh isaac_ws/isaacpjt/taewon/rl/train_curriculum.py --eval stage2C --stage 2C --episodes 100
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from m0609_harvest_env import M0609HarvestEnv  # noqa: E402
from m0609_vec_env import M0609ParallelVecEnv  # noqa: E402
from sb3_contrib import TQC  # noqa: E402
from stable_baselines3 import PPO, SAC  # noqa: E402
from stable_baselines3.common.callbacks import BaseCallback  # noqa: E402
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize  # noqa: E402


ALGO_MAP = {"sac": SAC, "ppo": PPO, "tqc": TQC}


class ValMetricsCallback(BaseCallback):
    """고정 검증 시드(Train과 분리)에서 성공률·충돌률·보상을 주기적으로 기록한다."""

    def __init__(self, eval_env, vec_norm: VecNormalize, eval_freq: int = 5000, n_eps: int = 20):
        super().__init__()
        self.eval_env = eval_env
        self.vec_norm = vec_norm
        self.eval_freq = eval_freq
        self.n_eps = n_eps

    def _on_step(self) -> bool:
        if self.n_calls % self.eval_freq != 0:
            return True
        if isinstance(self.eval_env, M0609ParallelVecEnv):
            # 병렬 환경: 모든 로봇으로 n_eps 이상 동시 평가
            n_envs = self.eval_env.num_envs
            rounds = max(1, (self.n_eps + n_envs - 1) // n_envs)
            succ, coll, rews, steps = 0, 0, [], []
            for _ in range(rounds):
                obs = self.eval_env.reset()
                done_mask = np.zeros(n_envs, dtype=bool)
                ep_rews = np.zeros(n_envs, dtype=np.float32)
                ep_steps = np.zeros(n_envs, dtype=np.int32)
                ep_coll = np.zeros(n_envs, dtype=bool)
                ep_succ = np.zeros(n_envs, dtype=bool)
                while not np.all(done_mask):
                    obs_n = self.vec_norm.normalize_obs(obs)
                    acts, _ = self.model.predict(obs_n, deterministic=True)
                    obs, r, dones, infos = self.eval_env.step(acts)
                    for i in range(n_envs):
                        if done_mask[i]:
                            continue
                        ep_rews[i] += r[i]
                        ep_steps[i] += 1
                        if infos[i]["has_contact"] or infos[i]["strong_collision"]:
                            ep_coll[i] = True
                        if dones[i]:
                            done_mask[i] = True
                            ep_succ[i] = bool(infos[i]["is_success"])
                succ += int(np.sum(ep_succ))
                coll += int(np.sum(ep_coll))
                rews.extend(ep_rews.tolist())
                steps.extend(ep_steps.tolist())
            total = rounds * n_envs
        else:
            succ, coll, rews, steps = 0, 0, [], []
            for ep in range(self.n_eps):
                obs, _ = self.eval_env.reset(seed=5000 + ep)
                done = False
                ep_rew = 0.0
                ep_steps = 0
                had_contact = False
                while not done:
                    obs_n = self.vec_norm.normalize_obs(obs[None, :])[0]
                    act, _ = self.model.predict(obs_n, deterministic=True)
                    obs, r, term, trunc, info = self.eval_env.step(act)
                    ep_rew += r
                    ep_steps += 1
                    if info["has_contact"] or info["strong_collision"]:
                        had_contact = True
                    done = term or trunc
                if info["is_success"]:
                    succ += 1
                if had_contact:
                    coll += 1
                rews.append(ep_rew)
                steps.append(ep_steps)
            total = self.n_eps

        sr = 100.0 * succ / total
        cr = 100.0 * coll / total
        mr = float(np.mean(rews))
        ms = float(np.mean(steps))
        self.logger.record("val/success_rate", sr)
        self.logger.record("val/collision_rate", cr)
        self.logger.record("val/mean_reward", mr)
        self.logger.record("val/mean_steps", ms)
        print(f"[VAL step={self.num_timesteps}] success={sr:.1f}%, collision={cr:.1f}%, reward={mr:.2f}, steps={ms:.1f}", flush=True)
        return True


def main() -> None:
    ap = argparse.ArgumentParser(description="M0609 v2.1 커리큘럼 RL 학습/평가")
    ap.add_argument("--algo", default="sac", choices=("sac", "ppo", "tqc"))
    ap.add_argument("--stage", default="1", choices=("1", "2A", "2B", "2C"))
    ap.add_argument("--timesteps", type=int, default=30000)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--load", type=str, default=None, help="이어 학습할 모델 이름(예: stage1)")
    ap.add_argument("--eval", type=str, default=None, help="평가할 모델 이름(예: stage2C)")
    ap.add_argument("--episodes", type=int, default=100)
    ap.add_argument("--num-envs", type=int, default=1, help="병렬 로봇 수 (1=단일, 8=8대 동시)")
    ap.add_argument("--gui", action="store_true")
    args = ap.parse_args()

    models_dir = HERE / "models"
    logs_dir = HERE / "tb_logs"
    models_dir.mkdir(parents=True, exist_ok=True)
    logs_dir.mkdir(parents=True, exist_ok=True)

    if args.eval or args.num_envs <= 1:
        raw_env = M0609HarvestEnv(stage=args.stage, headless=not args.gui)
        vec_env = DummyVecEnv([lambda: raw_env])
        eval_target = raw_env
    else:
        vec_env = M0609ParallelVecEnv(num_envs=args.num_envs, stage=args.stage, headless=not args.gui, seed=args.seed)
        eval_target = vec_env
    algo_cls = ALGO_MAP[args.algo]

    if args.eval:
        vn_path = models_dir / f"{args.eval}_vecnorm.pkl"
        m_path = models_dir / f"{args.eval}.zip"
        vec_norm = VecNormalize.load(str(vn_path), vec_env)
        vec_norm.training = False
        vec_norm.norm_reward = False
        model = algo_cls.load(str(m_path), env=vec_norm, device="cpu")
        succ, coll, errs, steps_list = 0, 0, [], []
        for ep in range(args.episodes):
            obs, _ = raw_env.reset(seed=1000 + ep)
            done = False
            had_contact = False
            ep_steps = 0
            while not done:
                obs_n = vec_norm.normalize_obs(obs[None, :])[0]
                act, _ = model.predict(obs_n, deterministic=True)
                obs, _, term, trunc, info = raw_env.step(act)
                ep_steps += 1
                if info["has_contact"] or info["strong_collision"]:
                    had_contact = True
                done = term or trunc
            if info["is_success"]:
                succ += 1
            if had_contact:
                coll += 1
            errs.append(info["dist"] * 1000.0)
            steps_list.append(ep_steps)
        print(
            f"[TEST {args.eval} | Stage {args.stage} | {args.episodes} eps] "
            f"success={100.0*succ/args.episodes:.1f}%, collision={100.0*coll/args.episodes:.1f}%, "
            f"median_err={np.median(errs):.1f}mm, median_steps={np.median(steps_list):.0f}"
        )
        sys.stdout.flush()
        os._exit(0)

    if args.load:
        vn_path = models_dir / f"{args.load}_vecnorm.pkl"
        m_path = models_dir / f"{args.load}.zip"
        vec_norm = VecNormalize.load(str(vn_path), vec_env)
        vec_norm.training = True
        model = algo_cls.load(str(m_path), env=vec_norm, device="cpu", tensorboard_log=str(logs_dir))
    else:
        vec_norm = VecNormalize(vec_env, norm_obs=True, norm_reward=False, clip_obs=10.0)
        if args.algo == "ppo":
            n_steps = max(256, 2048 // max(1, args.num_envs))
            model = PPO(
                "MlpPolicy", vec_norm, n_steps=n_steps, batch_size=256, n_epochs=10,
                learning_rate=3e-4, device="cpu", seed=args.seed, verbose=1, tensorboard_log=str(logs_dir),
            )
        else:
            model = algo_cls("MlpPolicy", vec_norm, device="cpu", seed=args.seed, verbose=1, tensorboard_log=str(logs_dir))

    eval_freq = max(500, 5000 // max(1, args.num_envs))
    cb = ValMetricsCallback(eval_target, vec_norm, eval_freq=eval_freq, n_eps=20)
    model.learn(total_timesteps=args.timesteps, callback=cb, tb_log_name=f"{args.algo}_stage{args.stage}_s{args.seed}")
    tag = f"stage{args.stage}"
    model.save(str(models_dir / f"{tag}.zip"))
    vec_norm.save(str(models_dir / f"{tag}_vecnorm.pkl"))
    print(f"[Saved] {models_dir / tag}.zip")
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
