"""설계서 v2.1 검증 스크립트:
1. 4.3절 보상 검산 단위 테스트 (시나리오 ①~④)
2. 단일 Isaac Sim 환경 초당 스텝 수(steps/sec) 측정 (PPO vs SAC 선택 기준)
3. Baseline 1 (직선 접근 IK) 고정 시드 평가 (5 mm/step, 2 deg/step, 30 Hz 동일 통제)
"""

from __future__ import annotations

import math
import os
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from m0609_harvest_env import M0609HarvestEnv, compute_v21_step_reward  # noqa: E402


def test_reward_sanity_check() -> None:
    """설계서 v2.1 4.3절 시나리오 ①~④ 합계가 표와 일치하는지 검증한다."""
    # 공통 가정: d0=0.20, dT=0.015 -> 60 steps: d_step = (0.20 - 0.015)/60
    act_const = np.array([0.5, 0.5, 0.0, 0.0], dtype=np.float32)
    prev_diff = np.array([0.0, 0.0, 0.0, 0.0], dtype=np.float32)
    # ||a_t - a_{t-1}||^2 = 0.50 -> -0.01 * 0.50 = -0.005/step -> 60 steps = -0.30
    def run_sim_reward(steps, total_dd, yaw_deg, near_steps=0, near_cm=0.0, contact_steps=0, term=None):
        total = 0.0
        dd_per = total_dd / max(steps, 1)
        for s in range(steps):
            d_surf = (0.02 - near_cm * 0.01) if s < near_steps else 0.10
            has_c = s < contact_steps
            t_flag = term if s == steps - 1 else None
            # diff^2 = 0.50: act - prev = [0.5, 0.5, 0, 0]
            total += compute_v21_step_reward(
                d_prev=dd_per, d_curr=0.0, psi_err_deg=yaw_deg,
                d_surf_min=d_surf, has_contact=has_c,
                act=act_const, prev_act=prev_diff, terminal=t_flag,
            )
        return total

    s1 = run_sim_reward(60, 0.185, 10.0, term="success")
    s2 = run_sim_reward(60, 0.185, 10.0, near_steps=10, near_cm=1.0, contact_steps=5, term="success")
    s3 = 0.0
    for _ in range(150):
        s3 += compute_v21_step_reward(0.0, 0.0, 30.0, 0.10, False, prev_diff, prev_diff, None)
    s4 = run_sim_reward(40, 0.10, 10.0, term="strong_collision")

    print(f"[Reward Check] ①={s1:.2f} (exp +27.42), ②={s2:.2f} (exp +18.42), ③={s3:.2f} (exp -5.50), ④={s4:.2f} (exp -11.22)")
    assert abs(s1 - 27.42) < 0.05
    assert abs(s2 - 18.42) < 0.05
    assert abs(s3 - (-5.50)) < 0.05
    assert abs(s4 - (-11.22)) < 0.05
    assert s1 > s2 > s3 > s4
    print("[Reward Check] PASSED (① > ② > ③ > ④)")


def straight_line_ik_action(obs: np.ndarray) -> np.ndarray:
    """Baseline 1: 현재 직선 접근 IK (관측 rel_target, yaw_err만 사용, 5 mm/step, 2 deg/step 동일 통제)."""
    rel_target = obs[12:15]
    sin_y, cos_y = float(obs[15]), float(obs[16])
    psi_err = math.atan2(sin_y, cos_y)
    # 5 mm/step 정규화
    pos_act = np.clip(rel_target / 0.005, -1.0, 1.0)
    yaw_act = float(np.clip(psi_err / math.radians(2.0), -1.0, 1.0))
    return np.array([pos_act[0], pos_act[1], pos_act[2], yaw_act], dtype=np.float32)


def main() -> None:
    test_reward_sanity_check()

    env = M0609HarvestEnv(stage="2C", headless=True)

    # 1. Throughput benchmark (200 steps)
    obs, _ = env.reset(seed=0)
    t0 = time.perf_counter()
    n_bench = 200
    for _ in range(n_bench):
        act = straight_line_ik_action(obs)
        obs, _, term, trunc, _ = env.step(act)
        if term or trunc:
            obs, _ = env.reset(seed=0)
    dt = time.perf_counter() - t0
    sps = n_bench / dt
    print(f"[Throughput] {n_bench} steps in {dt:.2f}s -> {sps:.1f} steps/sec")

    # 2. Baseline 1 (직선 IK) 평가 (20 fixed test seeds)
    n_eps = 20
    succ = 0
    coll_eps = 0
    dists = []
    steps_list = []
    for ep in range(n_eps):
        obs, _ = env.reset(seed=1000 + ep)
        had_contact = False
        ep_steps = 0
        done = False
        while not done:
            act = straight_line_ik_action(obs)
            obs, _, term, trunc, info = env.step(act)
            ep_steps += 1
            if info["has_contact"] or info["strong_collision"]:
                had_contact = True
            done = term or trunc
        if info["is_success"]:
            succ += 1
        if had_contact:
            coll_eps += 1
        dists.append(info["dist"] * 1000.0)
        steps_list.append(ep_steps)

    print(
        f"[Baseline 1 Straight-IK | Stage 2C | {n_eps} eps] "
        f"success={100.0*succ/n_eps:.1f}% ({succ}/{n_eps}), "
        f"collision_rate={100.0*coll_eps/n_eps:.1f}% ({coll_eps}/{n_eps}), "
        f"median_err={np.median(dists):.1f}mm, median_steps={np.median(steps_list):.0f}"
    )
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
