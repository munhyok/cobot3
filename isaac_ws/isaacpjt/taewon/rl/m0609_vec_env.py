"""단일 Isaac Sim 인스턴스 내 N대 병렬 M0609 환경 (SB3 VecEnv 구현, 설계서 v2.1).

8대의 M0609(+커스텀 RG2/커터)를 X축 간격 2.5m로 배치해 1번의 world.step()으로
N개 에피소드를 동시에 진행하므로 VRAM 증가 없이 데이터 수집 속도를 크게 높인다.
"""

from __future__ import annotations

import math
from typing import Any, List, Optional, Sequence, Tuple

import numpy as np
from gymnasium import spaces
from stable_baselines3.common.vec_env import VecEnv

from m0609_harvest_env import (
    BASE_Z_WORLD,
    M0609_DESC,
    M0609_URDF,
    M0609_USD,
    SCAN_LEFT_RAD,
    STAGE_SPECS,
    closest_point_on_aabb,
    compute_v21_step_reward,
    wrap_pi,
)


class M0609ParallelVecEnv(VecEnv):
    """N대 병렬 M0609 커스텀 그리퍼 환경 (Stable-Baselines3 VecEnv)."""

    def __init__(
        self,
        num_envs: int = 8,
        stage: str = "1",
        headless: bool = True,
        max_steps: int = 150,
        max_pos_step: float = 0.005,
        max_yaw_step_deg: float = 2.0,
        spacing_x: float = 2.5,
        seed: int = 0,
        sim_app: Any = None,
    ) -> None:
        self.stage = str(stage).upper()
        if self.stage not in STAGE_SPECS:
            raise ValueError(f"Unknown stage: {stage}")
        self.spec = STAGE_SPECS[self.stage]
        self.headless = bool(headless)
        self.max_steps = int(max_steps)
        self.max_pos_step = float(max_pos_step)
        self.max_yaw_step = math.radians(float(max_yaw_step_deg))
        self.spacing_x = float(spacing_x)
        self.rng = np.random.default_rng(seed)

        obs_space = spaces.Box(low=-10.0, high=10.0, shape=(33,), dtype=np.float32)
        act_space = spaces.Box(low=-1.0, high=1.0, shape=(4,), dtype=np.float32)
        super().__init__(num_envs, obs_space, act_space)

        if sim_app is None:
            from isaacsim import SimulationApp

            self._sim_app = SimulationApp({"headless": self.headless})
            self._owns_app = True
        else:
            self._sim_app = sim_app
            self._owns_app = False

        from isaacsim.core.api import World
        from isaacsim.core.prims import Articulation
        from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver
        from pxr import Gf, UsdGeom

        self._Gf = Gf
        self._UsdGeom = UsdGeom

        self.world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 30.0)
        self.world.scene.add_default_ground_plane()
        self.stage_usd = self.world.stage

        self.env_origins = np.array(
            [[i * self.spacing_x, 0.0, BASE_Z_WORLD] for i in range(self.num_envs)],
            dtype=np.float32,
        )

        self.bed_min_base = np.array([-0.55, 0.72, 0.20], dtype=np.float32)
        self.bed_max_base = np.array([0.55, 1.05, 0.41], dtype=np.float32)
        self._target_spheres = []
        self._obs_spheres = []

        for i in range(self.num_envs):
            ox, oy, oz = self.env_origins[i]
            root = f"/World/Env_{i}"
            UsdGeom.Xform.Define(self.stage_usd, root)
            m_prim = self.stage_usd.DefinePrim(f"{root}/M0609", "Xform")
            m_prim.GetReferences().AddReference(M0609_USD)
            xf = UsdGeom.Xformable(m_prim)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(float(ox), float(oy), float(oz)))

            bed_cube = UsdGeom.Cube.Define(self.stage_usd, f"{root}/BedObstacle")
            bed_cube.GetSizeAttr().Set(1.0)
            bxf = UsdGeom.Xformable(bed_cube.GetPrim())
            bxf.AddTranslateOp().Set(Gf.Vec3d(float(ox), 0.885, float(oz + 0.305)))
            bxf.AddScaleOp().Set(Gf.Vec3f(1.10, 0.33, 0.21))
            bed_cube.CreateDisplayColorAttr([(0.85, 0.88, 0.84)])

            self._target_spheres.append(self._make_sphere(f"{root}/TargetBerry", 0.018, (0.90, 0.12, 0.12)))
            self._obs_spheres.append(
                [self._make_sphere(f"{root}/ObsBerry_{k}", 0.018, (0.95, 0.65, 0.15)) for k in range(4)]
            )

        self.robots = Articulation(prim_paths_expr="/World/Env_.*/M0609", name="m0609_batch")
        self.ik_solver = LulaKinematicsSolver(
            robot_description_path=M0609_DESC,
            urdf_path=M0609_URDF,
        )

        self.world.reset()
        limits = self.robots.get_dof_limits()[0]
        self._q_low = limits[:6, 0].astype(np.float32)
        self._q_high = limits[:6, 1].astype(np.float32)

        tcp_pos0, tcp_rot0 = self.ik_solver.compute_forward_kinematics("gripper_center", SCAN_LEFT_RAD)
        self._base_tcp_rot = tcp_rot0.copy()
        self._base_yaw0 = self._rot_to_yaw(self._base_tcp_rot)

        self._q_cmd = np.tile(SCAN_LEFT_RAD, (self.num_envs, 1))
        self._tcp_cmd_pos = np.tile(tcp_pos0.astype(np.float32), (self.num_envs, 1))
        self._tcp_cmd_yaw = np.full(self.num_envs, self._base_yaw0, dtype=np.float64)
        self._target_base = np.zeros((self.num_envs, 3), dtype=np.float32)
        self._target_yaw = np.zeros(self.num_envs, dtype=np.float64)
        self._obs_berries: List[List[Tuple[np.ndarray, float]]] = [[] for _ in range(self.num_envs)]
        self._hidden_stems: List[List[Tuple[np.ndarray, float]]] = [[] for _ in range(self.num_envs)]
        self._step_counts = np.zeros(self.num_envs, dtype=np.int32)
        self._success_streaks = np.zeros(self.num_envs, dtype=np.int32)
        self._prev_dists = np.zeros(self.num_envs, dtype=np.float32)
        self._prev_actions = np.zeros((self.num_envs, 4), dtype=np.float32)
        self._pending_actions: Optional[np.ndarray] = None

    @staticmethod
    def _rot_to_yaw(rot_mat: np.ndarray) -> float:
        fwd = rot_mat[:, 2]
        return math.atan2(float(fwd[1]), float(fwd[0]))

    @staticmethod
    def _rot_z(theta: float) -> np.ndarray:
        c, s = math.cos(theta), math.sin(theta)
        return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)

    @staticmethod
    def _rot_mat_to_quat_wxyz(R: np.ndarray) -> np.ndarray:
        tr = np.trace(R)
        if tr > 0:
            S = math.sqrt(tr + 1.0) * 2.0
            return np.array([0.25 * S, (R[2, 1] - R[1, 2]) / S, (R[0, 2] - R[2, 0]) / S, (R[1, 0] - R[0, 1]) / S], dtype=np.float64)
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
            return np.array([(R[2, 1] - R[1, 2]) / S, 0.25 * S, (R[0, 1] + R[1, 0]) / S, (R[0, 2] + R[2, 0]) / S], dtype=np.float64)
        elif R[1, 1] > R[2, 2]:
            S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
            return np.array([(R[0, 2] - R[2, 0]) / S, (R[0, 1] + R[1, 0]) / S, 0.25 * S, (R[1, 2] + R[2, 1]) / S], dtype=np.float64)
        S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        return np.array([(R[1, 0] - R[0, 1]) / S, (R[0, 2] + R[2, 0]) / S, (R[1, 2] + R[2, 1]) / S, 0.25 * S], dtype=np.float64)

    def _make_sphere(self, path: str, radius: float, color: Tuple[float, float, float]):
        sph = self._UsdGeom.Sphere.Define(self.stage_usd, path)
        sph.GetRadiusAttr().Set(radius)
        sph.CreateDisplayColorAttr([color])
        xf = self._UsdGeom.Xformable(sph.GetPrim())
        xf.AddTranslateOp().Set(self._Gf.Vec3d(0.0, 0.0, -5.0))
        return sph

    def _set_sphere_base(self, i: int, sph, pos_base: np.ndarray) -> None:
        ox, oy, oz = self.env_origins[i]
        xf = self._UsdGeom.Xformable(sph.GetPrim())
        for op in xf.GetOrderedXformOps():
            if op.GetOpName() == "xformOp:translate":
                op.Set(self._Gf.Vec3d(float(ox + pos_base[0]), float(oy + pos_base[1]), float(oz + pos_base[2])))
                return

    def _get_base_pos(self, i: int, rel_path: str) -> np.ndarray:
        prim = self.stage_usd.GetPrimAtPath(f"/World/Env_{i}/M0609/{rel_path}")
        mat = self._UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)
        t = mat.ExtractTranslation()
        return np.array([t[0], t[1], t[2]], dtype=np.float32) - self.env_origins[i]

    def _clip_workspace(self, pos: np.ndarray) -> np.ndarray:
        out = pos.copy()
        out[2] = float(np.clip(out[2], 0.05, 0.50))
        r_xy = math.hypot(float(out[0]), float(out[1]))
        if r_xy > 0.78:
            s = 0.78 / r_xy
            out[0] *= s
            out[1] *= s
        elif 1e-6 < r_xy < 0.35:
            s = 0.35 / r_xy
            out[0] *= s
            out[1] *= s
        if self.bed_min_base[2] - 0.02 <= out[2] <= self.bed_max_base[2] + 0.02:
            if out[1] > self.bed_min_base[1] - 0.015:
                out[1] = float(self.bed_min_base[1] - 0.015)
        return out

    def _reset_indices(self, indices: Sequence[int]) -> None:
        if not indices:
            return
        q_all = self.robots.get_joint_positions()
        dq_all = self.robots.get_joint_velocities()
        for i in indices:
            q_init = SCAN_LEFT_RAD + self.rng.uniform(-0.04, 0.04, size=6).astype(np.float32)
            q_init = np.clip(q_init, self._q_low, self._q_high)
            q_all[i, :] = 0.0
            q_all[i, :6] = q_init
            dq_all[i, :] = 0.0
            self._q_cmd[i] = q_init.copy()

            tcp_pos0, tcp_rot0 = self.ik_solver.compute_forward_kinematics("gripper_center", q_init)
            self._tcp_cmd_pos[i] = tcp_pos0.astype(np.float32)
            self._tcp_cmd_yaw[i] = self._rot_to_yaw(tcp_rot0)

            lo, hi = self.spec["init_dist"]
            chosen = np.array([0.0, 0.60, 0.26], dtype=np.float32)
            for _ in range(20):
                cand = np.array(
                    [self.rng.uniform(-0.22, 0.22), self.rng.uniform(0.50, 0.68), self.rng.uniform(0.18, 0.36)],
                    dtype=np.float32,
                )
                r_xy = math.hypot(float(cand[0]), float(cand[1]))
                d_init = float(np.linalg.norm(cand - self._tcp_cmd_pos[i]))
                if 0.38 <= r_xy <= 0.74 and lo <= d_init <= hi:
                    chosen = cand
                    break
            self._target_base[i] = chosen
            self._target_yaw[i] = math.atan2(float(chosen[1]), float(chosen[0]))
            self._set_sphere_base(i, self._target_spheres[i], chosen)

            lo_b, hi_b = self.spec["n_berries"]
            n_b = int(self.rng.integers(lo_b, hi_b + 1)) if hi_b > 0 else 0
            self._obs_berries[i] = []
            for k, sph in enumerate(self._obs_spheres[i]):
                if k < n_b:
                    off = np.array(
                        [
                            self.rng.choice([-1.0, 1.0]) * self.rng.uniform(0.055, 0.13),
                            self.rng.uniform(-0.06, 0.04),
                            self.rng.uniform(-0.06, 0.06),
                        ],
                        dtype=np.float32,
                    )
                    opos = chosen + off
                    rad = float(self.rng.uniform(0.014, 0.022)) if self.spec["rand_size"] else 0.018
                    self._obs_berries[i].append((opos, rad))
                    self._set_sphere_base(i, sph, opos)
                else:
                    self._set_sphere_base(i, sph, np.array([0.0, 0.0, -5.0], dtype=np.float32))

            self._hidden_stems[i] = []
            for _ in range(self.spec["n_stems"]):
                soff = self.rng.uniform(-0.08, 0.08, size=3).astype(np.float32)
                soff[1] += 0.03
                self._hidden_stems[i].append((chosen + soff, 0.012))

            self._step_counts[i] = 0
            self._success_streaks[i] = 0
            self._prev_actions[i] = 0.0

        idx_arr = np.asarray(indices, dtype=np.int32)
        self.robots.set_joint_positions(q_all[idx_arr], indices=idx_arr)
        self.robots.set_joint_velocities(dq_all[idx_arr], indices=idx_arr)
        self.robots.set_joint_position_targets(q_all[idx_arr], indices=idx_arr)

    def _observe_all(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        q_all = self.robots.get_joint_positions()
        dq_all = self.robots.get_joint_velocities()

        obs_batch = np.zeros((self.num_envs, 33), dtype=np.float32)
        dists = np.zeros(self.num_envs, dtype=np.float32)
        psi_errs = np.zeros(self.num_envs, dtype=np.float32)
        d_surfs = np.zeros(self.num_envs, dtype=np.float32)
        contacts = np.zeros(self.num_envs, dtype=bool)
        strongs = np.zeros(self.num_envs, dtype=bool)

        for i in range(self.num_envs):
            q = q_all[i, :6].astype(np.float32)
            dq = dq_all[i, :6].astype(np.float32)
            tcp_pos_fk, tcp_rot_fk = self.ik_solver.compute_forward_kinematics("gripper_center", q)
            tcp_pos = tcp_pos_fk.astype(np.float32)
            tcp_yaw = self._rot_to_yaw(tcp_rot_fk)

            rel_target = (self._target_base[i] - tcp_pos).astype(np.float32)
            dist = float(np.linalg.norm(rel_target))
            psi_err = wrap_pi(self._target_yaw[i] - tcp_yaw)

            # 그리퍼 충돌 구 3개
            l_b = self._get_base_pos(i, "left_triangle_blade")
            r_b = self._get_base_pos(i, "right_triangle_blade")
            tcp_w = 0.5 * (l_b + r_b)
            body = self._get_base_pos(i, "gripper_body")
            mid = 0.5 * (body + tcp_w)
            g_spheres = [(tcp_w, 0.015), (mid, 0.025), (body, 0.035)]

            obs_cands: List[Tuple[float, np.ndarray]] = []
            for opos, orad in self._obs_berries[i]:
                best_d = 9.9
                best_rel = opos - tcp_pos
                for gpos, grad in g_spheres:
                    ds = float(np.linalg.norm(opos - gpos)) - (orad + grad)
                    if ds < best_d:
                        best_d = ds
                        best_rel = opos - gpos
                obs_cands.append((best_d, best_rel.astype(np.float32)))

            best_bed_d = 9.9
            best_bed_rel = np.array([1.0, 1.0, 1.0], dtype=np.float32)
            for gpos, grad in g_spheres:
                cp = closest_point_on_aabb(gpos, self.bed_min_base, self.bed_max_base)
                ds = float(np.linalg.norm(cp - gpos)) - grad
                if ds < best_bed_d:
                    best_bed_d = ds
                    best_bed_rel = (cp - gpos).astype(np.float32)
            obs_cands.append((best_bed_d, best_bed_rel))
            obs_cands.sort(key=lambda x: x[0])

            d_surf_min = obs_cands[0][0]
            obs_vec = []
            for k in range(3):
                if k < len(obs_cands):
                    ds, rel = obs_cands[k]
                    obs_vec.extend([float(rel[0]), float(rel[1]), float(rel[2]), float(max(ds, -0.1))])
                else:
                    obs_vec.extend([1.0, 1.0, 1.0, 1.0])

            q_obs = q.copy()
            rel_obs = rel_target.copy()
            if self.spec["noise"]:
                q_obs += self.rng.normal(0.0, 0.005, size=6).astype(np.float32)
                rel_obs += self.rng.normal(0.0, 0.002, size=3).astype(np.float32)

            has_c = d_surf_min < 0.0
            if not has_c and self._hidden_stems[i]:
                for spos, srad in self._hidden_stems[i]:
                    for gpos, grad in g_spheres:
                        if float(np.linalg.norm(spos - gpos)) - (srad + grad) < 0.0:
                            has_c = True
                            break

            obs_batch[i] = np.concatenate(
                [
                    q_obs / math.pi,
                    np.clip(dq / 3.0, -1.0, 1.0),
                    rel_obs,
                    np.array([math.sin(psi_err), math.cos(psi_err)], dtype=np.float32),
                    np.array(obs_vec, dtype=np.float32),
                    self._prev_actions[i],
                ]
            ).astype(np.float32)
            dists[i] = dist
            psi_errs[i] = math.degrees(psi_err)
            d_surfs[i] = d_surf_min
            contacts[i] = has_c
            strongs[i] = (best_bed_d < -0.005) or (tcp_pos[2] < 0.02)

        return obs_batch, dists, psi_errs, d_surfs, contacts, strongs

    def reset(self) -> np.ndarray:
        self.world.reset()
        self._reset_indices(list(range(self.num_envs)))
        self.world.step(render=False)
        self.world.step(render=not self.headless)
        obs_batch, dists, _, _, _, _ = self._observe_all()
        self._prev_dists[:] = dists
        return obs_batch

    def step_async(self, actions: np.ndarray) -> None:
        self._pending_actions = np.clip(np.asarray(actions, dtype=np.float32), -1.0, 1.0)

    def step_wait(self) -> Tuple[np.ndarray, np.ndarray, np.ndarray, List[dict]]:
        acts = self._pending_actions
        ik_fails = np.zeros(self.num_envs, dtype=bool)
        q_targets_full = np.zeros((self.num_envs, self.robots.num_dof), dtype=np.float32)

        for i in range(self.num_envs):
            next_pos = self._clip_workspace(self._tcp_cmd_pos[i] + acts[i, :3] * self.max_pos_step)
            next_yaw = wrap_pi(self._tcp_cmd_yaw[i] + float(acts[i, 3]) * self.max_yaw_step)
            rot_target = self._rot_z(next_yaw - self._base_yaw0) @ self._base_tcp_rot
            quat_target = self._rot_mat_to_quat_wxyz(rot_target)

            q_sol, ik_ok = self.ik_solver.compute_inverse_kinematics(
                "gripper_center",
                next_pos.astype(np.float64),
                quat_target,
                warm_start=self._q_cmd[i].astype(np.float64),
            )
            if not ik_ok:
                ik_fails[i] = True
            else:
                q_sol = q_sol.astype(np.float32)
                if np.any(q_sol < self._q_low + 0.01) or np.any(q_sol > self._q_high - 0.01):
                    ik_fails[i] = True
                else:
                    self._q_cmd[i] = q_sol
                    self._tcp_cmd_pos[i] = next_pos
                    self._tcp_cmd_yaw[i] = next_yaw
            q_targets_full[i, :6] = self._q_cmd[i]

        self.robots.set_joint_position_targets(q_targets_full)
        self.world.step(render=False)
        self.world.step(render=not self.headless)
        self._step_counts += 1

        obs_batch, dists, psi_errs, d_surfs, contacts, strongs = self._observe_all()

        rewards = np.zeros(self.num_envs, dtype=np.float32)
        dones = np.zeros(self.num_envs, dtype=bool)
        infos: List[dict] = []
        to_reset: List[int] = []

        for i in range(self.num_envs):
            term_flag: Optional[str] = None
            terminated = False
            truncated = False
            is_success = False

            if ik_fails[i]:
                term_flag = "ik_fail"
                terminated = True
            elif strongs[i]:
                term_flag = "strong_collision"
                terminated = True
            elif dists[i] < 0.015 and abs(psi_errs[i]) < 20.0:
                self._success_streaks[i] += 1
                if self._success_streaks[i] >= 2:
                    term_flag = "success"
                    terminated = True
                    is_success = True
            else:
                self._success_streaks[i] = 0

            rewards[i] = compute_v21_step_reward(
                d_prev=float(self._prev_dists[i]),
                d_curr=float(dists[i]),
                psi_err_deg=float(psi_errs[i]),
                d_surf_min=float(d_surfs[i]),
                has_contact=bool(contacts[i]),
                act=acts[i],
                prev_act=self._prev_actions[i],
                terminal=term_flag,
            )

            if not terminated and self._step_counts[i] >= self.max_steps:
                truncated = True

            done = terminated or truncated
            dones[i] = done
            info = {
                "dist": float(dists[i]),
                "psi_err_deg": float(psi_errs[i]),
                "d_surf_min": float(d_surfs[i]),
                "has_contact": bool(contacts[i]),
                "strong_collision": bool(strongs[i]),
                "ik_fail": bool(ik_fails[i]),
                "is_success": is_success,
                "TimeLimit.truncated": truncated and not terminated,
            }
            if done:
                info["terminal_observation"] = obs_batch[i].copy()
                to_reset.append(i)
            infos.append(info)

        self._prev_dists[:] = dists
        self._prev_actions[:] = acts

        if to_reset:
            self._reset_indices(to_reset)
            self.world.step(render=False)
            obs_after, dists_after, _, _, _, _ = self._observe_all()
            for i in to_reset:
                obs_batch[i] = obs_after[i]
                self._prev_dists[i] = dists_after[i]

        return obs_batch, rewards, dones, infos

    def close(self) -> None:
        if self._owns_app and self._sim_app is not None:
            self._sim_app.close()

    def get_attr(self, attr_name: str, indices=None):
        return [getattr(self, attr_name) for _ in self._get_indices(indices)]

    def set_attr(self, attr_name: str, value, indices=None) -> None:
        setattr(self, attr_name, value)

    def env_method(self, method_name: str, *method_args, indices=None, **method_kwargs):
        fn = getattr(self, method_name)
        return [fn(*method_args, **method_kwargs) for _ in self._get_indices(indices)]

    def env_is_wrapped(self, wrapper_class, indices=None) -> List[bool]:
        return [False for _ in self._get_indices(indices)]
