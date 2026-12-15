"""M0609 커스텀 그리퍼(RG2+커터) 기반 딸기 줄기 접근·충돌 회피 RL 환경 (설계서 v2.1).

rl_approach_design_v2.1.md 스펙 구현:
- 좌표계: m0609_base 기준
- 관측(33): q(6) + dq(6) + rel_target(3) + yaw_err(sin,cos)(2) + 장애물x3(rel 3 + d_surf 1 = 12) + prev_act(4)
- 행동(4): Cartesian TCP 증분 (Δx, Δy, Δz, Δyaw) [-1,1] -> 5 mm/step, 2 deg/step, pitch·roll 고정 + IK
- 커리큘럼(4단계): 1 -> 2A -> 2B -> 2C (전 단계 보상 수식/계수 동일)
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import gymnasium as gym
from gymnasium import spaces
import numpy as np


REPO_ROOT = Path(__file__).resolve().parents[4]
M0609_DIR = REPO_ROOT / "isaac_ws/isaacpjt/M0609"
M0609_USD = str(M0609_DIR / "robot/m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd")
M0609_URDF = str(M0609_DIR / "robot/m0609_rg2.urdf")
M0609_DESC = str(M0609_DIR / "descriptor/m0609_robot_description.yaml")

BASE_Z_WORLD = 0.5543  # MiR250 위 M0609 base 장착 높이 (m)
SCAN_LEFT_RAD = np.radians([78.0, -25.0, 95.0, 0.0, 50.0, 90.0]).astype(np.float32)

STAGE_SPECS = {
    "1": {"n_berries": (0, 0), "n_stems": 0, "noise": False, "rand_size": False, "init_dist": (0.10, 0.25)},
    "2A": {"n_berries": (1, 1), "n_stems": 0, "noise": False, "rand_size": False, "init_dist": (0.12, 0.28)},
    "2B": {"n_berries": (2, 3), "n_stems": 2, "noise": True, "rand_size": False, "init_dist": (0.15, 0.30)},
    "2C": {"n_berries": (2, 4), "n_stems": 3, "noise": True, "rand_size": True, "init_dist": (0.15, 0.30)},
}


def wrap_pi(angle: float) -> float:
    return float((angle + math.pi) % (2.0 * math.pi) - math.pi)


def closest_point_on_aabb(point: np.ndarray, bmin: np.ndarray, bmax: np.ndarray) -> np.ndarray:
    return np.clip(point, bmin, bmax)


def compute_v21_step_reward(
    d_prev: float,
    d_curr: float,
    psi_err_deg: float,
    d_surf_min: float,
    has_contact: bool,
    act: np.ndarray,
    prev_act: np.ndarray,
    terminal: Optional[str] = None,
) -> float:
    """설계서 v2.1 4.2절 보상 수식 (단위 테스트 가능하도록 순수 함수로 분리)."""
    r_prog = float(np.clip(50.0 * (d_prev - d_curr), -0.5, 0.5))
    r_yaw = -0.05 * min(abs(psi_err_deg) / 90.0, 1.0)
    r_near = -15.0 * max(0.0, 0.02 - d_surf_min)
    r_contact = -1.5 if has_contact else 0.0
    r_smooth = -0.01 * float(np.sum((act - prev_act) ** 2))
    r_time = -0.02

    r_term = 0.0
    if terminal == "success":
        r_term = 20.0
    elif terminal == "strong_collision":
        r_term = -15.0
    elif terminal == "ik_fail":
        r_term = -5.0

    return r_prog + r_yaw + r_near + r_contact + r_smooth + r_time + r_term


class M0609HarvestEnv(gym.Env):
    """M0609 + 커스텀 RG2/커터 그리퍼 줄기 접근 Gymnasium 환경 (v2.1)."""

    metadata = {"render_modes": ["human"]}

    def __init__(
        self,
        stage: str = "1",
        headless: bool = True,
        max_steps: int = 150,
        max_pos_step: float = 0.005,
        max_yaw_step_deg: float = 2.0,
        sim_app: Any = None,
    ) -> None:
        super().__init__()
        stage_key = str(stage).upper()
        if stage_key not in STAGE_SPECS:
            raise ValueError(f"stage must be one of {list(STAGE_SPECS.keys())}, got {stage}")

        self.stage = stage_key
        self.spec = STAGE_SPECS[self.stage]
        self.headless = bool(headless)
        self.max_steps = int(max_steps)
        self.max_pos_step = float(max_pos_step)
        self.max_yaw_step = math.radians(float(max_yaw_step_deg))

        # 관측(33): q(6) + dq(6) + rel_target(3) + yaw_err(2) + obs3*(rel3+dsurf1)(12) + prev_act(4)
        self.observation_space = spaces.Box(low=-10.0, high=10.0, shape=(33,), dtype=np.float32)
        # 행동(4): (dx, dy, dz, dyaw) in [-1, 1]
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(4,), dtype=np.float32)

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

        m_prim = self.stage_usd.DefinePrim("/World/M0609", "Xform")
        m_prim.GetReferences().AddReference(M0609_USD)
        xf = UsdGeom.Xformable(m_prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, BASE_Z_WORLD))

        self.robot = Articulation(prim_paths_expr="/World/M0609", name="m0609")
        self.ik_solver = LulaKinematicsSolver(
            robot_description_path=M0609_DESC,
            urdf_path=M0609_URDF,
        )
        # m0609_base 기준 고설베드 AABB (y >= 0.72 m)
        self.bed_min_base = np.array([-0.55, 0.72, 0.20], dtype=np.float32)
        self.bed_max_base = np.array([0.55, 1.05, 0.41], dtype=np.float32)
        bed_cube = UsdGeom.Cube.Define(self.stage_usd, "/World/BedObstacle")
        bed_cube.GetSizeAttr().Set(1.0)
        bxf = UsdGeom.Xformable(bed_cube.GetPrim())
        bxf.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.885, BASE_Z_WORLD + 0.305))
        bxf.AddScaleOp().Set(Gf.Vec3f(1.10, 0.33, 0.21))
        bed_cube.CreateDisplayColorAttr([(0.85, 0.88, 0.84)])

        self._target_sphere = self._make_sphere("/World/TargetBerry", 0.018, (0.90, 0.12, 0.12))
        self._obs_spheres = [
            self._make_sphere(f"/World/ObsBerry_{i}", 0.018, (0.95, 0.65, 0.15)) for i in range(4)
        ]

        self.world.reset()
        limits = self.robot.get_dof_limits()[0]
        self._q_low = limits[:6, 0].astype(np.float32)
        self._q_high = limits[:6, 1].astype(np.float32)

        # Scan Pose 기준 기준 TCP 자세 (pitch·roll 고정용 회전 행렬 추출)
        tcp_pos0, tcp_rot0 = self.ik_solver.compute_forward_kinematics("gripper_center", SCAN_LEFT_RAD)
        self._base_tcp_rot = tcp_rot0.copy()  # 3x3 rotation matrix at Scan Pose
        self._base_yaw0 = self._rot_to_yaw(self._base_tcp_rot)

        self._tcp_cmd_pos = tcp_pos0.astype(np.float32)
        self._tcp_cmd_yaw = self._base_yaw0
        self._q_cmd = SCAN_LEFT_RAD.copy()

        self._target_base = np.array([0.0, 0.62, 0.26], dtype=np.float32)
        self._target_yaw = math.pi / 2.0
        self._obs_berries: List[Tuple[np.ndarray, float]] = []  # (pos_base, radius)
        self._hidden_stems: List[Tuple[np.ndarray, float]] = []  # 관측 제외, 접촉 페널티만 반영
        self._step_count = 0
        self._success_streak = 0
        self._prev_dist = 0.0
        self._prev_action = np.zeros(4, dtype=np.float32)

    def set_stage(self, stage: str) -> None:
        stage_key = str(stage).upper()
        if stage_key not in STAGE_SPECS:
            raise ValueError(f"Unknown stage: {stage}")
        self.stage = stage_key
        self.spec = STAGE_SPECS[self.stage]

    @staticmethod
    def _rot_to_yaw(rot_mat: np.ndarray) -> float:
        # 그리퍼 전방 접근축(+Z in gripper frame = rot_mat[:, 2])의 XY 평면 투영 각도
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
            w = 0.25 * S
            x = (R[2, 1] - R[1, 2]) / S
            y = (R[0, 2] - R[2, 0]) / S
            z = (R[1, 0] - R[0, 1]) / S
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
            w = (R[2, 1] - R[1, 2]) / S
            x = 0.25 * S
            y = (R[0, 1] + R[1, 0]) / S
            z = (R[0, 2] + R[2, 0]) / S
        elif R[1, 1] > R[2, 2]:
            S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
            w = (R[0, 2] - R[2, 0]) / S
            x = (R[0, 1] + R[1, 0]) / S
            y = 0.25 * S
            z = (R[1, 2] + R[2, 1]) / S
        else:
            S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
            w = (R[1, 0] - R[0, 1]) / S
            x = (R[0, 2] + R[2, 0]) / S
            y = (R[1, 2] + R[2, 1]) / S
            z = 0.25 * S
        return np.array([w, x, y, z], dtype=np.float64)

    def _make_sphere(self, path: str, radius: float, color: Tuple[float, float, float]):
        sph = self._UsdGeom.Sphere.Define(self.stage_usd, path)
        sph.GetRadiusAttr().Set(radius)
        sph.CreateDisplayColorAttr([color])
        xf = self._UsdGeom.Xformable(sph.GetPrim())
        xf.AddTranslateOp().Set(self._Gf.Vec3d(0.0, 0.0, -5.0))
        return sph

    def _set_prim_world_pos(self, prim, pos_base: np.ndarray) -> None:
        xf = self._UsdGeom.Xformable(prim.GetPrim())
        for op in xf.GetOrderedXformOps():
            if op.GetOpName() == "xformOp:translate":
                op.Set(self._Gf.Vec3d(float(pos_base[0]), float(pos_base[1]), float(pos_base[2] + BASE_Z_WORLD)))
                return

    def _get_world_pos(self, path: str) -> np.ndarray:
        prim = self.stage_usd.GetPrimAtPath(path)
        mat = self._UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)
        t = mat.ExtractTranslation()
        return np.array([t[0], t[1], t[2] - BASE_Z_WORLD], dtype=np.float32)

    def _get_gripper_spheres(self) -> List[Tuple[np.ndarray, float]]:
        """그리퍼 충돌 형상(구 3개 근사: 손목/바디, 중앙, 커터 끝) in m0609_base."""
        l_blade = self._get_world_pos("/World/M0609/left_triangle_blade")
        r_blade = self._get_world_pos("/World/M0609/right_triangle_blade")
        tcp = 0.5 * (l_blade + r_blade)
        body = self._get_world_pos("/World/M0609/gripper_body")
        mid = 0.5 * (body + tcp)
        return [(tcp, 0.015), (mid, 0.025), (body, 0.035)]

    def _clip_workspace(self, pos: np.ndarray) -> np.ndarray:
        """v2.1 2.3절 작업공간 하드 제약 (베드 내부·차체 금지 영역·IK 안전 반경 clip)."""
        out = pos.copy()
        out[2] = float(np.clip(out[2], 0.05, 0.50))
        r_xy = math.hypot(float(out[0]), float(out[1]))
        if r_xy > 0.78:
            scale = 0.78 / r_xy
            out[0] *= scale
            out[1] *= scale
        elif r_xy < 0.35 and r_xy > 1e-6:
            scale = 0.35 / r_xy
            out[0] *= scale
            out[1] *= scale
        # 베드 내부 진입 차단
        if out[2] >= self.bed_min_base[2] - 0.02 and out[2] <= self.bed_max_base[2] + 0.02:
            if out[1] > self.bed_min_base[1] - 0.015:
                out[1] = float(self.bed_min_base[1] - 0.015)
        return out

    def _observe(self) -> Tuple[np.ndarray, float, float, float, bool, bool]:
        q_all = self.robot.get_joint_positions()[0]
        dq_all = self.robot.get_joint_velocities()[0]
        q = q_all[:6].astype(np.float32)
        dq = dq_all[:6].astype(np.float32)

        tcp_pos_fk, tcp_rot_fk = self.ik_solver.compute_forward_kinematics("gripper_center", q)
        tcp_pos = tcp_pos_fk.astype(np.float32)
        tcp_yaw = self._rot_to_yaw(tcp_rot_fk)

        rel_target = (self._target_base - tcp_pos).astype(np.float32)
        dist = float(np.linalg.norm(rel_target))
        psi_err = wrap_pi(self._target_yaw - tcp_yaw)
        psi_err_deg = math.degrees(psi_err)

        g_spheres = self._get_gripper_spheres()

        # 관측 가능 장애물: 인접 딸기 + 베드 AABB 최단점
        obs_candidates: List[Tuple[float, np.ndarray]] = []
        for opos, orad in self._obs_berries:
            best_d = 9.9
            best_rel = opos - tcp_pos
            for gpos, grad in g_spheres:
                d_surf = float(np.linalg.norm(opos - gpos)) - (orad + grad)
                if d_surf < best_d:
                    best_d = d_surf
                    best_rel = opos - gpos
            obs_candidates.append((best_d, best_rel.astype(np.float32)))

        # 베드 프레임 AABB 최단점
        best_bed_d = 9.9
        best_bed_rel = np.array([1.0, 1.0, 1.0], dtype=np.float32)
        for gpos, grad in g_spheres:
            cp = closest_point_on_aabb(gpos, self.bed_min_base, self.bed_max_base)
            d_surf = float(np.linalg.norm(cp - gpos)) - grad
            if d_surf < best_bed_d:
                best_bed_d = d_surf
                best_bed_rel = (cp - gpos).astype(np.float32)
        obs_candidates.append((best_bed_d, best_bed_rel))

        obs_candidates.sort(key=lambda x: x[0])
        d_surf_min = obs_candidates[0][0] if obs_candidates else 1.0

        obs_vec = []
        for idx in range(3):
            if idx < len(obs_candidates):
                d_s, rel = obs_candidates[idx]
                obs_vec.extend([float(rel[0]), float(rel[1]), float(rel[2]), float(max(d_s, -0.1))])
            else:
                obs_vec.extend([1.0, 1.0, 1.0, 1.0])

        # Stage 2B/2C 관측 잡음 추가
        q_obs = q.copy()
        rel_obs = rel_target.copy()
        if self.spec["noise"]:
            q_obs += self.np_random.normal(0.0, 0.005, size=6).astype(np.float32)
            rel_obs += self.np_random.normal(0.0, 0.002, size=3).astype(np.float32)

        # 접촉 및 강한 충돌 판정 (숨겨진 줄기/잎 포함)
        has_contact = d_surf_min < 0.0
        if not has_contact and self._hidden_stems:
            for spos, srad in self._hidden_stems:
                for gpos, grad in g_spheres:
                    if float(np.linalg.norm(spos - gpos)) - (srad + grad) < 0.0:
                        has_contact = True
                        break

        strong_collision = best_bed_d < -0.005 or tcp_pos[2] < 0.02

        obs = np.concatenate(
            [
                q_obs / math.pi,
                np.clip(dq / 3.0, -1.0, 1.0),
                rel_obs,
                np.array([math.sin(psi_err), math.cos(psi_err)], dtype=np.float32),
                np.array(obs_vec, dtype=np.float32),
                self._prev_action,
            ]
        ).astype(np.float32)

        return obs, dist, psi_err_deg, d_surf_min, has_contact, strong_collision

    def reset(
        self, *, seed: Optional[int] = None, options: Optional[Dict[str, Any]] = None
    ) -> Tuple[np.ndarray, Dict[str, Any]]:
        super().reset(seed=seed)
        self.world.reset()

        q_init = SCAN_LEFT_RAD + self.np_random.uniform(-0.04, 0.04, size=6).astype(np.float32)
        q_full = np.zeros(self.robot.num_dof, dtype=np.float32)
        q_full[:6] = np.clip(q_init, self._q_low, self._q_high)
        q_full[6] = 0.0  # 그리퍼 열림
        self.robot.set_joint_positions(q_full[None, :])
        self.robot.set_joint_velocities(np.zeros((1, self.robot.num_dof), dtype=np.float32))
        self.robot.set_joint_position_targets(q_full[None, :])
        self._q_cmd = q_full[:6].copy()

        tcp_pos0, tcp_rot0 = self.ik_solver.compute_forward_kinematics("gripper_center", self._q_cmd)
        self._tcp_cmd_pos = tcp_pos0.astype(np.float32)
        self._tcp_cmd_yaw = self._rot_to_yaw(tcp_rot0)

        # v2.1 안전 유효 반경 내 목표 딸기 배치 (base 좌표계)
        for _ in range(20):
            cand = np.array(
                [
                    self.np_random.uniform(-0.22, 0.22),
                    self.np_random.uniform(0.50, 0.68),
                    self.np_random.uniform(0.18, 0.36),
                ],
                dtype=np.float32,
            )
            r_xy = math.hypot(float(cand[0]), float(cand[1]))
            d_init = float(np.linalg.norm(cand - self._tcp_cmd_pos))
            lo, hi = self.spec["init_dist"]
            if 0.38 <= r_xy <= 0.74 and lo <= d_init <= hi:
                self._target_base = cand
                break
        else:
            self._target_base = np.array([0.0, 0.60, 0.26], dtype=np.float32)

        self._target_yaw = math.atan2(float(self._target_base[1]), float(self._target_base[0]))
        self._set_prim_world_pos(self._target_sphere, self._target_base)

        # 인접 딸기 장애물 배치
        lo_b, hi_b = self.spec["n_berries"]
        n_b = int(self.np_random.integers(lo_b, hi_b + 1)) if hi_b > 0 else 0
        self._obs_berries = []
        for i, sph in enumerate(self._obs_spheres):
            if i < n_b:
                offset = np.array(
                    [
                        self.np_random.choice([-1.0, 1.0]) * self.np_random.uniform(0.055, 0.13),
                        self.np_random.uniform(-0.06, 0.04),
                        self.np_random.uniform(-0.06, 0.06),
                    ],
                    dtype=np.float32,
                )
                opos = self._target_base + offset
                rad = float(self.np_random.uniform(0.014, 0.022)) if self.spec["rand_size"] else 0.018
                self._obs_berries.append((opos, rad))
                self._set_prim_world_pos(sph, opos)
            else:
                self._set_prim_world_pos(sph, np.array([0.0, 0.0, -5.0], dtype=np.float32))

        # 숨겨진 줄기/잎 접촉 구 (Stage 2B/2C)
        self._hidden_stems = []
        for _ in range(self.spec["n_stems"]):
            soff = self.np_random.uniform(-0.08, 0.08, size=3).astype(np.float32)
            soff[1] += 0.03
            self._hidden_stems.append((self._target_base + soff, 0.012))

        for _ in range(2):
            self.world.step(render=not self.headless)

        self._step_count = 0
        self._success_streak = 0
        self._prev_action = np.zeros(4, dtype=np.float32)
        obs, dist, psi_err_deg, d_surf_min, _, _ = self._observe()
        self._prev_dist = dist
        return obs, {"dist": dist, "psi_err_deg": psi_err_deg, "d_surf_min": d_surf_min}

    def step(
        self, action: np.ndarray
    ) -> Tuple[np.ndarray, float, bool, bool, Dict[str, Any]]:
        act = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        next_pos = self._clip_workspace(self._tcp_cmd_pos + act[:3] * self.max_pos_step)
        next_yaw = wrap_pi(self._tcp_cmd_yaw + float(act[3]) * self.max_yaw_step)

        # 수평 접근 pitch·roll 고정 + yaw 회전 적용
        rot_target = self._rot_z(next_yaw - self._base_yaw0) @ self._base_tcp_rot
        quat_target = self._rot_mat_to_quat_wxyz(rot_target)

        q_sol, ik_ok = self.ik_solver.compute_inverse_kinematics(
            "gripper_center",
            next_pos.astype(np.float64),
            quat_target,
            warm_start=self._q_cmd.astype(np.float64),
        )

        joint_limit_hit = False
        if ik_ok:
            q_sol = q_sol.astype(np.float32)
            if np.any(q_sol < self._q_low + 0.01) or np.any(q_sol > self._q_high - 0.01):
                joint_limit_hit = True
            else:
                self._q_cmd = q_sol
                self._tcp_cmd_pos = next_pos
                self._tcp_cmd_yaw = next_yaw

        q_full = np.zeros(self.robot.num_dof, dtype=np.float32)
        q_full[:6] = self._q_cmd
        self.robot.set_joint_position_targets(q_full[None, :])

        self.world.step(render=False)
        self.world.step(render=not self.headless)
        self._step_count += 1

        obs, dist, psi_err_deg, d_surf_min, has_contact, strong_collision = self._observe()

        terminal: Optional[str] = None
        terminated = False
        truncated = False
        is_success = False

        if not ik_ok or joint_limit_hit:
            terminal = "ik_fail"
            terminated = True
        elif strong_collision:
            terminal = "strong_collision"
            terminated = True
        elif dist < 0.015 and abs(psi_err_deg) < 20.0:
            self._success_streak += 1
            if self._success_streak >= 2:
                terminal = "success"
                terminated = True
                is_success = True
        else:
            self._success_streak = 0

        reward = compute_v21_step_reward(
            d_prev=self._prev_dist,
            d_curr=dist,
            psi_err_deg=psi_err_deg,
            d_surf_min=d_surf_min,
            has_contact=has_contact,
            act=act,
            prev_act=self._prev_action,
            terminal=terminal,
        )

        if not terminated and self._step_count >= self.max_steps:
            truncated = True  # v2.1: 시간 초과 페널티 없음

        self._prev_dist = dist
        self._prev_action = act
        info = {
            "dist": dist,
            "psi_err_deg": psi_err_deg,
            "d_surf_min": d_surf_min,
            "has_contact": has_contact,
            "strong_collision": strong_collision,
            "ik_fail": (not ik_ok or joint_limit_hit),
            "is_success": is_success,
        }
        return obs, float(reward), terminated, truncated, info

    def close(self) -> None:
        if self._owns_app and self._sim_app is not None:
            self._sim_app.close()
