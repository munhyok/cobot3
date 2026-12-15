"""Isaac Lab DirectRLEnv for PC2 Tasks: O1 (Push-Aside) and O3 (Safe Retract).

Implements PC2_TRAINING_SPEC.md:
- Fixed-base Doosan M0609 (z=0.5543m) + custom RG2 sponge/nipper/D455 gripper
- GPU-vectorized DifferentialIKController (4D EE delta: dx, dy, dz, dyaw)
- Synthetic elastic stem physics (GPU spring-damper restoring force on obstacles)
- Enforces camera_z - gripper_z >= 0.02 m across all steps
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, Tuple

import torch

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import Articulation, ArticulationCfg, RigidObject, RigidObjectCfg
from isaaclab.controllers import DifferentialIKController, DifferentialIKControllerCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sim import SimulationCfg
from isaaclab.utils import configclass
from isaaclab.utils.math import matrix_from_quat, quat_apply, quat_from_euler_xyz, quat_mul

REPO_ROOT = Path(__file__).resolve().parents[4]
M0609_USD = str(
    REPO_ROOT / "isaac_ws/isaacpjt/M0609/robot/m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd"
)

BASE_Z_WORLD = 0.5543
TCP_OFFSET_Z = 0.244  # link_6 -> sponge pad grip center (m)
CAM_OFFSET_LOCAL = (0.0, 0.07, 0.06)  # link_6 local +Y is world +Z (up), +Z is forward
SCAN_LEFT_RAD = (
    math.radians(90.0),
    math.radians(-25.0),
    math.radians(115.0),
    0.0,
    math.radians(20.0),
    math.radians(90.0),
)


@configclass
class M0609PC2EnvCfg(DirectRLEnvCfg):
    """Configuration for PC2 O1 (Push-Aside) / O3 (Safe Retract) Isaac Lab env."""

    task_mode: str = "o1_push"  # "o1_push" or "o3_retract"
    decimation: int = 2
    episode_length_s: float = 4.0  # 120 control steps at 30 Hz (dt=1/60 * decimation=2)
    action_space: int = 4
    observation_space: int = 36
    state_space: int = 0

    max_pos_step: float = 0.005  # 5 mm/step
    max_yaw_step_deg: float = 2.0  # 2 deg/step
    min_camera_above_m: float = 0.02

    # Elastic stem spring-damper constants for obstacle berries
    stem_stiffness: float = 18.0
    stem_damping: float = 2.2

    sim: SimulationCfg = SimulationCfg(
        dt=1.0 / 60.0,
        render_interval=2,
        gravity=(0.0, 0.0, -9.81),
    )

    scene: InteractiveSceneCfg = InteractiveSceneCfg(
        num_envs=256,
        env_spacing=2.5,
        replicate_physics=True,
    )

    robot_cfg: ArticulationCfg = ArticulationCfg(
        prim_path="/World/envs/env_.*/M0609",
        spawn=sim_utils.UsdFileCfg(
            usd_path=M0609_USD,
            activate_contact_sensors=False,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=False,
                max_depenetration_velocity=5.0,
            ),
            articulation_props=sim_utils.ArticulationRootPropertiesCfg(
                enabled_self_collisions=False,
                solver_position_iteration_count=8,
                solver_velocity_iteration_count=1,
            ),
        ),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, BASE_Z_WORLD),
            joint_pos={
                "joint_1": SCAN_LEFT_RAD[0],
                "joint_2": SCAN_LEFT_RAD[1],
                "joint_3": SCAN_LEFT_RAD[2],
                "joint_4": SCAN_LEFT_RAD[3],
                "joint_5": SCAN_LEFT_RAD[4],
                "joint_6": SCAN_LEFT_RAD[5],
                "finger_joint": 0.90,
                "left_grip_pad_joint": 0.0,
                "right_grip_pad_joint": 0.0,
            },
        ),
        actuators={
            "arm": ImplicitActuatorCfg(
                joint_names_expr=["joint_[1-6]"],
                effort_limit_sim=150.0,
                velocity_limit_sim=3.14,
                stiffness=400.0,
                damping=40.0,
            ),
            "gripper": ImplicitActuatorCfg(
                joint_names_expr=["finger_joint", ".*grip_pad_joint"],
                effort_limit_sim=50.0,
                velocity_limit_sim=2.0,
                stiffness=200.0,
                damping=20.0,
            ),
        },
    )

    target_berry_cfg: RigidObjectCfg = RigidObjectCfg(
        prim_path="/World/envs/env_.*/TargetBerry",
        spawn=sim_utils.SphereCfg(
            radius=0.018,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=True, disable_gravity=True),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=False),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.90, 0.12, 0.12)),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.0, 0.60, BASE_Z_WORLD + 0.25)),
    )


def _make_obs_berry_cfg(idx: int) -> RigidObjectCfg:
    return RigidObjectCfg(
        prim_path=f"/World/envs/env_.*/ObsBerry_{idx}",
        spawn=sim_utils.SphereCfg(
            radius=0.018,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(
                disable_gravity=True, linear_damping=1.5, angular_damping=1.5
            ),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.025),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.95, 0.65, 0.15)),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(0.05 * (idx - 1), 0.58, BASE_Z_WORLD + 0.25)),
    )


class M0609PC2Env(DirectRLEnv):
    """GPU-vectorized Isaac Lab environment for PC2 O1 (Push-Aside) and O3 (Safe Retract)."""

    cfg: M0609PC2EnvCfg

    def __init__(self, cfg: M0609PC2EnvCfg, render_mode: str | None = None, **kwargs):
        self.task_mode = cfg.task_mode
        if self.task_mode not in ("o1_push", "o3_retract"):
            raise ValueError(f"Unsupported task_mode: {self.task_mode}")
        super().__init__(cfg, render_mode, **kwargs)

        self.arm_joint_ids, _ = self.robot.find_joints(["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"])
        self.finger_joint_ids, _ = self.robot.find_joints(["finger_joint"])
        body_ids, _ = self.robot.find_bodies(["link_6"])
        self.ee_body_idx = body_ids[0]
        self.cam_body_idx = self.robot.find_bodies(["angle_bracket"])[0][0]
        self.lg_body_idx = self.robot.find_bodies(["left_grip_pad"])[0][0]
        self.rg_body_idx = self.robot.find_bodies(["right_grip_pad"])[0][0]
        # Jacobian index offset for fixed-base articulation
        self.ee_jacobi_idx = self.ee_body_idx - 1 if self.robot.is_fixed_base else self.ee_body_idx

        self.diff_ik = DifferentialIKController(
            DifferentialIKControllerCfg(command_type="pose", use_relative_mode=False, ik_method="dls"),
            num_envs=self.num_envs,
            device=self.device,
        )

        # Workspace bed AABB in m0609_base frame
        self.bed_min_base = torch.tensor([-0.55, 0.72, 0.20], device=self.device)
        self.bed_max_base = torch.tensor([0.55, 1.05, 0.41], device=self.device)
        self.safe_retract_goal = torch.tensor([0.0, 0.48, 0.28], device=self.device)

        # Reference horizontal TCP orientation from SCAN_LEFT_RAD
        self._q_scan = torch.tensor(SCAN_LEFT_RAD, device=self.device, dtype=torch.float32)
        self._tcp_offset = torch.tensor([0.0, 0.0, TCP_OFFSET_Z], device=self.device).repeat(self.num_envs, 1)
        self._base_quat_w = torch.tensor([0.059, -0.010, 0.782, 0.620], device=self.device)
        self._base_quat_w = (self._base_quat_w / torch.linalg.norm(self._base_quat_w)).repeat(self.num_envs, 1)

        # Per-env buffers
        self.target_base = torch.zeros((self.num_envs, 3), device=self.device)
        self.target_yaw = torch.zeros(self.num_envs, device=self.device)
        self.obs_anchors_base = torch.zeros((self.num_envs, 3, 3), device=self.device)
        self.tcp_cmd_pos = torch.zeros((self.num_envs, 3), device=self.device)
        self.tcp_cmd_yaw = torch.zeros(self.num_envs, device=self.device)
        self.prev_actions = torch.zeros((self.num_envs, 4), device=self.device)
        self.actions = torch.zeros((self.num_envs, 4), device=self.device)

        self.prev_clear_dist = torch.zeros(self.num_envs, device=self.device)
        self.prev_y_base = torch.zeros(self.num_envs, device=self.device)
        self.ep_success = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self.ep_cam_viol = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self.ep_ik_fail = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self.ep_collision = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self.last_ep_success = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)
        self.last_ep_cam_viol = torch.zeros(self.num_envs, dtype=torch.bool, device=self.device)

        # Precompute horizontal base rotation at SCAN_LEFT_RAD after first sim reset
        self._q_cut_start = torch.tensor(
            [
                math.radians(90.0),
                math.radians(0.0),
                math.radians(95.0),
                0.0,
                math.radians(15.0),
                math.radians(90.0),
            ],
            device=self.device,
            dtype=torch.float32,
        )

    def _setup_scene(self) -> None:
        self.robot = Articulation(self.cfg.robot_cfg)
        self.target_berry = RigidObject(self.cfg.target_berry_cfg)
        self.obs_berries = [RigidObject(_make_obs_berry_cfg(i)) for i in range(3)]

        # Bed visual/static collider
        bed_cfg = sim_utils.CuboidCfg(
            size=(1.10, 0.33, 0.21),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=True),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.82, 0.86, 0.80)),
        )
        bed_cfg.func("/World/envs/env_.*/Bed", bed_cfg, translation=(0.0, 0.885, BASE_Z_WORLD + 0.305))

        sim_utils.GroundPlaneCfg().func("/World/defaultGroundPlane", sim_utils.GroundPlaneCfg())
        self.scene.clone_environments(copy_from_source=False)

        self.scene.articulations["robot"] = self.robot
        self.scene.rigid_objects["target_berry"] = self.target_berry
        for i, ob in enumerate(self.obs_berries):
            self.scene.rigid_objects[f"obs_berry_{i}"] = ob

        light_cfg = sim_utils.DomeLightCfg(intensity=2000.0, color=(0.95, 0.95, 0.95))
        light_cfg.func("/World/Light", light_cfg)

    def _get_tcp_and_cam_base(self) -> Tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
        """Return (tcp_pos_base, tcp_yaw, cam_z_base) for all envs using real body poses."""
        ee_pose_w = self.robot.data.body_state_w[:, self.ee_body_idx, :7]
        lg_pos_w = self.robot.data.body_state_w[:, self.lg_body_idx, :3]
        rg_pos_w = self.robot.data.body_state_w[:, self.rg_body_idx, :3]
        cam_pos_w = self.robot.data.body_state_w[:, self.cam_body_idx, :3]
        base_origins = self.scene.env_origins + torch.tensor([0.0, 0.0, BASE_Z_WORLD], device=self.device)

        tcp_pos_base = 0.5 * (lg_pos_w + rg_pos_w) - base_origins
        cam_z_base = (cam_pos_w - base_origins)[:, 2]

        rot_mat = matrix_from_quat(ee_pose_w[:, 3:7])
        fwd = rot_mat[:, :, 2]  # local +Z forward
        tcp_yaw = torch.atan2(fwd[:, 1], fwd[:, 0])
        return tcp_pos_base, tcp_yaw, cam_z_base

    def _clip_workspace(self, pos: torch.Tensor) -> torch.Tensor:
        out = pos.clone()
        out[:, 2] = torch.clamp(out[:, 2], 0.05, 0.55)
        r_xy = torch.hypot(out[:, 0], out[:, 1]).clamp(min=1e-6)
        too_far = r_xy > 0.78
        too_near = r_xy < 0.32
        scale = torch.where(too_far, 0.78 / r_xy, torch.where(too_near, 0.32 / r_xy, torch.ones_like(r_xy)))
        out[:, 0] *= scale
        out[:, 1] *= scale

        in_bed_z = (out[:, 2] >= self.bed_min_base[2] - 0.02) & (out[:, 2] <= self.bed_max_base[2] + 0.02)
        in_bed_y = out[:, 1] > self.bed_min_base[1] - 0.015
        out[:, 1] = torch.where(in_bed_z & in_bed_y, self.bed_min_base[1] - 0.015, out[:, 1])
        return out

    def _pre_physics_step(self, actions: torch.Tensor) -> None:
        self.actions = torch.clamp(actions, -1.0, 1.0)
        delta_pos = self.actions[:, :3] * self.cfg.max_pos_step
        delta_yaw = self.actions[:, 3] * math.radians(self.cfg.max_yaw_step_deg)

        self.tcp_cmd_pos = self._clip_workspace(self.tcp_cmd_pos + delta_pos)
        self.tcp_cmd_yaw = torch.atan2(torch.sin(self.tcp_cmd_yaw + delta_yaw), torch.cos(self.tcp_cmd_yaw + delta_yaw))

        # Keep horizontal approach pitch/roll, rotate yaw around world Z
        yaw_quat = quat_from_euler_xyz(
            torch.zeros_like(self.tcp_cmd_yaw),
            torch.zeros_like(self.tcp_cmd_yaw),
            self.tcp_cmd_yaw - math.pi * 0.5,
        )
        cmd_quat = quat_mul(yaw_quat, self._base_quat_w)

        base_origins = self.scene.env_origins + torch.tensor([0.0, 0.0, BASE_Z_WORLD], device=self.device)
        # Convert TCP target back to link_6 target for DifferentialIK
        ee_cmd_pos_base = self.tcp_cmd_pos - quat_apply(cmd_quat, self._tcp_offset)
        ee_cmd_pos_w = ee_cmd_pos_base + base_origins

        ee_pose_w = self.robot.data.body_state_w[:, self.ee_body_idx, :7]
        jacobian = self.robot.root_physx_view.get_jacobians()[:, self.ee_jacobi_idx, :, self.arm_joint_ids]
        q_curr = self.robot.data.joint_pos[:, self.arm_joint_ids]

        self.diff_ik.set_command(torch.cat([ee_cmd_pos_w, cmd_quat], dim=-1))
        q_des = self.diff_ik.compute(ee_pose_w[:, :3], ee_pose_w[:, 3:7], jacobian, q_curr)

        # Check joint limit / NaN for IK fail
        nan_mask = torch.isnan(q_des).any(dim=-1)
        q_des = torch.where(nan_mask.unsqueeze(-1), q_curr, q_des)
        self.ep_ik_fail = nan_mask

        self.robot.set_joint_position_target(q_des, joint_ids=self.arm_joint_ids)
        finger_target = 1.15 if self.task_mode == "o3_retract" else 0.90
        self.robot.set_joint_position_target(
            torch.full((self.num_envs, 1), finger_target, device=self.device),
            joint_ids=self.finger_joint_ids,
        )

    def _apply_action(self) -> None:
        # Apply synthetic elastic stem spring-damper restoring forces to obstacle berries
        base_origins = self.scene.env_origins + torch.tensor([0.0, 0.0, BASE_Z_WORLD], device=self.device)
        for k, ob in enumerate(self.obs_berries):
            pos_base = ob.data.root_pos_w - base_origins
            vel_w = ob.data.root_lin_vel_w
            anchor = self.obs_anchors_base[:, k, :]
            force_w = -self.cfg.stem_stiffness * (pos_base - anchor) - self.cfg.stem_damping * vel_w
            torque_w = torch.zeros_like(force_w)
            ob.set_external_force_and_torque(force_w.unsqueeze(1), torque_w.unsqueeze(1))
            ob.write_data_to_sim()

        # In o3_retract, keep held berry attached to TCP
        if self.task_mode == "o3_retract":
            tcp_pos_base, _, _ = self._get_tcp_and_cam_base()
            berry_pose_w = torch.zeros((self.num_envs, 7), device=self.device)
            berry_pose_w[:, :3] = tcp_pos_base + base_origins
            berry_pose_w[:, 3] = 1.0
            self.target_berry.write_root_pose_to_sim(berry_pose_w)

    def _compute_geometry(self) -> Dict[str, torch.Tensor]:
        tcp_pos, tcp_yaw, cam_z = self._get_tcp_and_cam_base()
        base_origins = self.scene.env_origins + torch.tensor([0.0, 0.0, BASE_Z_WORLD], device=self.device)

        obs_pos = torch.stack([ob.data.root_pos_w - base_origins for ob in self.obs_berries], dim=1)  # (N, 3, 3)
        obs_to_tcp = obs_pos - tcp_pos.unsqueeze(1)
        d_obs_tcp = torch.linalg.norm(obs_to_tcp, dim=-1) - (0.018 + 0.020)  # surface clearance approx
        # Sort 3 obstacles by surface distance
        d_sorted, sort_idx = torch.sort(d_obs_tcp, dim=-1)
        obs_rel_sorted = torch.gather(obs_to_tcp, 1, sort_idx.unsqueeze(-1).expand(-1, -1, 3))

        # Obstacle-to-target distance (for O1 Push-Aside)
        d_obs_target = torch.linalg.norm(obs_pos - self.target_base.unsqueeze(1), dim=-1)
        min_obs_to_target = torch.min(d_obs_target, dim=-1).values

        # Goal relative vector
        goal_pos = self.safe_retract_goal.unsqueeze(0).expand(self.num_envs, 3) if self.task_mode == "o3_retract" else self.target_base
        rel_goal = goal_pos - tcp_pos
        yaw_err = torch.atan2(torch.sin(self.target_yaw - tcp_yaw), torch.cos(self.target_yaw - tcp_yaw))

        cam_clear = cam_z - tcp_pos[:, 2]
        in_safe_zone = (tcp_pos[:, 1] <= self.bed_min_base[1] - 0.15) & (tcp_pos[:, 2] >= 0.20)
        target_dist = torch.linalg.norm(self.target_base - tcp_pos, dim=-1)

        return {
            "tcp_pos": tcp_pos,
            "rel_goal": rel_goal,
            "yaw_err": yaw_err,
            "obs_rel_sorted": obs_rel_sorted,
            "d_sorted": d_sorted,
            "min_obs_to_target": min_obs_to_target,
            "cam_clear": cam_clear,
            "in_safe_zone": in_safe_zone,
            "target_dist": target_dist,
        }

    def _get_observations(self) -> Dict[str, torch.Tensor]:
        g = self._compute_geometry()
        q = self.robot.data.joint_pos[:, self.arm_joint_ids]
        dq = self.robot.data.joint_vel[:, self.arm_joint_ids]
        is_hold = torch.ones((self.num_envs, 1), device=self.device) if self.task_mode == "o3_retract" else torch.zeros((self.num_envs, 1), device=self.device)

        obs_flat = torch.cat([g["obs_rel_sorted"], g["d_sorted"].unsqueeze(-1)], dim=-1).reshape(self.num_envs, 12)
        cam_norm = torch.clamp(g["cam_clear"] / 0.10, -1.0, 1.0).unsqueeze(-1)
        flag = g["in_safe_zone"].float().unsqueeze(-1) if self.task_mode == "o3_retract" else torch.clamp(1.0 - g["min_obs_to_target"] / 0.05, 0.0, 1.0).unsqueeze(-1)

        obs = torch.cat(
            [
                q / math.pi,
                torch.clamp(dq / 3.0, -1.0, 1.0),
                g["rel_goal"],
                torch.sin(g["yaw_err"]).unsqueeze(-1),
                torch.cos(g["yaw_err"]).unsqueeze(-1),
                obs_flat,
                self.prev_actions,
                is_hold,
                cam_norm,
                flag,
            ],
            dim=-1,
        )
        self.prev_actions = self.actions.clone()
        return {"policy": torch.clamp(obs, -10.0, 10.0)}

    def _get_rewards(self) -> torch.Tensor:
        g = self._compute_geometry()
        dq = self.robot.data.joint_vel[:, self.arm_joint_ids]
        dq_norm = torch.linalg.norm(dq, dim=-1)

        cam_viol = g["cam_clear"] < self.cfg.min_camera_above_m
        self.ep_cam_viol = cam_viol

        r_smooth = -0.01 * torch.sum((self.actions - self.prev_actions) ** 2, dim=-1)
        r_time = torch.full((self.num_envs,), -0.02, device=self.device)
        r_gentle = -0.05 * torch.clamp(dq_norm - 0.8, min=0.0)
        r_cam = torch.where(cam_viol, -10.0, 0.0)
        r_ik = torch.where(self.ep_ik_fail, -5.0, 0.0)

        if self.task_mode == "o1_push":
            # Reward increasing distance of obstacle berries away from target berry
            d_clear = g["min_obs_to_target"]
            r_prog = 10.0 * torch.clamp(d_clear - self.prev_clear_dist, -0.02, 0.02)
            self.prev_clear_dist = d_clear.clone()

            r_yaw = -0.05 * torch.clamp(torch.abs(g["yaw_err"]) / (math.pi * 0.5), max=1.0)
            # Penalize hitting target berry directly during push-aside
            hit_target = g["target_dist"] < 0.028
            r_target_pen = torch.where(hit_target, -1.0, 0.0)

            succ = (d_clear >= 0.042) & (torch.abs(g["yaw_err"]) <= math.radians(10.0)) & (~cam_viol)
            self.ep_success = succ
            r_succ = torch.where(succ, 10.0, 0.0)
            return r_prog + r_yaw + r_target_pen + r_smooth + r_time + r_gentle + r_cam + r_ik + r_succ

        # o3_retract: reward moving out toward safe zone without hitting obstacles
        y_curr = g["tcp_pos"][:, 1]
        r_prog = 20.0 * torch.clamp(self.prev_y_base - y_curr, -0.02, 0.02)
        self.prev_y_base = y_curr.clone()

        has_contact = g["d_sorted"][:, 0] < 0.0
        self.ep_collision = has_contact
        r_contact = torch.where(has_contact, -1.5, 0.0)

        succ = g["in_safe_zone"] & (~cam_viol)
        self.ep_success = succ
        r_succ = torch.where(succ, 10.0, 0.0)
        return r_prog + r_contact + r_smooth + r_time + r_gentle + r_cam + r_ik + r_succ

    def _get_dones(self) -> Tuple[torch.Tensor, torch.Tensor]:
        self.last_ep_success = self.ep_success.clone()
        self.last_ep_cam_viol = self.ep_cam_viol.clone()
        terminated = self.ep_success | self.ep_cam_viol | self.ep_ik_fail
        truncated = self.episode_length_buf >= self.max_episode_length - 1
        return terminated, truncated

    def _reset_idx(self, env_ids: torch.Tensor | None) -> None:
        if env_ids is None:
            env_ids = torch.arange(self.num_envs, device=self.device)
        super()._reset_idx(env_ids)

        n = len(env_ids)
        base_origins = self.scene.env_origins[env_ids] + torch.tensor([0.0, 0.0, BASE_Z_WORLD], device=self.device)

        # Reset robot arm joints: o3_retract starts extended inside bed (y ~ 0.65m), o1_push starts at scan pose
        q_base = self._q_cut_start if self.task_mode == "o3_retract" else self._q_scan
        q_init = q_base.unsqueeze(0).repeat(n, 1) + (torch.rand((n, 6), device=self.device) - 0.5) * 0.06
        joint_pos = self.robot.data.default_joint_pos[env_ids].clone()
        joint_vel = torch.zeros_like(self.robot.data.joint_vel[env_ids])
        joint_pos[:, self.arm_joint_ids] = q_init
        joint_pos[:, self.finger_joint_ids] = 1.15 if self.task_mode == "o3_retract" else 0.90
        self.robot.write_joint_state_to_sim(joint_pos, joint_vel, None, env_ids)

        # Sample target berry in valid workspace
        tx = (torch.rand(n, device=self.device) - 0.5) * 0.36  # [-0.18, 0.18]
        ty = (0.62 + torch.rand(n, device=self.device) * 0.08) if self.task_mode == "o3_retract" else (0.52 + torch.rand(n, device=self.device) * 0.14)
        tz = 0.20 + torch.rand(n, device=self.device) * 0.14   # [0.20, 0.34]
        self.target_base[env_ids] = torch.stack([tx, ty, tz], dim=-1)
        self.target_yaw[env_ids] = math.pi * 0.5 + (torch.rand(n, device=self.device) - 0.5) * 0.35

        # Write target berry pose
        t_pose = torch.zeros((n, 7), device=self.device)
        t_pose[:, :3] = self.target_base[env_ids] + base_origins
        t_pose[:, 3] = 1.0
        self.target_berry.write_root_pose_to_sim(t_pose, env_ids)

        # Sample 3 obstacle berries (obs_0 occluding front/side for O1)
        for k, ob in enumerate(self.obs_berries):
            if k == 0 and self.task_mode == "o1_push":
                ox = tx + (torch.rand(n, device=self.device) - 0.5) * 0.025
                oy = ty - (0.015 + torch.rand(n, device=self.device) * 0.015)
                oz = tz + (torch.rand(n, device=self.device) - 0.5) * 0.020
            else:
                ox = tx + (torch.rand(n, device=self.device) - 0.5) * 0.14
                oy = ty + (torch.rand(n, device=self.device) - 0.5) * 0.06
                oz = tz + (torch.rand(n, device=self.device) - 0.5) * 0.10
            anchor = torch.stack([ox, oy, oz], dim=-1)
            self.obs_anchors_base[env_ids, k, :] = anchor
            o_pose = torch.zeros((n, 7), device=self.device)
            o_pose[:, :3] = anchor + base_origins
            o_pose[:, 3] = 1.0
            ob.write_root_state_to_sim(torch.cat([o_pose, torch.zeros((n, 6), device=self.device)], dim=-1), env_ids)

        # Initialize TCP command pose
        if self.task_mode == "o1_push":
            # Pre-approach 10 cm in front of target
            self.tcp_cmd_pos[env_ids] = self.target_base[env_ids] + torch.tensor([0.0, -0.10, 0.0], device=self.device)
        else:
            # o3_retract starts right at cut position
            self.tcp_cmd_pos[env_ids] = self.target_base[env_ids].clone()
        self.tcp_cmd_yaw[env_ids] = self.target_yaw[env_ids].clone()

        self.prev_actions[env_ids] = 0.0
        self.actions[env_ids] = 0.0
        self.ep_success[env_ids] = False
        self.ep_cam_viol[env_ids] = False
        self.ep_ik_fail[env_ids] = False
        self.ep_collision[env_ids] = False

        obs_pos0 = self.obs_anchors_base[env_ids]
        d0 = torch.linalg.norm(obs_pos0 - self.target_base[env_ids].unsqueeze(1), dim=-1)
        self.prev_clear_dist[env_ids] = torch.min(d0, dim=-1).values
        self.prev_y_base[env_ids] = self.tcp_cmd_pos[env_ids, 1]
