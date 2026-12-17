"""딸기 수확 HRL DirectRLEnv. mode = observe|push|approach|retract|oc (Isaac Lab 2.3 계열, Isaac Sim 5.1.0).

계산 로직은 hrl_harvest/env_logic.py(순수 torch, 테스트됨)에 있고, 여기서는 시뮬레이션 상태를 그 함수들에 연결한다.
좌표: 로봇 베이스 = 환경 원점(회전 없음) 이라고 보고 위치는 모두 환경 기준(월드 - env_origin)으로 다룬다.
행동 [N,5] = (Δx,Δy,Δz,Δyaw,trigger) ∈ [-1,1] → TCP 목표 → link_6 목표 → DifferentialIK → 팔 관절 목표.
관측 [N,40] 인덱스 맵은 env_logic 모듈 docstring.

oc 모드 계약 (Task 10 러너):
  - 러너가 고른 옵션의 actor 로 낮은 수준 행동을 만들어 step(action) 에 넘기고, 고른 옵션을
    set_active_option(idx) (SELECTABLE 순서 observe=0, push=1, approach=2) 로 알려 준다. pure 모드에서는 무시된다.
  - extras["decision_needed"] [N] bool: 이번에 돌려준 관측에서 상위 정책이 옵션을 골라야 함
    (리셋 직후, named: observe 촬영·push 통로 비움, 절단 실패, pure: 절단 성공·실패).
  - extras["env_controlled"] [N] bool: 다음 스텝 행동을 환경이 덮어씀 (절단 스크립트 중 정지, named 의 자동 회수).
  - 보상 = 종료 스텝에만 reward_high(harvest_success) (성공 0 / 실패 -1). 옵션 호출 비용은 러너가 더한다.
절단(cut_simplified): 조인트를 끊는 대신 과실을 "파지 중" 논리 상태로 두고, 매 물리 스텝 목표 체인의 루트를
  옮겨 과실 바디가 TCP 에 오게 한다 (체인 관절은 0 자세로 덮어씀). 낙하는 모델링하지 않는다 (dropped=False).
"""
from __future__ import annotations

import os
from collections.abc import Sequence
from pathlib import Path

import numpy as np
import torch

import isaaclab.sim as sim_utils
from isaaclab.controllers import DifferentialIKController, DifferentialIKControllerCfg
from isaaclab.envs import DirectRLEnv, DirectRLEnvCfg
from isaaclab.utils import configclass

from envs.scene_cfg import BED_FRONT_X, BED_TOP_Z, CHAIN_ANCHOR, OBSTACLE_SPACING_Y, PARKED_X, PARKED_Z, HarvestSceneCfg
from hrl_harvest import env_logic as L
from hrl_harvest.berry_chain_params import chain_direction, tilt_quat_wxyz
from hrl_harvest.config import Option, load_config
from hrl_harvest.geometry import corridor_occupancy, observe_violations, occlusion_grade
from hrl_harvest.rewards import (OPTION_CALL_COST, camera_below_penalty, reward_approach, reward_high, reward_observe,
                                 reward_push, reward_retract)
from hrl_harvest.vg import SKIP, rule_option
from strawberry_harvest.m0609_kinematics import (ARM_JOINTS, DEFAULT_WARM_START_RAD, GRIPPER_JOINT, M0609Kinematics,
                                                 build_horizontal_approach_quat)
from strawberry_zone_harvest_v2.zone_config import roll_about_tool_z

MODES = ("observe", "push", "approach", "retract", "oc")
TCP_OFFSET = 0.244                            # link_6 → 그리퍼 중심 (m0609_kinematics)
CAM_OFFSET = (-0.0115, 0.0450, 0.0526)        # link_6 → D455 컬러 카메라 실측값 (m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd)
HARVEST_ROLL_DEG = 0.0                        # 카메라(angle_bracket)와 칼날(blade)이 모두 스펀지(grip_pad) 위쪽에 위치하도록 0° 유지


@configclass
class HarvestEnvCfg(DirectRLEnvCfg):
    mode: str = "approach"
    num_envs: int = 256
    env_spacing: float = 4.0                  # 주차 장애물 체인(x=-1.5 m)보다 넉넉히
    decimation: int = 4
    episode_length_s: float = 8.0
    action_space: int = 5
    observation_space: int = 40
    state_space: int = 0
    sim: sim_utils.SimulationCfg = sim_utils.SimulationCfg(dt=1.0 / 120.0, render_interval=4)
    scene: HarvestSceneCfg | None = None      # __post_init__ 에서 생성 (체인 USD 필요 → import 시 만들지 않음)
    grade_curriculum: tuple = (0, 1, 2, 3)    # 사용할 가림 등급
    start_spread_m: float = 0.02              # 시작 위치 범위 (커리큘럼: 러너가 키운다, 다음 리셋부터 적용)
    cut_simplified: bool = True
    auto_retract: bool = True                 # oc: True = named(고정 회수 자동), False = pure(전 주기 학습)
    shared_dir: str | None = None             # 회수 actor 경로, None 이면 $RL_SHARED_DIR
    # ---- 제안값 ----
    action_pos_scale: float = 0.01            # m / 스텝
    action_yaw_scale: float = 0.05            # rad / 스텝
    snapshot_sigma_m: float = 0.005
    snapshot_dropout: float = 0.1
    obstacle_radius_m: float = 0.015          # 배치·통로 점유·시선 계산용 과실 반지름
    target_y_range: tuple = (-0.15, 0.15)
    half_fov_rad: float = 0.30                # D455 컬러 수직 FOV 42° 의 반 - 여유 (실측 필요)
    contact_dist_m: float = 0.02              # 접촉 근사: TCP-과실 거리
    safe_zone_margin_m: float = 0.15
    observe_step_cost: float = 0.01
    camera_below_penalty: float = 5.0
    cut_timeout_s: float = 1.0
    retract_start_spread_m: float = 0.005
    ik_seed_deg: tuple = (-2.3, -26.7, 139.3, -6.1, -22.7, 95.6)

    def __post_init__(self):
        if self.mode not in MODES:
            raise ValueError(f"mode 는 {MODES} 중 하나: {self.mode}")
        if self.scene is None:
            self.scene = HarvestSceneCfg(num_envs=self.num_envs, env_spacing=self.env_spacing)


@configclass
class HarvestObserveEnvCfg(HarvestEnvCfg):
    mode: str = "observe"
    episode_length_s: float = 6.0


@configclass
class HarvestPushEnvCfg(HarvestEnvCfg):
    mode: str = "push"
    grade_curriculum: tuple = (2, 3)


@configclass
class HarvestApproachEnvCfg(HarvestEnvCfg):
    mode: str = "approach"
    grade_curriculum: tuple = (0, 1)


@configclass
class HarvestRetractEnvCfg(HarvestEnvCfg):
    mode: str = "retract"
    episode_length_s: float = 6.0
    grade_curriculum: tuple = (0, 1)


@configclass
class HarvestOCEnvCfg(HarvestEnvCfg):
    mode: str = "oc"
    episode_length_s: float = 30.0


def _f(x, dev):
    return torch.as_tensor(x, dtype=torch.float32, device=dev)


class HarvestEnv(DirectRLEnv):
    cfg: HarvestEnvCfg

    def __init__(self, cfg: HarvestEnvCfg, render_mode: str | None = None, **kwargs):
        self.hrl = load_config()
        self.k = self.hrl.obs_obstacles_k
        super().__init__(cfg, render_mode, **kwargs)
        n, dev, k = self.num_envs, self.device, self.k
        self.arm_ids = self.robot.find_joints(ARM_JOINTS, preserve_order=True)[0]
        self.grip_id = self.robot.find_joints(GRIPPER_JOINT)[0]
        self.link6 = self.robot.find_bodies("link_6")[0][0]
        self.jac_idx = self.link6 - 1  # TODO(verify-isaaclab): 고정 베이스 자코비안은 루트 바디가 빠져 인덱스 -1
        self.t_fruit = self.target.find_bodies("fruit")[0][0]
        self.o_fruit = [o.find_bodies("fruit")[0][0] for o in self.obstacles]
        self.ik = DifferentialIKController(
            DifferentialIKControllerCfg(command_type="pose", use_relative_mode=False, ik_method="dls"),
            num_envs=n, device=dev)
        self.kin = M0609Kinematics()
        self.gen = torch.Generator(device=dev)
        self.gen.manual_seed(int(cfg.seed) if cfg.seed is not None else 0)
        self.corr_r = self.hrl.nipper_half_width + self.hrl.corridor_margin
        self.t_off, self.o_off, self.t_quat, self.o_quat = self._read_fruit_offsets()
        z3 = lambda *s: torch.zeros(*s, device=dev)  # noqa: E731
        zb = lambda *s: torch.zeros(*s, dtype=torch.bool, device=dev)  # noqa: E731
        self.act, self.q_des = z3(n, 5), self.robot.data.default_joint_pos[:, self.arm_ids].clone()
        self.grip_tgt = torch.full((n,), self.hrl.nipper_open_rad, device=dev)
        self.snap_pos, self.snap_valid, self.snap_age = z3(n, k, 3), zb(n, k), z3(n)
        self.obst_act, self.held, self.kin_ok = zb(n, k), zb(n), torch.ones(n, dtype=torch.bool, device=dev)
        self.grasp_cmd, self.grade0 = z3(n, 3), torch.zeros(n, dtype=torch.long, device=dev)
        self.phase = torch.full((n,), L.OC_HIGH, dtype=torch.long, device=dev)
        self.active = torch.full((n,), -1, dtype=torch.long, device=dev)
        self.opt_call_pen = z3(n)
        self.just_reset, self.dec, self.pushed = torch.ones(n, dtype=torch.bool, device=dev), zb(n), zb(n)
        self.ep_success = zb(n)
        self.cut = L.CutScript(n, dev, self.hrl, cfg.cut_timeout_s)
        self.obs_last = z3(n, L.OBS_DIM)
        self.retract_actor = None
        if cfg.mode == "oc" and cfg.auto_retract:
            from hrl_harvest.ppoc import load_option_actor
            shared = cfg.shared_dir or os.environ.get("RL_SHARED_DIR")
            if not shared:
                raise RuntimeError("named OC 모드는 RL_SHARED_DIR (또는 cfg.shared_dir) 가 필요합니다")
            self.retract_actor = load_option_actor(Path(shared), Option.RETRACT, L.OBS_DIM, 5).to(dev).eval()
        self.extras.update(self._oc_extras_default())

    # ------------------------------------------------------------------ 씬
    def _setup_scene(self):
        # TODO(verify-isaaclab): cfg.scene 에 정의된 엔티티를 InteractiveScene 이 이미 만들고 복제했는지, 키 이름
        self.robot = self.scene["robot"]
        self.target = self.scene["target_chain"]
        self.obstacles = [self.scene[f"obstacle_{i}"] for i in range(self.k)]

    def _read_fruit_offsets(self):
        """체인 USD 의 hrl:* 속성 → 고정점에서 과실 바디까지 오프셋 (berry_chain.write_chain_usd 와 같은 식)."""
        import omni.usd  # TODO(verify-isaaclab): MultiUsdFileCfg 로 참조된 /Chain 루트 속성이 스폰 프림에 보이는지

        stage = omni.usd.get_context().get_stage()
        names = ["TargetChain"] + [f"Obstacle_{i}" for i in range(self.k)]
        off = np.zeros((self.num_envs, len(names), 3))
        quats = np.zeros((self.num_envs, len(names), 4))
        for e in range(self.num_envs):
            for j, nm in enumerate(names):
                p = stage.GetPrimAtPath(f"/World/envs/env_{e}/{nm}")
                a = {x: p.GetAttribute(f"hrl:{x}").Get() for x in
                     ("stem_length", "tilt_deg", "tilt_azimuth_deg", "fruit_length")}
                if any(v is None for v in a.values()):
                    raise RuntimeError(f"체인 속성(hrl:*) 없음: {p.GetPath()} — envs/berry_chain.py --build 결과인지 확인")
                d = chain_direction(a["tilt_deg"], a["tilt_azimuth_deg"])
                off[e, j] = d * (a["stem_length"] + 0.5 * a["fruit_length"])
                quats[e, j] = tilt_quat_wxyz(a["tilt_deg"], a["tilt_azimuth_deg"])
        off = _f(off, self.device)
        quats = _f(quats, self.device)
        return off[:, 0], off[:, 1:], quats[:, 0], quats[:, 1:]

    # ------------------------------------------------------------------ 상태
    def set_active_option(self, option_idx: torch.Tensor):
        """oc 모드에서 러너가 고른 옵션 (SELECTABLE 순서: observe=0, push=1, approach=2) [N] 또는 스칼라."""
        new_opt = torch.as_tensor(option_idx, device=self.device).long().expand(self.num_envs)
        switched = (self.phase == L.OC_HIGH) & (new_opt != self.active)
        costs = torch.tensor(
            [OPTION_CALL_COST["observe"], OPTION_CALL_COST["push"], OPTION_CALL_COST["approach"]],
            dtype=torch.float32,
            device=self.device,
        )
        valid_idx = new_opt.clamp(0, 2)
        self.opt_call_pen = torch.where(switched & (new_opt >= 0) & (new_opt <= 2), costs[valid_idx], torch.zeros_like(self.opt_call_pen))
        self.active[:] = new_opt

    def _state(self):
        org = self.scene.env_origins
        d = self.robot.data
        l6p = d.body_pos_w[:, self.link6] - org
        l6q = d.body_quat_w[:, self.link6]
        grip, cam, fwd, yaw = L.tool_frame(l6p, l6q, TCP_OFFSET, CAM_OFFSET)
        tgt = self.target.data.body_pos_w[:, self.t_fruit] - org
        tgt = torch.where(self.just_reset[:, None], self.grasp_cmd, tgt)  # 리셋 직후 바디 위치는 아직 갱신 전
        obst = torch.stack([o.data.body_pos_w[:, i] - org for o, i in zip(self.obstacles, self.o_fruit)], 1)
        adir = torch.nn.functional.normalize(tgt * _f([1.0, 1.0, 0.0], self.device), dim=-1)
        yaw_err = L.wrap_angle(yaw - torch.atan2(adir[:, 1], adir[:, 0]))
        return dict(l6p=l6p, l6q=l6q, grip=grip, cam=cam, fwd=fwd, yaw=yaw, tgt=tgt, obst=obst, adir=adir,
                    pre=tgt - self.hrl.pre_approach_dist * adir, yaw_err=yaw_err,
                    dist=torch.linalg.norm(grip - tgt, dim=-1), cam_above=cam[:, 2] - grip[:, 2],
                    speed=torch.linalg.norm(d.body_lin_vel_w[:, self.link6], dim=-1))

    # ------------------------------------------------------------------ 행동
    def _pre_physics_step(self, actions: torch.Tensor):
        a = actions.clamp(-1.0, 1.0).clone()
        if self.cfg.mode == "oc":
            if self.retract_actor is not None:
                with torch.no_grad():
                    a = torch.where((self.phase == L.OC_RETRACT)[:, None], self.retract_actor(self.obs_last).clamp(-1, 1), a)
            a = torch.where((self.phase == L.OC_CUT)[:, None], torch.zeros_like(a), a)
        self.act = a
        s = self._state()
        pos_t, quat_t = L.ee_targets_from_action(a, s["l6p"], s["l6q"], self.cfg.action_pos_scale,
                                                 self.cfg.action_yaw_scale, TCP_OFFSET)
        self.ik.set_command(torch.cat([pos_t, quat_t], -1))
        # TODO(verify-isaaclab): get_jacobians() 는 월드 프레임; 베이스 회전이 없으므로 베이스 프레임과 같다고 봄
        jac = self.robot.root_physx_view.get_jacobians()[:, self.jac_idx, :, self.arm_ids]
        self.q_des = self.ik.compute(s["l6p"], s["l6q"], jac, self.robot.data.joint_pos[:, self.arm_ids])

    def _apply_action(self):
        self.robot.set_joint_position_target(self.q_des, joint_ids=self.arm_ids)
        self.robot.set_joint_position_target(self.grip_tgt[:, None], joint_ids=self.grip_id)
        if self.held.any():
            self._attach_fruit(self.held.nonzero(as_tuple=False).squeeze(-1))

    def _attach_fruit(self, ids):
        """파지 중 과실을 TCP 에 붙인다: 체인 루트를 (TCP - 고정점→과실 오프셋) 으로 순간이동, 체인 관절 0."""
        d = self.robot.data
        l6p, l6q = d.body_pos_w[ids, self.link6], d.body_quat_w[ids, self.link6]
        grip = L.tool_frame(l6p, l6q, TCP_OFFSET, CAM_OFFSET)[0]
        pose = torch.cat([grip - self.t_off[ids], self.t_quat[ids]], -1)
        # TODO(verify-isaaclab): 고정 루트 아티큘레이션에 write_root_pose_to_sim 이 매 스텝 순간이동으로 동작하는지
        self.target.write_root_pose_to_sim(pose, env_ids=ids)
        jz = torch.zeros_like(self.target.data.joint_pos[ids])
        self.target.write_joint_state_to_sim(jz, jz, env_ids=ids)

    # ------------------------------------------------------------------ 종료·이벤트
    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        c, h, mode = self.cfg, self.hrl, self.cfg.mode
        s = self.st = self._state()
        self.snap_age += self.step_dt
        named = c.auto_retract
        high = self.phase == L.OC_HIGH
        trig = self.act[:, 4] > 0.0
        if mode == "observe":
            captured = trig
        elif mode == "oc":
            captured = trig & high & ((self.active == L.IDX_OBSERVE) if named else True)
        else:
            captured = torch.zeros_like(trig)
        los = corridor_occupancy(s["cam"], s["tgt"], s["obst"], c.obstacle_radius_m, self.obst_act, 1e-3) > 0.0
        lim = self.robot.data.soft_joint_pos_limits[:, self.arm_ids]
        q = self.robot.data.joint_pos[:, self.arm_ids]
        kin_bad = ((q < lim[..., 0] + 0.02) | (q > lim[..., 1] - 0.02)).any(-1)
        self.viol = observe_violations(s["cam"], s["fwd"], s["tgt"], s["speed"], s["cam_above"], los, kin_bad,
                                       c.half_fov_rad, h)
        self.captured = captured
        good = captured & (self.viol == 0)
        self.snap_pos, self.snap_valid, self.snap_age = L.update_snapshot(
            self.snap_pos, self.snap_valid, self.snap_age, s["obst"], self.obst_act, good,
            c.snapshot_sigma_m, c.snapshot_dropout, self.gen)
        self.obs_err = L.snapshot_error(self.snap_pos, self.snap_valid, s["obst"], self.obst_act, s["tgt"], h.roi_radius)
        occ = corridor_occupancy(s["pre"], s["tgt"], s["obst"], c.obstacle_radius_m, self.obst_act, self.corr_r)
        push_clear = occ <= 0.0
        appr = L.approach_success(s["dist"], s["yaw_err"], h)
        self.cam_below = s["cam_above"] < h.min_camera_above
        safe = L.in_safe_zone(s["tgt"], self.held, BED_FRONT_X, c.safe_zone_margin_m)
        opt_ok = torch.zeros_like(trig)
        if mode == "oc":
            self.pushed |= high & (self.active == L.IDX_PUSH)
            self.pushed &= ~good
            tgt, cut_done, cut_fail = self.cut.step(self.robot.data.joint_pos[:, self.grip_id[0]], self.step_dt)
            self.phase, self.dec, start = L.oc_transition(
                self.phase, named=named, active=self.active, approach_ok=appr & ~self.held, captured=captured,
                push_clear=push_clear, cut_done=cut_done, cut_failed=cut_fail)
            self.cut.start(start)
            if cut_fail.any():
                self.cut.reset(cut_fail.nonzero(as_tuple=False).squeeze(-1))
            self.held |= cut_done
            self.grip_tgt = torch.where(start, torch.full_like(tgt, h.pregrasp_rad), tgt)
            if named:
                a = self.active
                opt_ok = high & (((a == L.IDX_OBSERVE) & good) | ((a == L.IDX_PUSH) & push_clear) | start)
            success = safe
        else:
            success = {"observe": good, "push": push_clear, "approach": appr, "retract": safe}[mode]
            opt_ok = success
        terminated = (captured if mode == "observe" else success) | self.cam_below
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        self.success, self.ended = success, terminated | time_out
        self.ep_success |= success
        self.extras["option_success"] = opt_ok
        self.extras["harvest_success"] = success if mode in ("oc", "retract") else torch.zeros_like(success)
        self.extras["grade"] = self.grade0.clone()
        return terminated, time_out

    # ------------------------------------------------------------------ 보상
    def _get_rewards(self) -> torch.Tensor:
        c, h, s, mode = self.cfg, self.hrl, self.st, self.cfg.mode
        pen = camera_below_penalty(s["cam_above"], h, c.camera_below_penalty)[0]
        gap = torch.linalg.norm(s["obst"] - s["grip"][:, None], dim=-1)
        gap = torch.where(self.obst_act, gap, torch.full_like(gap, 1e3)).min(-1).values
        neighbor = gap < c.contact_dist_m
        if mode == "observe":
            r = reward_observe(self.captured, self.viol, c.observe_step_cost, self.obs_err)
        elif mode == "push":
            od = torch.linalg.norm(s["obst"] - s["tgt"][:, None], dim=-1)
            od = torch.where(self.obst_act, od, torch.full_like(od, 1e3)).min(-1).values
            occ = corridor_occupancy(s["pre"], s["tgt"], s["obst"], c.obstacle_radius_m, self.obst_act, self.corr_r)
            r = reward_push(od, s["yaw_err"], s["dist"] < c.contact_dist_m, h, occupancy=occ)
        elif mode == "approach":
            r = reward_approach(s["grip"], s["tgt"], s["yaw_err"], neighbor, h)
        elif mode == "retract":
            dist_to_safe = (s["tgt"][:, 0] - (BED_FRONT_X - c.safe_zone_margin_m)).clamp(min=0.0)
            r = reward_retract(self.success, torch.zeros_like(self.success), neighbor, dist_to_safe=dist_to_safe)
        else:  # oc: 매 스텝 소량 시간 비용 + 옵션 호출 비용 + 카메라 위반 벌점 + 종료 보상
            call_pen = self.opt_call_pen.clone()
            self.opt_call_pen.zero_()
            step_r = torch.full_like(pen, -0.005) - call_pen - pen
            end_r = reward_high(self.success).to(pen.device) - call_pen - pen
            return torch.where(self.ended, end_r, step_r)
        return r.to(pen.dtype) - pen

    # ------------------------------------------------------------------ 관측
    def _get_observations(self) -> dict:
        s = self._state()
        d = self.robot.data
        obs = L.assemble_obs(d.joint_pos[:, self.arm_ids], d.joint_vel[:, self.arm_ids], s["grip"], s["yaw"],
                             d.joint_pos[:, self.grip_id[0]], s["tgt"], self.snap_pos, self.snap_valid,
                             self.snap_age, s["cam_above"], self.held, self.hrl.min_camera_above)
        self.obs_last = obs
        if self.cfg.mode == "oc":
            self.extras["decision_needed"] = self.dec | self.just_reset
            self.extras["env_controlled"] = self.phase != L.OC_HIGH
            self.extras["rule_option"] = self._rule_option(s)
        self.just_reset[:] = False
        self.dec[:] = False
        return {"policy": obs}

    def _rule_option(self, s):
        """VG 규칙 옵션 (SELECTABLE 인덱스, SKIP = -1). 가림 등급은 현재 스냅샷 기준."""
        occ = corridor_occupancy(s["pre"], s["tgt"], self.snap_pos, self.cfg.obstacle_radius_m, self.snap_valid, self.corr_r)
        rule = rule_option(self.kin_ok, occlusion_grade(occ, self.hrl.grade_bounds), self.pushed)
        idx = {SKIP: -1, Option.OBSERVE: L.IDX_OBSERVE, Option.PUSH: L.IDX_PUSH, Option.APPROACH: L.IDX_APPROACH}
        return torch.tensor([idx[r] for r in rule], dtype=torch.long, device=self.device)

    def _oc_extras_default(self):
        n, dev = self.num_envs, self.device
        zb = torch.zeros(n, dtype=torch.bool, device=dev)
        out = {"option_success": zb.clone(), "harvest_success": zb.clone(), "grade": self.grade0.clone()}
        if self.cfg.mode == "oc":
            out.update(decision_needed=torch.ones_like(zb), env_controlled=zb.clone(),
                       rule_option=torch.full((n,), L.IDX_APPROACH, dtype=torch.long, device=dev))
        return out

    # ------------------------------------------------------------------ 리셋
    def _reset_idx(self, env_ids: Sequence[int] | None):
        if env_ids is None:
            env_ids = self.robot._ALL_INDICES
        ids = torch.as_tensor(env_ids, device=self.device, dtype=torch.long)
        if hasattr(self, "ep_success"):
            self.extras["log"] = {"Episode/success": self.ep_success[ids].float().mean().item(),
                                  "Episode/grade": self.grade0[ids].float().mean().item()}
        super()._reset_idx(ids)
        c, h, n, dev, k = self.cfg, self.hrl, len(ids), self.device, self.k
        org = self.scene.env_origins[ids]
        quat_id = _f([1.0, 0.0, 0.0, 0.0], dev).expand(n, 4)
        # 목표 체인: 고정점 x·z 고정, y 랜덤
        y = c.target_y_range[0] + (c.target_y_range[1] - c.target_y_range[0]) * torch.rand(n, generator=self.gen, device=dev)
        anchor = torch.stack([torch.full_like(y, CHAIN_ANCHOR[0]), y, torch.full_like(y, BED_TOP_Z)], -1)
        grasp = anchor + self.t_off[ids]
        adir = torch.nn.functional.normalize(grasp * _f([1.0, 1.0, 0.0], dev), dim=-1)
        pre = grasp - h.pre_approach_dist * adir
        grades = L.sample_grades(n, c.grade_curriculum, self.gen, dev)
        opos, oact = L.obstacle_layout(grasp, pre, grades, k, self.corr_r, c.obstacle_radius_m, self.gen)
        self.grade0[ids] = occlusion_grade(corridor_occupancy(pre, grasp, opos, c.obstacle_radius_m, oact, self.corr_r),
                                           h.grade_bounds)
        # TODO(verify-isaaclab): 고정 루트 체인을 write_root_pose_to_sim 으로 옮기면 고정점이 실제로 옮겨지는지 (Task 8)
        self._place_chain(self.target, ids, anchor + org, self.t_quat[ids])
        for j, o in enumerate(self.obstacles):
            park = _f([PARKED_X, OBSTACLE_SPACING_Y * 2.5 * (j - 0.5 * (k - 1)), PARKED_Z], dev).expand(n, 3)
            a = torch.where(oact[:, j, None], opos[:, j] - self.o_off[ids, j], park)
            self._place_chain(o, ids, a + org, self.o_quat[ids, j])
        # 로봇: 시작 TCP 점에서 카메라-위 접근 자세로 IK (numpy, CPU)
        if c.mode == "retract":
            start = L.sample_start_points(grasp, adir, 0.0, c.retract_start_spread_m, self.gen)
        else:
            start = L.sample_start_points(grasp, adir, h.pre_approach_dist, c.start_spread_m, self.gen)
        q, ok = self._ik_batch(start.cpu().numpy(), grasp.cpu().numpy())
        jp = self.robot.data.default_joint_pos[ids].clone()
        jp[:, self.arm_ids] = _f(q, dev)
        g0 = h.cut_rad if c.mode == "retract" else h.nipper_open_rad
        jp[:, self.grip_id[0]] = g0
        self.robot.write_joint_state_to_sim(jp, torch.zeros_like(jp), env_ids=ids)
        self.robot.set_joint_position_target(jp, env_ids=ids)
        self.q_des[ids] = jp[:, self.arm_ids]
        self.grip_tgt[ids] = g0
        # 상태 버퍼
        self.kin_ok[ids], self.obst_act[ids], self.grasp_cmd[ids] = _f(ok, dev).bool(), oact, grasp
        sp, sv, sa = L.update_snapshot(self.snap_pos[ids], self.snap_valid[ids], self.snap_age[ids], opos, oact,
                                       torch.ones(n, dtype=torch.bool, device=dev), c.snapshot_sigma_m,
                                       c.snapshot_dropout, self.gen)
        self.snap_pos[ids], self.snap_valid[ids], self.snap_age[ids] = sp, sv, sa
        self.held[ids] = c.mode == "retract"
        self.phase[ids], self.active[ids] = L.OC_HIGH, -1
        self.opt_call_pen[ids] = 0.0
        self.just_reset[ids], self.pushed[ids], self.ep_success[ids] = True, False, False
        self.cut.reset(ids)
        if c.mode == "retract":
            self._attach_fruit(ids)  # TODO(verify-isaaclab): 리셋 직후 link_6 바디 자세는 아직 이전 값일 수 있음

    def _place_chain(self, chain, ids, pos_w, quat):
        chain.write_root_pose_to_sim(torch.cat([pos_w, quat], -1), env_ids=ids)
        jp = chain.data.default_joint_pos[ids].clone()
        chain.write_joint_state_to_sim(jp, torch.zeros_like(jp), env_ids=ids)

    def _ik_batch(self, start, grasp):
        """환경마다 TCP=start, 툴 +Z 가 베이스→파지점 수평 방향, roll 180° (카메라 위) 인 관절각. 실패 시 ok=False."""
        seeds = (np.radians(self.cfg.ik_seed_deg), DEFAULT_WARM_START_RAD)
        qs, oks = np.zeros((len(start), 6)), np.zeros(len(start), dtype=bool)
        for i in range(len(start)):
            quat = np.array(roll_about_tool_z(build_horizontal_approach_quat(grasp[i]), HARVEST_ROLL_DEG))
            for seed in seeds:
                qs[i], oks[i] = self.kin.inverse_kinematics(start[i], quat, warm_start=seed)
                if oks[i]:
                    break
            if not oks[i]:
                qs[i] = seeds[0]  # 미수렴 시 카메라-위 기본 자세로 안전 폴백
        return qs, oks
