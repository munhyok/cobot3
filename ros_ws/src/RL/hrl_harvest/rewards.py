"""옵션별·상위 보상 (연속 거리/진행 Shaping + 성공 보너스 + 충돌/위반 벌점).

순수 배치 torch (첫 차원 = 환경 수 N), 입력 device/dtype 을 따른다.
"""
import math

import torch

OPTION_CALL_COST = {"observe": 0.05, "push": 0.05, "approach": 0.0}


def _pose_term(yaw_err_rad, cfg):
    tol = math.radians(cfg.approach_yaw_tol_deg)
    err = (yaw_err_rad.abs() / math.radians(90.0)).clamp(0.0, 1.0)
    return torch.where(yaw_err_rad.abs() <= tol, torch.zeros_like(yaw_err_rad), -err)


def reward_approach(
    grip_pos,
    target,
    yaw_err_rad,
    neighbor_contact,
    cfg,
    w_contact=0.5,
    dist_scale=0.15,
    success_bonus=5.0,
):
    dist = torch.linalg.norm(grip_pos - target, dim=-1)
    tol_yaw = math.radians(cfg.approach_yaw_tol_deg)
    in_dist = dist <= cfg.approach_tol
    in_yaw = yaw_err_rad.abs() <= tol_yaw
    r_dist = torch.where(in_dist, torch.zeros_like(dist), -(dist / dist_scale).clamp(0.0, 1.0))
    r_pose = _pose_term(yaw_err_rad, cfg)
    bonus = torch.where(in_dist & in_yaw, torch.full_like(dist, float(success_bonus)), torch.zeros_like(dist))
    return 0.7 * r_dist + 0.3 * r_pose + bonus - w_contact * neighbor_contact.to(r_dist.dtype)


def reward_push(
    obstacle_target_dist,
    yaw_err_rad,
    target_contact,
    cfg,
    w_contact=0.5,
    occupancy=None,
    clear_dist=0.04,
    success_bonus=5.0,
):
    d = obstacle_target_dist
    r_dist = -((clear_dist - d).clamp(min=0.0) / clear_dist).clamp(0.0, 1.0)
    if occupancy is not None:
        occ = occupancy.to(d.dtype).clamp(0.0, 1.0)
        cleared = occupancy <= 0.0
        r_p = 0.5 * r_dist - 0.5 * occ
    else:
        cleared = d >= clear_dist
        r_p = r_dist
    r_pose = _pose_term(yaw_err_rad, cfg)
    bonus = torch.where(cleared, torch.full_like(d, float(success_bonus)), torch.zeros_like(d))
    return 0.7 * r_p + 0.3 * r_pose + bonus - w_contact * target_contact.to(d.dtype)


def reward_retract(
    in_safe_zone,
    dropped,
    stem_contact,
    w_drop=1.0,
    w_contact=0.5,
    dist_to_safe=None,
    dist_scale=0.15,
    success_bonus=5.0,
):
    dtype = dist_to_safe.dtype if dist_to_safe is not None else torch.get_default_dtype()
    dev = in_safe_zone.device
    if dist_to_safe is not None:
        prog = -0.2 - 0.8 * (dist_to_safe.clamp(min=0.0) / dist_scale).clamp(0.0, 1.0)
    else:
        prog = torch.full(in_safe_zone.shape, -1.0, dtype=dtype, device=dev)
    r = torch.where(in_safe_zone, torch.full_like(prog, float(success_bonus)), prog)
    return r - w_drop * dropped.to(dtype) - w_contact * stem_contact.to(dtype)


def reward_observe(
    captured,
    violations,
    step_cost,
    obstacle_err,
    success_bonus=3.0,
    bad_capture_penalty=3.0,
):
    cost = torch.full_like(obstacle_err, -float(step_cost))
    on_capture = torch.where(
        violations == 0,
        float(success_bonus) - obstacle_err,
        torch.full_like(obstacle_err, -float(bad_capture_penalty)),
    )
    return torch.where(captured, on_capture, cost)


def camera_below_penalty(cam_above, cfg, penalty=5.0):
    below = cam_above < cfg.min_camera_above
    pen = torch.where(below, torch.full_like(cam_above, float(penalty)), torch.zeros_like(cam_above))
    return pen, below


def reward_high(success, success_bonus=5.0, fail_penalty=1.0):
    dtype = torch.get_default_dtype()
    pos = torch.full(success.shape, float(success_bonus), dtype=dtype, device=success.device)
    neg = torch.full(success.shape, -float(fail_penalty), dtype=dtype, device=success.device)
    return torch.where(success, pos, neg)
