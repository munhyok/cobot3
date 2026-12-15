"""옵션별·상위 보상. 순수 배치 torch (첫 차원 = 환경 수 N), 입력 device/dtype 을 따른다."""
import math

import torch

OPTION_CALL_COST = {"observe": 0.05, "push": 0.05, "approach": 0.0}  # 제안값


def _pose_term(yaw_err_rad, cfg):
    tol = math.radians(cfg.approach_yaw_tol_deg)
    return torch.where(
        yaw_err_rad.abs() <= tol, torch.zeros_like(yaw_err_rad), -torch.ones_like(yaw_err_rad)
    )


def reward_approach(grip_pos, target, yaw_err_rad, neighbor_contact, cfg, w_contact=0.5):
    dist = torch.linalg.norm(grip_pos - target, dim=-1)
    r_dist = torch.where(dist <= cfg.approach_tol, torch.zeros_like(dist), -torch.ones_like(dist))
    r_pose = _pose_term(yaw_err_rad, cfg)
    return 0.7 * r_dist + 0.3 * r_pose - w_contact * neighbor_contact.to(r_dist.dtype)


def reward_push(obstacle_target_dist, yaw_err_rad, target_contact, cfg, w_contact=0.5):
    d = obstacle_target_dist
    in_win = (d >= 0.04) & (d <= 0.045)
    r_p = torch.where(in_win, torch.zeros_like(d), -torch.ones_like(d))
    r_pose = _pose_term(yaw_err_rad, cfg)
    return 0.7 * r_p + 0.3 * r_pose - w_contact * target_contact.to(d.dtype)


def reward_retract(in_safe_zone, dropped, stem_contact, w_drop=1.0, w_contact=0.5):
    r = torch.where(in_safe_zone, 0.0, -1.0).to(torch.get_default_dtype())
    return r - w_drop * dropped.to(r.dtype) - w_contact * stem_contact.to(r.dtype)


def reward_observe(captured, violations, step_cost, obstacle_err):
    cost = torch.full_like(obstacle_err, -step_cost)
    on_capture = torch.where(violations == 0, -obstacle_err, -torch.ones_like(obstacle_err))
    return torch.where(captured, on_capture, cost)


def camera_below_penalty(cam_above, cfg, penalty=5.0):
    below = cam_above < cfg.min_camera_above
    pen = torch.where(below, torch.full_like(cam_above, penalty), torch.zeros_like(cam_above))
    return pen, below


def reward_high(success):
    return torch.where(success, 0.0, -1.0).to(torch.get_default_dtype())
