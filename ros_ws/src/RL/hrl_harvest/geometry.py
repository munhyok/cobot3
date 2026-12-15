"""가림 등급, 카메라-위, O0 금지 조건. 순수 배치 torch (첫 차원 = 환경 수 N)."""
import torch

V_TOO_CLOSE = 1
V_TOO_FAR = 2
V_OUT_OF_FOV = 4
V_LOS_BLOCKED = 8
V_CAMERA_BELOW = 16
V_KIN_INVALID = 32
V_SPEED = 64


def corridor_occupancy(start, goal, obstacles, obstacle_radius, valid, corridor_radius):
    """통로(선분 start->goal, 반지름 r)를 장애물 구가 덮는 비율 0~1."""
    seg = goal - start  # [N,3]
    seg_len2 = (seg * seg).sum(-1, keepdim=True).clamp_min(1e-12)  # [N,1]
    rel = obstacles - start.unsqueeze(1)  # [N,K,3]
    t = (rel * seg.unsqueeze(1)).sum(-1) / seg_len2  # [N,K]
    closest = start.unsqueeze(1) + t.unsqueeze(-1).clamp(0.0, 1.0) * seg.unsqueeze(1)
    d = torch.linalg.norm(obstacles - closest, dim=-1)  # [N,K]
    r = corridor_radius
    overlap = ((r + obstacle_radius - d) / (2.0 * r)).clamp(0.0, 1.0)
    inside = valid & (t >= 0.0) & (t <= 1.0)
    overlap = torch.where(inside, overlap, torch.zeros_like(overlap))
    return overlap.sum(-1).clamp(max=1.0)


def occlusion_grade(occupancy, bounds=(0.0, 0.30, 0.60)):
    """0 none(==b0), 1 light(<b1), 2 medium(<=b2), 3 heavy(>b2)."""
    b0, b1, b2 = bounds
    grade = torch.full(occupancy.shape, 3, dtype=torch.long, device=occupancy.device)
    grade = torch.where(occupancy <= b2, torch.full_like(grade, 2), grade)
    grade = torch.where(occupancy < b1, torch.full_like(grade, 1), grade)
    grade = torch.where(occupancy <= b0, torch.zeros_like(grade), grade)
    return grade


def camera_above_gripper(cam_pos, grip_pos):
    return cam_pos[..., 2] - grip_pos[..., 2]


def observe_violations(cam_pos, cam_forward, target, ee_speed, cam_above,
                       los_blocked, kin_invalid, half_fov_rad, cfg):
    """비트마스크 int. 0 이면 촬영 유효."""
    vec = target - cam_pos
    dist = torch.linalg.norm(vec, dim=-1)
    direction = vec / dist.unsqueeze(-1).clamp_min(1e-9)
    cos = (cam_forward * direction).sum(-1).clamp(-1.0, 1.0)
    angle = torch.acos(cos)

    out = torch.zeros(dist.shape, dtype=torch.int64, device=dist.device)
    out = out + (dist < cfg.d_min).long() * V_TOO_CLOSE
    out = out + (dist > cfg.d_max).long() * V_TOO_FAR
    out = out + (angle > half_fov_rad).long() * V_OUT_OF_FOV
    out = out + los_blocked.long() * V_LOS_BLOCKED
    out = out + (cam_above < cfg.min_camera_above).long() * V_CAMERA_BELOW
    out = out + kin_invalid.long() * V_KIN_INVALID
    out = out + (ee_speed > cfg.capture_max_speed).long() * V_SPEED
    return out
