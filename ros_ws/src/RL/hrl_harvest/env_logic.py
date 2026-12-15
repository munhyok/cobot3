"""환경(envs/harvest_env.py)의 순수 torch 로직. Isaac Lab 없이 테스트한다 (첫 차원 = 환경 수 N).

관측 40차원 인덱스 맵 (OBS_SLICES, 이 순서 고정):
   0: 6  joint_pos         팔 관절각 joint_1..6 [rad]
   6:12  joint_vel         팔 관절속도 [rad/s]
  12:15  ee_pos            그리퍼 중심(TCP) 위치, 로봇 베이스(=환경 원점) 기준 [m]
  15:17  ee_yaw_sincos     툴 접근축(+Z)의 수평 yaw 의 (sin, cos)
  17     gripper           finger_joint [rad]
  18:21  target_rel        파지점 - TCP [m]
  21:37  obstacles         장애물 스냅샷 4 슬롯 × (목표 기준 상대위치 x,y,z = 스냅샷 - 파지점, 유효 1/0); 무효 슬롯은 0
  37     snap_age          마지막 스냅샷 갱신 뒤 지난 시간 [s]
  38     cam_above_margin  (카메라 z - TCP z) - min_camera_above [m]
  39     holding           파지 중(절단 후 과실 보유) 1/0
쿼터니언은 Isaac Lab 과 같은 (w, x, y, z).
"""
from __future__ import annotations

import math

import torch

OBS_SLICES = {
    "joint_pos": slice(0, 6), "joint_vel": slice(6, 12), "ee_pos": slice(12, 15),
    "ee_yaw_sincos": slice(15, 17), "gripper": slice(17, 18), "target_rel": slice(18, 21),
    "obstacles": slice(21, 37), "snap_age": slice(37, 38), "cam_above_margin": slice(38, 39),
    "holding": slice(39, 40),
}
OBS_DIM = 40

# oc 모드 단계
OC_HIGH, OC_CUT, OC_RETRACT = 0, 1, 2
# SELECTABLE 순서 인덱스 (set_active_option 계약)
IDX_OBSERVE, IDX_PUSH, IDX_APPROACH = 0, 1, 2


def assemble_obs(joint_pos, joint_vel, ee_pos, ee_yaw, gripper, target_pos, snap_pos, snap_valid,
                 snap_age, cam_above, holding, min_camera_above):
    v = snap_valid.unsqueeze(-1).to(ee_pos.dtype)
    obst = torch.cat([(snap_pos - target_pos.unsqueeze(1)) * v, v], dim=-1)  # [N,K,4]
    out = torch.cat([
        joint_pos, joint_vel, ee_pos,
        torch.stack([torch.sin(ee_yaw), torch.cos(ee_yaw)], -1),
        gripper.unsqueeze(-1), target_pos - ee_pos, obst.flatten(1),
        snap_age.unsqueeze(-1), (cam_above - min_camera_above).unsqueeze(-1),
        holding.to(ee_pos.dtype).unsqueeze(-1),
    ], dim=-1)
    assert out.shape[-1] == OBS_DIM, out.shape
    return out


# ---- 쿼터니언 (wxyz) ----
def quat_mul(a, b):
    aw, ax, ay, az = a.unbind(-1)
    bw, bx, by, bz = b.unbind(-1)
    return torch.stack([
        aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw,
    ], -1)


def quat_apply(q, v):
    w, xyz = q[..., :1], q[..., 1:]
    t = 2.0 * torch.cross(xyz, v, dim=-1)
    return v + w * t + torch.cross(xyz, t, dim=-1)


def quat_from_yaw(yaw):
    h = 0.5 * yaw
    z = torch.zeros_like(h)
    return torch.stack([torch.cos(h), z, z, torch.sin(h)], -1)


def wrap_angle(a):
    return torch.atan2(torch.sin(a), torch.cos(a))


def tool_frame(link6_pos, link6_quat, tcp_offset, cam_offset):
    """link_6 자세 → (TCP 위치, 카메라 위치, 카메라 시선(툴 +Z), 툴 접근축 yaw)."""
    n = link6_pos.shape[0]
    ez = torch.tensor([0.0, 0.0, 1.0], dtype=link6_pos.dtype, device=link6_pos.device).expand(n, 3)
    co = torch.tensor(cam_offset, dtype=link6_pos.dtype, device=link6_pos.device).expand(n, 3)
    fwd = quat_apply(link6_quat, ez)
    grip = link6_pos + tcp_offset * fwd
    cam = link6_pos + quat_apply(link6_quat, co)
    return grip, cam, fwd, torch.atan2(fwd[:, 1], fwd[:, 0])


def ee_targets_from_action(action, link6_pos, link6_quat, pos_scale, yaw_scale, tcp_offset):
    """행동 (Δx,Δy,Δz,Δyaw,trigger) ∈[-1,1] → link_6 목표 (위치, 쿼터니언). yaw 는 월드 Z 축, TCP 중심 회전."""
    a = action.clamp(-1.0, 1.0)
    q_new = quat_mul(quat_from_yaw(a[:, 3] * yaw_scale), link6_quat)
    n = link6_pos.shape[0]
    off = torch.tensor([0.0, 0.0, tcp_offset], dtype=link6_pos.dtype, device=link6_pos.device).expand(n, 3)
    tcp_new = link6_pos + quat_apply(link6_quat, off) + a[:, :3] * pos_scale
    return tcp_new - quat_apply(q_new, off), q_new


# ---- 장애물 스냅샷 ----
def update_snapshot(snap_pos, snap_valid, snap_age, true_pos, true_valid, mask, sigma, p_drop, gen):
    """mask 인 환경만 정답 + N(0, sigma) 로 갱신, 슬롯마다 p_drop 확률로 누락. 나이는 0 으로."""
    noise = torch.randn(true_pos.shape, generator=gen, device=true_pos.device, dtype=true_pos.dtype) * sigma
    keep = torch.rand(true_valid.shape, generator=gen, device=true_pos.device) >= p_drop
    pos = torch.where(mask[:, None, None], true_pos + noise, snap_pos)
    valid = torch.where(mask[:, None], true_valid & keep, snap_valid)
    age = torch.where(mask, torch.zeros_like(snap_age), snap_age)
    return pos, valid, age


def snapshot_error(snap_pos, snap_valid, true_pos, true_valid, target, roi_radius):
    """목표 ROI 안 실제 장애물의 스냅샷 위치 오차 평균. 누락은 roi_radius, ROI 에 없으면 0."""
    in_roi = true_valid & (torch.linalg.norm(true_pos - target.unsqueeze(1), dim=-1) <= roi_radius)
    err = torch.linalg.norm(snap_pos - true_pos, dim=-1)
    err = torch.where(snap_valid, err, torch.full_like(err, roi_radius))
    m = in_roi.to(err.dtype)
    return (err * m).sum(-1) / m.sum(-1).clamp_min(1.0)


# ---- 잡기·절단 스크립트 (cut_simplified) ----
class CutScript:
    """IDLE(니퍼 개방) → start → PREGRASP(pregrasp_rad, pregrasp_hold_s) → CUT(cut_rad)
    → finger ≥ cut_threshold_rad 이면 DONE (cut_rad 유지), timeout_s 안에 못 넘으면 FAILED (개방)."""

    IDLE, PREGRASP, CUT, DONE, FAILED = 0, 1, 2, 3, 4

    def __init__(self, n, device, cfg, timeout_s=1.0):
        self.cfg, self.timeout_s = cfg, timeout_s
        self.state = torch.zeros(n, dtype=torch.long, device=device)
        self.timer = torch.zeros(n, device=device)

    def start(self, mask):
        m = mask & (self.state == self.IDLE)
        self.state[m] = self.PREGRASP
        self.timer[m] = 0.0

    def reset(self, ids):
        self.state[ids] = self.IDLE
        self.timer[ids] = 0.0

    def step(self, finger, dt):
        c = self.cfg
        active = (self.state == self.PREGRASP) | (self.state == self.CUT)
        self.timer = torch.where(active, self.timer + dt, self.timer)
        to_cut = (self.state == self.PREGRASP) & (self.timer >= c.pregrasp_hold_s - 1e-6)
        in_cut = self.state == self.CUT
        done = in_cut & (finger >= c.cut_threshold_rad)
        failed = in_cut & ~done & (self.timer >= self.timeout_s - 1e-6)
        self.state = torch.where(to_cut, torch.full_like(self.state, self.CUT), self.state)
        self.timer = torch.where(to_cut, torch.zeros_like(self.timer), self.timer)
        self.state = torch.where(done, torch.full_like(self.state, self.DONE), self.state)
        self.state = torch.where(failed, torch.full_like(self.state, self.FAILED), self.state)
        tgt = torch.full_like(self.timer, c.nipper_open_rad)
        tgt = torch.where(self.state == self.PREGRASP, torch.full_like(tgt, c.pregrasp_rad), tgt)
        tgt = torch.where((self.state == self.CUT) | (self.state == self.DONE), torch.full_like(tgt, c.cut_rad), tgt)
        return tgt, done, failed


# ---- oc 모드 단계 전이 ----
def oc_transition(phase, *, named, active, approach_ok, captured, push_clear, cut_done, cut_failed):
    """→ (새 단계, decision_needed, 절단 시작).

    HIGH: 접근 성공(named 면 활성 옵션이 approach 일 때만) → CUT. named 에서 observe 촬영·push 통로 비움은
          옵션 종료 → 상위 결정. pure 는 옵션 의미가 없어 β 가 종료를 정한다 (결정 이벤트 없음).
    CUT: 성공 → named 면 RETRACT(환경이 고정 회수 정책 실행), pure 면 HIGH + 결정. 실패 → HIGH + 결정.
    RETRACT: 유지 (안전 구역 도달 = 성공 종료, 또는 시간 초과).
    """
    high, cut = phase == OC_HIGH, phase == OC_CUT
    start = high & approach_ok & ((active == IDX_APPROACH) if named else torch.ones_like(high))
    dec = torch.zeros_like(high)
    if named:
        dec = high & ~start & (((active == IDX_OBSERVE) & captured) | ((active == IDX_PUSH) & push_clear))
    new = torch.where(start, torch.full_like(phase, OC_CUT), phase)
    after_cut = OC_RETRACT if named else OC_HIGH
    new = torch.where(cut & cut_done, torch.full_like(phase, after_cut), new)
    new = torch.where(cut & cut_failed & ~cut_done, torch.full_like(phase, OC_HIGH), new)
    dec = dec | (cut & cut_failed) | (cut & cut_done & (not named))
    return new, dec, start


# ---- 리셋 샘플링 (등급·시작 위치 커리큘럼·장애물 배치) ----
GRADE_OCC_RANGE = {1: (0.05, 0.25), 2: (0.35, 0.55), 3: (0.65, 0.95)}  # 등급별 통로 점유율 목표 (제안값)


def sample_grades(n, curriculum, gen, device):
    c = torch.tensor(tuple(curriculum), dtype=torch.long, device=device)
    return c[torch.randint(len(c), (n,), generator=gen, device=device)]


def sample_start_points(grasp, approach_dir, pre_dist, spread, gen):
    """사전 접근점(파지점 - 접근방향·pre_dist) + 축마다 U(-spread, spread). spread 를 키우는 것이 커리큘럼."""
    u = torch.rand(grasp.shape, generator=gen, device=grasp.device, dtype=grasp.dtype) * 2.0 - 1.0
    return grasp - pre_dist * approach_dir + spread * u


def _uniform(shape, lo, hi, gen, like):
    return lo + (hi - lo) * torch.rand(shape, generator=gen, device=like.device, dtype=like.dtype)


def obstacle_layout(grasp, pre, grades, k, corridor_r, fruit_r, gen):
    """장애물 과실 위치 [N,K,3]·사용 여부 [N,K]. 슬롯 0 = 등급 ≥1 이면 통로 안(점유율이 그 등급 범위),
    슬롯 1 = 확률 0.5 로 통로 밖 방해물, 나머지 = 미사용(주차)."""
    n = grasp.shape[0]
    seg = grasp - pre
    axis = seg / torch.linalg.norm(seg, dim=-1, keepdim=True).clamp_min(1e-9)

    def perp():
        v = torch.randn((n, 3), generator=gen, device=grasp.device, dtype=grasp.dtype)
        v = v - (v * axis).sum(-1, keepdim=True) * axis
        return v / torch.linalg.norm(v, dim=-1, keepdim=True).clamp_min(1e-9)

    max_occ = (corridor_r + fruit_r) / (2.0 * corridor_r)
    if max_occ <= GRADE_OCC_RANGE[3][0]:
        raise ValueError(f"과실 반지름 {fruit_r} 로는 강 등급 점유율을 만들 수 없음")
    lo = torch.zeros(n, dtype=grasp.dtype, device=grasp.device)
    hi = torch.zeros_like(lo)
    for g, (a, b) in GRADE_OCC_RANGE.items():
        lo = torch.where(grades == g, torch.full_like(lo, a), lo)
        hi = torch.where(grades == g, torch.full_like(hi, min(b, max_occ - 1e-3)), hi)
    occ = _uniform((n,), 0.0, 1.0, gen, grasp) * (hi - lo) + lo
    d0 = (corridor_r + fruit_r - 2.0 * corridor_r * occ).clamp_min(0.0)
    p0 = pre + _uniform((n, 1), 0.25, 0.6, gen, grasp) * seg + d0.unsqueeze(-1) * perp()
    d1 = _uniform((n, 1), corridor_r + 3 * fruit_r + 0.005, corridor_r + 3 * fruit_r + 0.04, gen, grasp)
    p1 = pre + _uniform((n, 1), 0.0, 1.0, gen, grasp) * seg + d1 * perp()
    pos = torch.zeros((n, k, 3), dtype=grasp.dtype, device=grasp.device)
    active = torch.zeros((n, k), dtype=torch.bool, device=grasp.device)
    pos[:, 0], pos[:, 1] = p0, p1
    active[:, 0] = grades >= 1
    active[:, 1] = torch.rand((n,), generator=gen, device=grasp.device) < 0.5
    return pos, active


# ---- 성공 판정 ----
def approach_success(dist, yaw_err, cfg):
    return (dist <= cfg.approach_tol) & (yaw_err.abs() <= math.radians(cfg.approach_yaw_tol_deg))


def in_safe_zone(fruit_pos, holding, bed_front_x, margin):
    """파지 중이고 과실이 베드 앞 가장자리에서 margin 이상 로봇 쪽(-X)에 있음."""
    return holding & (fruit_pos[:, 0] <= bed_front_x - margin)
