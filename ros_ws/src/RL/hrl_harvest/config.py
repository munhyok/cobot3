"""옵션 정의와 설정 로딩. yaml 키는 HrlConfig 필드와 1:1 대응한다."""
import os
from dataclasses import dataclass, fields
from enum import Enum

import yaml


class Option(str, Enum):
    OBSERVE = "observe"
    PUSH = "push"
    APPROACH = "approach"
    RETRACT = "retract"  # 절단 성공 시 자동 실행, 상위 선택 대상 아님


SELECTABLE = (Option.OBSERVE, Option.PUSH, Option.APPROACH)

_DEFAULT_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "configs", "hrl.yaml"
)


@dataclass(frozen=True)
class HrlConfig:
    d_min: float
    d_max: float
    min_camera_above: float
    capture_max_speed: float
    roi_radius: float
    approach_tol: float
    approach_yaw_tol_deg: float
    pre_approach_dist: float
    nipper_open_rad: float
    pregrasp_rad: float
    pregrasp_hold_s: float
    cut_rad: float
    cut_threshold_rad: float
    grade_bounds: tuple
    corridor_margin: float
    nipper_half_width: float
    obs_obstacles_k: int = 4
    action_dim: int = 5
    obs_dim: int = 40
    vg_a_max: float = 0.9
    vg_a_min: float = 0.1
    vg_k: float = 0.1
    vg_tau0: int = 50
    vg_lam: float = 2.0
    vg_ema_alpha: float = 0.1


def load_config(path: str | None = None) -> HrlConfig:
    with open(path or _DEFAULT_PATH, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    known = {x.name for x in fields(HrlConfig)}
    unknown = set(d) - known
    if unknown:
        raise ValueError(f"알 수 없는 설정 키: {sorted(unknown)}")
    d["grade_bounds"] = tuple(d["grade_bounds"])
    return HrlConfig(**d)
