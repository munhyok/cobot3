"""온실 운용 시점 목록: 구역 정지 위치 × 관측 자세 × 조명 (numpy + 운용 코드 zone_config).

정지 위치와 관측 자세는 운용 코드(strawberry_zone_harvest_v2.zone_config)로 zones_v2.yaml 을 읽어 그대로 쓴다 —
운용과 다른 자세를 찍으면 측정 의미가 없어지므로 값을 옮겨 적지 않는다.
베이스(m0609_base) = (stop_x, stop_y, BASE_Z, yaw). BASE_Z 는 운용 TF(tf_broadcaster, run_cut_sim.py)와 같은 값.
"""
from __future__ import annotations

import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HOTEASIK_DIR = Path(__file__).resolve().parents[1]
ZONE_PKG_DIR = HOTEASIK_DIR.parent / "integration" / "strawberry_zone_harvest_v2"
ZONES_YAML = ZONE_PKG_DIR / "config" / "zones_v2.yaml"
if str(ZONE_PKG_DIR) not in sys.path:
    sys.path.insert(0, str(ZONE_PKG_DIR))

from strawberry_zone_harvest_v2.zone_config import load_zone_plan, scan_poses_rad  # noqa: E402

BASE_Z = 0.5543                    # m, 바닥 → m0609_base (운용 TF 와 같음)
LIGHT_SCALES = (1.0, 0.6, 1.4)     # 시점마다 조명 배율 3단계


@dataclass(frozen=True)
class View:
    stem: str                      # sim_<zone>_<side>_v<n>, n = 자세 순번 × 3 + 조명 순번
    zone_id: str
    side: str
    pose_index: int
    light: float
    joints_rad: list
    t_world_base: np.ndarray


def base_pose(stop_x: float, stop_y: float, yaw_rad: float, base_z: float = BASE_Z) -> np.ndarray:
    """정지 위치의 m0609_base 월드 자세 4×4 (z 축 회전만)."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    T = np.eye(4)
    T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    T[:3, 3] = [stop_x, stop_y, base_z]
    return T


def build_views(zones_yaml: Path = ZONES_YAML) -> list[View]:
    """운용 순서(구역 → 방향 → 관측 자세 → 조명)대로 시점 목록."""
    plan = load_zone_plan(str(zones_yaml))
    views = []
    for zone in plan.zones:
        T = base_pose(zone.stop_x, zone.stop_y, zone.yaw_rad)
        for side in zone.sides:
            for k, q in enumerate(scan_poses_rad(plan.arm, side)):
                for j, light in enumerate(LIGHT_SCALES):
                    views.append(View(stem=f"sim_{zone.zone_id}_{side}_v{k * len(LIGHT_SCALES) + j}",
                                      zone_id=zone.zone_id, side=side, pose_index=k, light=light,
                                      joints_rad=list(q), t_world_base=T))
    return views
