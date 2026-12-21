"""
구역(Zone) 로드, 2D AABB 지오펜싱, 히스테리시스 및 FSM 상태 관리 모듈.

실행: pytest test/test_zone_manager.py
"""

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Dict, List, Optional

import yaml

# ============================================================
# 1. 상수
# ============================================================
DEFAULT_ZONES_YAML = Path(__file__).resolve().parents[1] / 'config' / 'zones.yaml'
STATUS_PENDING = 'PENDING'
STATUS_ACTIVE = 'ACTIVE'
STATUS_DONE = 'DONE'
DEFAULT_HYSTERESIS_M = 0.08  # m
DEFAULT_YAW_TOL_DEG = 30.0  # deg


# ============================================================
# 2. 데이터 모델
# ============================================================
@dataclass
class ZoneState:
    """단일 구역의 경계, 중심 목표 및 FSM 상태를 보관한다."""

    zone_id: str
    row: int
    side: str
    x1: float
    y1: float
    x2: float
    y2: float
    center_x: float
    center_y: float
    center_yaw_rad: float
    target_yaw_rad: float
    max_speed_mps: float
    status: str = STATUS_PENDING


# ============================================================
# 3. 유틸리티 함수
# ============================================================
def _normalize_angle_rad(angle_rad: float) -> float:
    """각도를 [-pi, pi] 범위로 정규화한다."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


# ============================================================
# 4. ZoneManager 클래스
# ============================================================
class ZoneManager:
    """zones.yaml을 로드해 2D AABB + 히스테리시스 + FSM으로 구역 진입을 판정한다."""

    def __init__(self, yaml_path: Optional[Path] = None) -> None:
        config_path = Path(yaml_path) if yaml_path is not None else DEFAULT_ZONES_YAML
        with config_path.open('r', encoding='utf-8') as f:
            raw = yaml.safe_load(f)

        cfg = raw.get('zone_config', {})
        self.frame_id: str = str(cfg.get('frame_id', 'map'))
        self.hysteresis_m: float = float(cfg.get('hysteresis_margin_m', DEFAULT_HYSTERESIS_M))
        self.yaw_tol_rad: float = math.radians(
            float(cfg.get('yaw_tolerance_deg', DEFAULT_YAW_TOL_DEG))
        )
        self.resume_service: str = str(cfg.get('resume_service', 'nav/resume_patrol'))
        self.route_order: List[str] = list(raw.get('route_order', []))
        self.zones: Dict[str, ZoneState] = {}
        self.active_zone_id: Optional[str] = None

        for zone_id, item in raw.get('zones', {}).items():
            bounds = item['robot_bounds']
            center = item['center_pose']
            x1 = float(bounds['x1'])
            y1 = float(bounds['y1'])
            x2 = float(bounds['x2'])
            y2 = float(bounds['y2'])
            if x1 >= x2 or y1 >= y2:
                raise ValueError(f'잘못된 구역 경계({zone_id}): x1 < x2, y1 < y2 여야 합니다.')
            self.zones[zone_id] = ZoneState(
                zone_id=zone_id,
                row=int(item['row']),
                side=str(item['side']),
                x1=x1,
                y1=y1,
                x2=x2,
                y2=y2,
                center_x=float(center['x']),
                center_y=float(center['y']),
                center_yaw_rad=math.radians(float(center['yaw_deg'])),
                target_yaw_rad=math.radians(float(item['target_yaw_deg'])),
                max_speed_mps=float(item['max_speed_mps']),
                status=str(item.get('status', STATUS_PENDING)),
            )

    def _is_inside_aabb(self, zone: ZoneState, x: float, y: float) -> bool:
        """2D AABB 사각형 내부 포함 여부를 반환한다."""
        return (zone.x1 <= x <= zone.x2) and (zone.y1 <= y <= zone.y2)

    def _is_outside_with_hysteresis(self, zone: ZoneState, x: float, y: float) -> bool:
        """경계 깜빡임 방지를 위해 히스테리시스 마진 밖으로 벗어났는지 판정한다."""
        margin = self.hysteresis_m
        return (
            x < zone.x1 - margin
            or x > zone.x2 + margin
            or y < zone.y1 - margin
            or y > zone.y2 + margin
        )

    def _is_yaw_aligned(self, zone: ZoneState, yaw_rad: float) -> bool:
        """왕복 주행 시 반대 방향 오인식을 막기 위해 yaw 허용 오차를 검사한다."""
        diff = abs(_normalize_angle_rad(yaw_rad - zone.target_yaw_rad))
        return diff <= self.yaw_tol_rad

    def update(self, x: float, y: float, yaw_rad: float) -> Optional[ZoneState]:
        """로봇 현재 위치로 구역 FSM을 갱신하고 현재 ACTIVE 구역을 반환한다."""
        if self.active_zone_id is not None:
            active_zone = self.zones[self.active_zone_id]
            if self._is_outside_with_hysteresis(active_zone, x, y):
                active_zone.status = STATUS_DONE
                self.active_zone_id = None
            else:
                return active_zone

        candidate_ids = self.route_order if self.route_order else list(self.zones.keys())
        for zone_id in candidate_ids:
            zone = self.zones.get(zone_id)
            if zone is None or zone.status != STATUS_PENDING:
                continue
            if self._is_inside_aabb(zone, x, y) and self._is_yaw_aligned(zone, yaw_rad):
                zone.status = STATUS_ACTIVE
                self.active_zone_id = zone_id
                return zone

        return None
