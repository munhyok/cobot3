"""
4단계: M0609 4대 기준 실효 작업 범위 필터링 및 K-of-N 연속 프레임 검증 모듈.

실행: pytest test/test_workspace_filter.py
"""

from collections import deque
from dataclasses import dataclass
import math
from pathlib import Path
from typing import Deque, List, Optional

import yaml

# ============================================================
# 1. 상수
# ============================================================
DEFAULT_WORKSPACE_YAML = Path(__file__).resolve().parents[1] / 'config' / 'robot_workspace.yaml'
DEFAULT_R_MIN_M = 0.35  # m
DEFAULT_R_SAFE_MAX_M = 0.72  # m
DEFAULT_Z_MIN_M = -0.25  # m
DEFAULT_Z_MAX_M = 0.65  # m
DEFAULT_AZIMUTH_MIN_DEG = 45.0  # deg
DEFAULT_AZIMUTH_MAX_DEG = 135.0  # deg
DEFAULT_CONF_THRESHOLD = 0.75
DEFAULT_K_REQUIRED = 3
DEFAULT_N_WINDOW = 5


# ============================================================
# 2. 데이터 모델
# ============================================================
@dataclass
class DetectionCandidate:
    """1차 객체 탐지 결과(m0609_base 기준 상대 좌표 포함)."""

    confidence: float
    is_ripe: bool
    x_m: float
    y_m: float
    z_m: float


@dataclass
class FilterResult:
    """단일 프레임 필터링 및 K-of-N 판정 결과."""

    confirmed: bool
    valid_candidates: List[DetectionCandidate]
    window_hits: int
    window_size: int


# ============================================================
# 3. WorkspaceFilter 클래스
# ============================================================
class WorkspaceFilter:
    """M0609 실효 작업 범위와 K-of-N 연속 프레임 조건으로 수확 대상을 확정한다."""

    def __init__(self, yaml_path: Optional[Path] = None) -> None:
        config_path = Path(yaml_path) if yaml_path is not None else DEFAULT_WORKSPACE_YAML
        with config_path.open('r', encoding='utf-8') as f:
            raw = yaml.safe_load(f)

        ws = raw.get('m0609_workspace', {})
        self.base_frame: str = str(ws.get('base_frame', 'm0609_base'))
        self.r_min_m: float = float(ws.get('r_min_m', DEFAULT_R_MIN_M))
        self.r_safe_max_m: float = float(ws.get('r_safe_max_m', DEFAULT_R_SAFE_MAX_M))
        self.z_min_m: float = float(ws.get('z_min_m', DEFAULT_Z_MIN_M))
        self.z_max_m: float = float(ws.get('z_max_m', DEFAULT_Z_MAX_M))
        self.harvest_side: str = str(ws.get('harvest_side', 'left'))
        self.azimuth_min_rad: float = math.radians(
            float(ws.get('azimuth_min_deg', DEFAULT_AZIMUTH_MIN_DEG))
        )
        self.azimuth_max_rad: float = math.radians(
            float(ws.get('azimuth_max_deg', DEFAULT_AZIMUTH_MAX_DEG))
        )

        det = raw.get('detection_filter', {})
        self.conf_threshold: float = float(
            det.get('confidence_threshold', DEFAULT_CONF_THRESHOLD)
        )
        self.k_required: int = int(det.get('k_of_n_required', DEFAULT_K_REQUIRED))
        self.n_window: int = int(det.get('k_of_n_window', DEFAULT_N_WINDOW))
        self.require_ripe: bool = bool(det.get('require_ripe', True))

        if self.r_min_m >= self.r_safe_max_m or self.z_min_m >= self.z_max_m:
            raise ValueError('잘못된 실효 작업 범위 설정: min < max 여야 합니다.')
        if self.k_required <= 0 or self.n_window < self.k_required:
            raise ValueError('잘못된 K-of-N 설정: 0 < k_of_n_required <= k_of_n_window 여야 합니다.')

        self._window: Deque[bool] = deque(maxlen=self.n_window)

    def reset_window(self) -> None:
        """구역 전환 또는 정지/스킵 후 K-of-N 슬라이딩 윈도우를 초기화한다."""
        self._window.clear()

    def is_in_workspace(self, x_m: float, y_m: float, z_m: float) -> bool:
        """m0609_base 기준 (x, y, z)가 4대 기준 실효 작업 범위 내인지 판정한다."""
        radius_m = math.hypot(x_m, y_m)
        if not (self.r_min_m <= radius_m <= self.r_safe_max_m):
            return False
        if not (self.z_min_m <= z_m <= self.z_max_m):
            return False

        azimuth_rad = math.atan2(y_m, x_m)
        if self.harvest_side == 'left':
            return self.azimuth_min_rad <= azimuth_rad <= self.azimuth_max_rad
        if self.harvest_side == 'right':
            return -self.azimuth_max_rad <= azimuth_rad <= -self.azimuth_min_rad
        return True

    def is_valid_candidate(self, candidate: DetectionCandidate) -> bool:
        """신뢰도, 완숙 여부, M0609 실효 작업 범위를 모두 만족하는지 검사한다."""
        if candidate.confidence < self.conf_threshold:
            return False
        if self.require_ripe and not candidate.is_ripe:
            return False
        return self.is_in_workspace(candidate.x_m, candidate.y_m, candidate.z_m)

    def evaluate_frame(self, candidates: List[DetectionCandidate]) -> FilterResult:
        """단일 프레임 후보들을 필터링하고 K-of-N 누적 확정 여부를 반환한다."""
        valid = [c for c in candidates if self.is_valid_candidate(c)]
        self._window.append(len(valid) > 0)
        hits = sum(1 for flag in self._window if flag)
        return FilterResult(
            confirmed=(hits >= self.k_required),
            valid_candidates=valid,
            window_hits=hits,
            window_size=len(self._window),
        )
