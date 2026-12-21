"""ZoneManager 단위 테스트: 2D AABB 진입, 히스테리시스 마진, FSM 잠금 검증."""

import math
from pathlib import Path

from taewon_nav_vision.zone_manager import (
    STATUS_ACTIVE,
    STATUS_DONE,
    STATUS_PENDING,
    ZoneManager,
)

ZONES_YAML = Path(__file__).resolve().parents[1] / 'config' / 'zones.yaml'


def test_load_zones_yaml() -> None:
    """기본 zones.yaml이 정상 로드되고 초기 상태가 PENDING인지 확인한다."""
    manager = ZoneManager(ZONES_YAML)
    assert manager.frame_id == 'map'
    assert manager.resume_service == 'nav/resume_patrol'
    assert 'row1_left_zone1' in manager.zones
    assert manager.zones['row1_left_zone1'].status == STATUS_PENDING


def test_enter_hysteresis_and_done_lock() -> None:
    """구역 진입 후 마진 내에서는 유지되고, 마진 밖으로 나가면 DONE 잠금된다."""
    manager = ZoneManager(ZONES_YAML)

    # 구역 밖
    assert manager.update(0.5, 0.0, 0.0) is None

    # row1_left_zone1 진입 (x1=1.0, x2=2.2)
    active = manager.update(1.2, 0.0, 0.0)
    assert active is not None
    assert active.zone_id == 'row1_left_zone1'
    assert active.status == STATUS_ACTIVE

    # 경계에서 살짝 뒤로 밀려도(0.95m > 1.0 - 0.08 = 0.92m) ACTIVE 유지
    still_active = manager.update(0.95, 0.0, 0.0)
    assert still_active is not None
    assert still_active.zone_id == 'row1_left_zone1'

    # 마진 밖(0.85m < 0.92m)으로 벗어나면 DONE 전환
    assert manager.update(0.85, 0.0, 0.0) is None
    assert manager.zones['row1_left_zone1'].status == STATUS_DONE

    # 다시 같은 좌표로 들어가도 DONE 상태이므로 재진입 불가
    assert manager.update(1.2, 0.0, 0.0) is None


def test_direction_distinguishes_left_and_return_pass() -> None:
    """같은 x, y 좌표라도 yaw=180도이면 복귀 구역(row1_right_zone1)만 활성화된다."""
    manager = ZoneManager(ZONES_YAML)
    active = manager.update(2.8, 0.0, math.pi)
    assert active is not None
    assert active.zone_id == 'row1_right_zone1'
