"""대형 온실 2D 맵(house_dev_full) · 다중 구역(zones_full) · S자 선회 Waypoint 검증."""

import math
from pathlib import Path

import numpy as np
from PIL import Image
from taewon_nav_vision.nav2_patrol_node import Nav2PatrolNode
from taewon_nav_vision.zone_manager import ZoneManager
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
FULL_MAP_YAML = PKG_ROOT / 'maps' / 'house_dev_full.yaml'
FULL_ZONES_YAML = PKG_ROOT / 'config' / 'zones_full.yaml'
FULL_WP_YAML = PKG_ROOT / 'config' / 'nav_waypoints_full.yaml'


def test_full_map_and_s_curve_waypoints_free() -> None:
    """모든 S자 순회 Waypoint가 house_dev_full.png 자유 공간(254) 위에 있는지 검증한다."""
    with FULL_MAP_YAML.open('r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    res = float(meta['resolution'])
    ox, oy, _ = [float(v) for v in meta['origin']]
    img = np.array(Image.open(PKG_ROOT / 'maps' / meta['image']))
    h, w = img.shape
    assert (h, w) == (152, 210)

    wps = Nav2PatrolNode._load_waypoints(FULL_WP_YAML)
    assert len(wps) == 24
    for wp in wps:
        wx = float(wp.pose.position.x)
        wy = float(wp.pose.position.y)
        col = int(round((wx - ox) / res))
        row = h - 1 - int(round((wy - oy) / res))
        assert 0 <= row < h and 0 <= col < w
        assert img[row, col] == 254, f'Waypoint ({wx}, {wy})가 장애물 위: val={img[row, col]}'


def test_full_zones_s_curve_entry_and_turn_margin() -> None:
    """5개 통로(+X / -X 교차) 구역 진입 및 선회 지점 사전 스캔 마진 분리를 검증한다."""
    zm = ZoneManager(FULL_ZONES_YAML)
    assert len(zm.route_order) == 5

    # 통로 1 (+X, 0 deg) 진입 -> 이탈 후 통로 2 (-X, 180 deg) 반대 방향 진입 차단 확인
    z1 = zm.update(2.50, -2.60, 0.0)
    assert z1 is not None and z1.zone_id == 'aisle1_zone1'
    assert zm.update(5.55, -2.60, 0.0) is None
    assert zm.update(2.50, -1.30, 0.0) is None  # aisle2_zone1은 180 deg만 허용

    z2 = zm.update(2.50, -1.30, math.pi)
    assert z2 is not None and z2.zone_id == 'aisle2_zone1'

    # 선회 지점(x=-0.90, x=5.85)은 모든 구역 x=[0.0, 5.0] + margin(0.50) 바깥에 있어야 함
    margin = 0.50
    for turn_x in (-0.90, 5.85):
        for z in zm.zones.values():
            assert not ((z.x1 - margin) <= turn_x <= (z.x2 + margin))
