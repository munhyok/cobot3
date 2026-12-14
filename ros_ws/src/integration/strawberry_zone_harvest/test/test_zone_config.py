"""zones_v2.yaml 구역 계산(정지 위치, 순서, 관측 자세, 중복 판정) 테스트."""

import math
from pathlib import Path

import pytest

from strawberry_zone_harvest.zone_config import (
    is_duplicate_point,
    load_zone_plan,
    scan_poses_rad,
)

ZONES_YAML = Path(__file__).resolve().parents[1] / 'config' / 'zones_v2.yaml'


@pytest.fixture(scope='module')
def plan():
    return load_zone_plan(str(ZONES_YAML))


def test_two_zones_per_aisle_ten_total(plan) -> None:
    assert len(plan.zones) == 10
    assert [z.zone_id for z in plan.zones[:4]] == [
        'aisle0_z1', 'aisle0_z2', 'aisle1_z2', 'aisle1_z1',
    ]


def test_zone_length_covers_berry_span_without_gap(plan) -> None:
    aisle0 = [z for z in plan.zones if z.aisle_id == 'aisle0']
    assert aisle0[0].x_min == pytest.approx(-0.13)
    assert aisle0[0].x_max == pytest.approx(aisle0[1].x_min)
    assert aisle0[1].x_max == pytest.approx(1.11)
    assert aisle0[0].x_max - aisle0[0].x_min == pytest.approx(0.62)


def test_stop_is_zone_center(plan) -> None:
    z = plan.zones[0]
    assert z.stop_x == pytest.approx((z.x_min + z.x_max) / 2.0)
    assert z.stop_y == pytest.approx(-3.06)
    assert z.y_min == pytest.approx(-3.06 - 0.45)
    assert z.y_max == pytest.approx(-3.06 + 0.45)


def test_serpentine_order_follows_heading(plan) -> None:
    aisle1 = [z for z in plan.zones if z.aisle_id == 'aisle1']
    assert aisle1[0].stop_x > aisle1[1].stop_x  # 서쪽(-X) 진행
    assert aisle1[0].yaw_rad == pytest.approx(math.pi)
    assert plan.zones[0].yaw_rad == pytest.approx(0.0)


def test_sides_per_zone(plan) -> None:
    assert plan.zones[0].sides == ('left',)
    assert plan.zones[-1].sides == ('right',)
    assert plan.zones[2].sides == ('left', 'right')


def test_scan_poses_left_and_right(plan) -> None:
    left = scan_poses_rad(plan.arm, 'left')
    right = scan_poses_rad(plan.arm, 'right')
    assert len(left) == 3 and len(right) == 3
    assert math.degrees(left[0][0]) == pytest.approx(77.3)
    assert math.degrees(left[1][0]) == pytest.approx(92.3)
    assert math.degrees(right[0][0]) == pytest.approx(77.3 - 180.0)
    assert left[0][1:] == right[0][1:]


def test_unknown_side_rejected(plan) -> None:
    with pytest.raises(ValueError):
        scan_poses_rad(plan.arm, 'front')


def test_duplicate_point_within_tolerance() -> None:
    done = [(0.10, 0.40, 0.25)]
    assert is_duplicate_point((0.11, 0.41, 0.25), done, tol_m=0.03)
    assert not is_duplicate_point((0.20, 0.40, 0.25), done, tol_m=0.03)
    assert not is_duplicate_point((0.0, 0.0, 0.0), [], tol_m=0.03)
