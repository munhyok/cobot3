"""zones_v2.yaml 구역 계산(정지 위치, 순서, 관측 자세, 중복 판정) 테스트."""

import math
from pathlib import Path

import pytest

from strawberry_zone_harvest_v2.zone_config import (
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
    assert len(left) == 6 and len(right) == 6           # 좌우 3 x 위아래 2
    assert math.degrees(left[0][0]) == pytest.approx(72.92)
    assert math.degrees(left[1][0]) == pytest.approx(87.91)
    assert math.degrees(right[0][0]) == pytest.approx(72.92 - 180.0)
    for lq, rq in zip(left, right):
        assert lq[1:] == rq[1:]


def test_scan_poses_look_in_six_directions_with_upright_image(plan) -> None:
    """6자세: 카메라 위치 같고, 방위 -15/0/+15° x 아래 22/32°, 영상 위쪽 = 월드 위쪽, 카메라가 그리퍼 위."""
    import numpy as np
    from strawberry_harvest.m0609_kinematics import M0609Kinematics

    from strawberry_zone_harvest_v2.approach_planner import (
        camera_height_above_gripper,
        min_camera_height_on_joint_line,
    )

    kin = M0609Kinematics()
    arm = plan.arm
    off = np.array(arm.camera_offset_link6_m)
    looks = set()
    prev = np.radians(arm.home_pose_deg)
    for q in scan_poses_rad(arm, 'left'):
        p, rot = kin.forward_kinematics(np.array(q))
        cam = p + rot @ (off - np.array([0.0, 0.0, 0.244]))
        fwd, up = rot[:, 2], rot[:, 1]              # 장착 기울기 0: 시선 = 툴 +Z, 영상 위 = 툴 +Y
        assert cam == pytest.approx([0.0, 0.0, 0.60], abs=0.005)
        yaw = math.degrees(math.atan2(fwd[1], fwd[0])) - 90.0
        down = math.degrees(math.asin(-fwd[2]))
        looks.add((round(yaw), round(down)))
        side = np.cross(fwd, np.array([0.0, 0.0, 1.0]))
        assert abs(float(up @ side)) < 0.01          # 영상이 기울지 않음
        assert up[2] > 0.0                           # 뒤집히지 않음
        assert camera_height_above_gripper(kin, q, off) >= arm.min_camera_above_m
        assert min_camera_height_on_joint_line(kin, prev, q, off) >= arm.min_camera_above_m
        prev = np.array(q)
    assert looks == {(y, d) for y in (-15, 0, 15) for d in (22, 32)}


def test_unknown_side_rejected(plan) -> None:
    with pytest.raises(ValueError):
        scan_poses_rad(plan.arm, 'front')


def test_duplicate_point_within_tolerance() -> None:
    done = [(0.10, 0.40, 0.25)]
    assert is_duplicate_point((0.11, 0.41, 0.25), done, tol_m=0.03)
    assert not is_duplicate_point((0.20, 0.40, 0.25), done, tol_m=0.03)
    assert not is_duplicate_point((0.0, 0.0, 0.0), [], tol_m=0.03)
