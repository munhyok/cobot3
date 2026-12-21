"""reachability 단독 테스트.  python3 test/test_reachability.py"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

from _common import (ARM, CRATE_POSE, DEPTH, INNER_X, INNER_Y, OPEN_AXIS, Z_HOVER, Z_LOW, ZONE_CENTERS, ZONE_PITCH,  # noqa: E402
                     crate_pose_long, run_all)
from strawberry_place.core.arm_kinematics import invert_pose, solve_ik  # noqa: E402
from strawberry_place.core.collision_world import CollisionWorld, crate_boxes, zone_pile_boxes  # noqa: E402
from strawberry_place.core.reachability import (  # noqa: E402
    ReachCache, ReachParams, ShootParams, build_reach_table, camera_height, default_seeds, look_at_pose,
    shoot_grasp_poses, tilt_direction, tool_down_pose, tool_tilt_pose)

TABLE = build_reach_table(ARM, CRATE_POSE, ZONE_CENTERS, OPEN_AXIS)
LONG5, LONG10 = crate_pose_long(0.05), crate_pose_long(0.10)
AXIS_YAW = math.pi / 2  # 손가락 축 = 상자 y (짧은 변)
COLUMN = [i % 5 for i in range(15)]  # 구역 id → 열 (0 = 팔 쪽, 4 = 가장 먼 열)


def _free(pose, tool_margin=0.003):
    world = CollisionWorld(ARM, crate_boxes(pose, INNER_X, INNER_Y, DEPTH))
    return lambda q: not world.check(q, with_berry=False, tool_margin=tool_margin, released=True)


LONG5_TABLE = build_reach_table(ARM, LONG5, ZONE_CENTERS, OPEN_AXIS, is_free=_free(LONG5))
LONG10_TABLE = build_reach_table(ARM, LONG10, ZONE_CENTERS, OPEN_AXIS, is_free=_free(LONG10))


def test_tool_down_pose_axes():
    t = tool_down_pose(np.eye(4), (0.05, -0.02), 0.19, math.pi / 2)
    assert np.allclose(t[:3, 3], (0.05, -0.02, 0.19))
    assert np.allclose(t[:3, 2], (0, 0, -1)) and np.allclose(t[:3, 0], (0, 1, 0), atol=1e-12)
    assert abs(np.linalg.det(t[:3, :3]) - 1) < 1e-12


def test_tilt_pose_axes_and_shift():
    away = (1.0, 0.0)
    flat = tool_tilt_pose(np.eye(4), (0.05, -0.02), 0.19, AXIS_YAW, 0.0, away, 0.03)
    assert np.allclose(flat, tool_down_pose(np.eye(4), (0.05, -0.02), 0.19, AXIS_YAW))  # 0°면 기존 자세 그대로
    th = math.radians(30)
    t = tool_tilt_pose(np.eye(4), (0.05, -0.02), 0.19, AXIS_YAW, th, away, 0.03)
    assert np.allclose(t[:3, 0], (0, 1, 0), atol=1e-12)  # 손가락 축은 그대로 (상자 짧은 변)
    assert np.allclose(t[:3, 2], (math.sin(th), 0, -math.cos(th)))  # 손끝이 팔에서 먼 쪽으로 30°
    assert abs(np.linalg.det(t[:3, :3]) - 1) < 1e-12
    assert np.allclose(t[:3, 3], (0.05 - 0.03 * math.sin(th), -0.02, 0.19))  # 파지점은 팔 쪽으로 당김
    for bad in (lambda: tool_tilt_pose(np.eye(4), (0, 0), 0.1, AXIS_YAW, th),
                lambda: tool_tilt_pose(np.eye(4), (0, 0), 0.1, AXIS_YAW, th, (0.0, 1.0))):
        try:
            bad()
        except ValueError:
            continue
        raise AssertionError("잘못된 기울일 방향을 받아들임")


def test_tilt_direction_from_arm_side():
    assert tilt_direction(CRATE_POSE, AXIS_YAW) is None  # 가로: 팔이 손가락 축 방향 → 기울이지 않는다
    assert np.allclose(tilt_direction(LONG5, AXIS_YAW), (1, 0))  # 세로: 팔이 −X 쪽 → +X로 기운다
    flipped = LONG5.copy()
    flipped[:3, :3] = [[-1, 0, 0], [0, -1, 0], [0, 0, 1]]  # 상자를 180° 돌려 실음 → 팔이 +X 쪽
    assert np.allclose(tilt_direction(flipped, AXIS_YAW), (-1, 0))


def test_long_layout_needs_tilt_for_far_columns():
    """세로 배치: 수직 자세만으로는 먼 열이 닿지 않는다."""
    vertical = ReachParams(tilt_options=(0.0,))
    t5 = build_reach_table(ARM, LONG5, ZONE_CENTERS, OPEN_AXIS, vertical)
    assert {COLUMN[i] for i in t5.reachable_ids} == {0, 1, 2} and len(t5.reachable_ids) == 9
    t10 = build_reach_table(ARM, LONG10, ZONE_CENTERS, OPEN_AXIS, vertical)
    assert {COLUMN[i] for i in t10.reachable_ids} == {0, 1} and len(t10.reachable_ids) == 6


def test_long_layout_all_zones_with_tilt():
    """기울이면 15구역 모두 닿는다 (벽·손목 카메라 충돌 검사 포함). 가까운 열은 수직 그대로."""
    for table, near, limit in ((LONG5_TABLE, 3, 30), (LONG10_TABLE, 2, 35)):
        assert table.reachable_ids == tuple(range(15)), [(z.zone_id, z.reason) for z in table.zones if not z.reachable]
        deg = [round(math.degrees(z.tilt)) for z in table.zones]
        assert all(d == 0 for d, c in zip(deg, COLUMN) if c < near), deg
        assert all(d > 0 for d, c in zip(deg, COLUMN) if c == 4) and max(deg) <= limit, deg
        assert all(deg[i] <= deg[i + 1] for i in range(15) if COLUMN[i] < 4), deg  # 멀수록 더 기울인다
    assert max(math.degrees(z.tilt) for z in LONG5_TABLE.zones if COLUMN[z.zone_id] == 3) <= 15


def test_tilted_entries_are_consistent():
    p = ReachParams()
    away = tilt_direction(LONG10, AXIS_YAW)
    for z in LONG10_TABLE.zones:
        c = ZONE_CENTERS[z.zone_id]
        for q, height in ((z.q_hover, p.z_hover), (z.q_low, p.z_low)):
            want = tool_tilt_pose(LONG10, c, height, z.yaw, z.tilt, away, p.tilt_shift)
            got = ARM.fk(q)
            assert np.linalg.norm(got[:3, 3] - want[:3, 3]) < 3e-4 and np.allclose(got[:3, :3], want[:3, :3], atol=2e-3)
        d = invert_pose(LONG10) @ ARM.fk(z.q_low) - invert_pose(LONG10) @ ARM.fk(z.q_hover)
        assert np.allclose(d[:2, 3], 0, atol=5e-4)  # 기울여도 하강은 수직
        pull = c[0] - (invert_pose(LONG10) @ ARM.fk(z.q_low))[0, 3]
        assert abs(pull - p.tilt_shift * math.sin(z.tilt)) < 5e-4  # 파지점 보정 = 0.0325 × sin(기울기)
        assert z.limit_margin >= p.limit_margin


def test_tilted_wrist_keeps_camera_on_top():
    """기울였을 때 두 손목 방향이 다 되면 카메라가 위로 가는 쪽을 고른다."""
    away = tilt_direction(LONG5, AXIS_YAW)
    tilted = [z for z in LONG5_TABLE.zones if z.tilt > 0]
    assert tilted
    for z in tilted:
        c = ZONE_CENTERS[z.zone_id]
        mine = camera_height(LONG5, tool_tilt_pose(LONG5, c, 0.1, z.yaw, z.tilt, away))
        other = camera_height(LONG5, tool_tilt_pose(LONG5, c, 0.1, z.yaw + math.pi, z.tilt, away))
        assert mine > other and mine > 0.15, (z.zone_id, mine, other)


def test_neighbour_piles_one_layer_higher_do_not_block():
    """놓는 구역보다 이웃 구역이 한 층(35 mm) 높게 차 있어도 기울인 손가락·카메라가 닿지 않는다."""
    for pose, table in ((LONG5, LONG5_TABLE), (LONG10, LONG10_TABLE)):
        walls = crate_boxes(pose, INNER_X, INNER_Y, DEPTH)
        for h in (0.0, 0.040):
            worlds = {i: CollisionWorld(ARM, walls + zone_pile_boxes(pose, ZONE_CENTERS, ZONE_PITCH, h + 0.035, skip=i))
                      for i in (3, 4, 9)}
            free = lambda i, q: not worlds[i].check(q, with_berry=False, tool_margin=0.003, released=True)  # noqa: E731
            t = build_reach_table(ARM, pose, ZONE_CENTERS, OPEN_AXIS, ReachParams(z_low=h + 0.042),
                                  is_free_zone=lambda i, q: i not in worlds or free(i, q))
            assert t.reachable_ids == tuple(range(15)), (h, t.unreachable_ids)
            # 필요한 기울기는 한 단계(5°) 안에서 같다. 간격 10 cm의 구역 4는 빈 상자에서 35°(30°는 팔 링크가
            # 가까운 벽에 걸림), 40 mm 찬 높이에서는 손이 덜 내려가 30°로 된다.
            for z, z0 in zip(t.zones, table.zones):
                assert abs(z.tilt - z0.tilt) <= math.radians(5.0) + 1e-9, (h, z.zone_id, z.tilt, z0.tilt)


def test_neighbour_piles_to_the_rim_block_the_far_column():
    """알려진 한계: 빈 먼 열 구역에 놓는데 팔 쪽 이웃이 림(77 mm)까지 차 있으면 기울인 손가락이 이웃 더미에 닿는다.

    구역 선택이 채움 비율이 낮은 곳부터라 실제로는 이런 높이 차가 생기지 않지만, 생기면 계획 단계에서 막혀야 한다.
    """
    world = CollisionWorld(ARM, crate_boxes(LONG5, INNER_X, INNER_Y, DEPTH)
                           + zone_pile_boxes(LONG5, ZONE_CENTERS, ZONE_PITCH, DEPTH, skip=4))
    free = lambda q: not world.check(q, with_berry=False, tool_margin=0.003, released=True)  # noqa: E731
    t = build_reach_table(ARM, LONG5, ZONE_CENTERS[:5], OPEN_AXIS, is_free=free)
    assert not t[4].reachable and t[4].reason == "COLLISION"


def test_all_15_zones_reachable_at_5cm_gap():
    assert TABLE.reachable_ids == tuple(range(15)), TABLE.unreachable_ids
    p = ReachParams()
    assert abs(p.z_hover - Z_HOVER) < 1e-12 and abs(p.z_low - Z_LOW) < 1e-12


def test_far_row_lost_when_gap_grows():
    """간격이 6 cm 더 벌어지면 팔에서 먼 줄(상자 y = −0.09)부터 닿지 않는다.

    파지점을 link_6 + 0.244로 맞춘 뒤(2026-12-14) 손목이 24 mm 더 높이 있어야 해서 닿는 범위가 줄었다.
    10 cm에서는 먼 줄 5개에 가운데 줄 2개(5, 9)까지 닿지 않는다.
    """
    far = CRATE_POSE.copy()
    far[0, 3] += 0.06
    t = build_reach_table(ARM, far, ZONE_CENTERS, OPEN_AXIS)
    lost = set(t.unreachable_ids)
    assert lost and lost <= {0, 1, 2, 3, 4}, lost  # 먼 줄 구역만
    assert {5, 6, 7, 8, 9, 10, 11, 12, 13, 14} <= set(t.reachable_ids)
    very_far = CRATE_POSE.copy()
    very_far[0, 3] += 0.40
    assert build_reach_table(ARM, very_far, ZONE_CENTERS, OPEN_AXIS).reachable_ids == ()


def test_reachable_entries_are_consistent():
    p = ReachParams()
    for z in TABLE.zones:
        for q, height in ((z.q_hover, p.z_hover), (z.q_low, p.z_low)):
            want = tool_down_pose(CRATE_POSE, ZONE_CENTERS[z.zone_id], height, z.yaw)
            assert np.linalg.norm(ARM.fk(q)[:3, 3] - want[:3, 3]) < 3e-4
            assert ARM.within_limits(q)
        assert z.limit_margin >= p.limit_margin
        assert np.max(np.abs(z.q_low - z.q_hover)) < 1.0  # 하강 중 자세가 뒤집히지 않음


def test_collision_filter():
    world = CollisionWorld(ARM, crate_boxes(CRATE_POSE, INNER_X, INNER_Y, DEPTH))
    free = lambda q: not world.check(q, with_berry=False, tool_margin=0.003, released=True)  # noqa: E731
    t = build_reach_table(ARM, CRATE_POSE, ZONE_CENTERS, OPEN_AXIS, is_free=free)
    assert t.reachable_ids == TABLE.reachable_ids  # 벌린 손가락으로 가장자리 구역까지 내려가도 벽에 안 닿음
    assert all(z.tilt == 0.0 for z in t.zones)  # 가로 배치는 기울이지 않는다
    blocked = build_reach_table(ARM, CRATE_POSE, ZONE_CENTERS[:3], OPEN_AXIS, is_free=lambda q: False)
    assert blocked.reachable_ids == () and blocked[0].reason == "COLLISION"


def test_look_at_pose_and_shoot_candidates():
    cam = look_at_pose((0.0, 0.30, 0.50), (0.0, 0.0, 0.0))
    z = np.array([0.0, -0.30, -0.50]) / math.hypot(0.30, 0.50)
    assert np.allclose(cam[:3, 2], z) and np.allclose(cam[:3, 3], (0.0, 0.30, 0.50))
    assert abs(cam[2, 1]) > 0.3 and cam[2, 1] < 0  # 영상 아래(y)가 상자 아래쪽
    rolled = look_at_pose((0.0, 0.30, 0.50), (0.0, 0.0, 0.0), roll=math.pi)
    assert np.allclose(rolled[:3, 2], z) and np.allclose(rolled[:3, 0], -cam[:3, 0])
    shoot = ShootParams()
    poses = shoot_grasp_poses(CRATE_POSE, shoot)
    assert len(poses) == len(shoot.eyes) * len(shoot.rolls)
    grasp, cam0 = poses[0]
    # 파지 자세 · (파지 → 카메라) = 팔 기준 카메라 자세 = 상자 자세 · 상자 기준 카메라 자세
    assert np.allclose(grasp @ shoot.t_grasp_cam, CRATE_POSE @ cam0)
    assert np.linalg.norm(cam0[:3, 3]) > 0.52  # D455 최소 거리 이상
    r = solve_ik(ARM, grasp, default_seeds(grasp))
    assert r.success  # 공칭 촬영 자세에 팔이 닿는다 (가정한 카메라 장착 위치 기준)
    seen = invert_pose(CRATE_POSE) @ ARM.fk(r.q) @ shoot.t_grasp_cam
    assert np.allclose(seen, cam0, atol=1e-3)


def test_cache_reuses_table_for_same_stop():
    cache = ReachCache(lambda t: build_reach_table(ARM, t, ZONE_CENTERS[:2], OPEN_AXIS))
    a = cache.get(CRATE_POSE)
    near = CRATE_POSE.copy()
    near[0, 3] += 0.002
    assert cache.get(near) is a and cache.builds == 1
    moved = CRATE_POSE.copy()
    moved[0, 3] += 0.02
    assert cache.get(moved) is not a and cache.builds == 2


def test_bad_arguments():
    for call in (lambda: build_reach_table(ARM, CRATE_POSE, ZONE_CENTERS, "z"),
                 lambda: ReachParams(z_hover=0.03, z_low=0.09),
                 lambda: ReachParams(tilt_options=()),
                 lambda: ReachParams(tilt_options=(math.pi / 2,)),
                 lambda: ShootParams(eyes=()),
                 lambda: look_at_pose((0, 0, 1), (0, 0, 0))):
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 입력을 받아들임")


if __name__ == "__main__":
    sys.exit(run_all(globals()))
