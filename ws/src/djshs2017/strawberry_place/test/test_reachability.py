"""reachability 단독 테스트.  python3 test/test_reachability.py"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

from _common import ARM, CRATE_POSE, DEPTH, INNER_X, INNER_Y, OPEN_AXIS, Z_HOVER, Z_LOW, ZONE_CENTERS, run_all  # noqa: E402
from strawberry_place.core.arm_kinematics import invert_pose, solve_ik  # noqa: E402
from strawberry_place.core.collision_world import CollisionWorld, crate_boxes  # noqa: E402
from strawberry_place.core.reachability import (  # noqa: E402
    ReachCache, ReachParams, ShootParams, build_reach_table, default_seeds, look_at_pose, shoot_grasp_poses,
    tool_down_pose)

TABLE = build_reach_table(ARM, CRATE_POSE, ZONE_CENTERS, OPEN_AXIS)


def test_tool_down_pose_axes():
    t = tool_down_pose(np.eye(4), (0.05, -0.02), 0.19, math.pi / 2)
    assert np.allclose(t[:3, 3], (0.05, -0.02, 0.19))
    assert np.allclose(t[:3, 2], (0, 0, -1)) and np.allclose(t[:3, 0], (0, 1, 0), atol=1e-12)
    assert abs(np.linalg.det(t[:3, :3]) - 1) < 1e-12


def test_all_15_zones_reachable_at_5cm_gap():
    assert TABLE.reachable_ids == tuple(range(15)), TABLE.unreachable_ids
    p = ReachParams()
    assert abs(p.z_hover - Z_HOVER) < 1e-12 and abs(p.z_low - Z_LOW) < 1e-12


def test_far_row_lost_when_gap_grows():
    """간격이 10 cm 더 벌어지면 팔에서 먼 줄(상자 y = −0.09)부터 닿지 않는다."""
    far = CRATE_POSE.copy()
    far[0, 3] += 0.10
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
                 lambda: ShootParams(eyes=()),
                 lambda: look_at_pose((0, 0, 1), (0, 0, 0))):
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 입력을 받아들임")


if __name__ == "__main__":
    sys.exit(run_all(globals()))
