"""arm_kinematics 단독 테스트.  python3 test/test_arm_kinematics.py"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402
from _common import ARM, HOME, run_all  # noqa: E402

from strawberry_place.core.arm_kinematics import (  # noqa: E402
    ik_path, interpolate_line, invert_pose, rotation_angle_deg, solve_ik)


def test_fk_matches_urdf_dimensions():
    # 모두 0: 팔이 수직으로 선다. 파지 위치 높이 = 0.1345 + 0.411 + 0.368 + 0.121 + 0.185 + 0.059(닫힌 패드 중심, link_6 + 0.244)
    t = ARM.fk(np.zeros(6))
    assert abs(t[2, 3] - 1.2785) < 1e-3 and abs(t[0, 3]) < 1e-3, t[:3, 3]
    # HOME: 손끝이 아래(−z)를 본다
    t = ARM.fk(HOME)
    assert t[2, 2] < -0.999 and abs(t[0, 3] - 0.368) < 2e-3, t


def test_ik_round_trip_random_poses():
    rng = np.random.default_rng(0)
    solved = 0
    for _ in range(40):
        q = rng.uniform([-2, -1, 0.3, -2, 0.3, -2], [2, 1, 2.3, 2, 2.0, 2])
        target = ARM.fk(q)
        r = solve_ik(ARM, target, [q + rng.normal(0, 0.2, 6), HOME])
        if r.success:
            solved += 1
            got = ARM.fk(r.q)
            assert np.linalg.norm(got[:3, 3] - target[:3, 3]) < 2e-4
            assert rotation_angle_deg(got[:3, :3], target[:3, :3]) < 0.1
            assert ARM.within_limits(r.q)
    assert solved >= 38, solved


def test_ik_does_not_accept_flipped_orientation():
    # 손끝이 위를 보는 씨앗에서 시작해도 아래를 보는 목표의 해는 각도 오차가 작아야 한다
    target = ARM.fk(HOME)
    r = solve_ik(ARM, target, [np.radians([0, 0, 90, 0, -90, 0]), HOME])
    assert r.success and rotation_angle_deg(ARM.fk(r.q)[:3, :3], target[:3, :3]) < 0.1


def test_unreachable_target_reports_failure():
    target = ARM.fk(HOME).copy()
    target[0, 3] = 1.5  # 팔 길이 밖
    r = solve_ik(ARM, target, [HOME])
    assert not r.success and r.position_error > 0.1


def test_ik_path_straight_line_and_jump_guard():
    start = ARM.fk(HOME)
    end = start[:3, 3] + np.array([0.10, 0.05, -0.10])
    poses = interpolate_line(start, end, 0.01)
    path = ik_path(ARM, poses, HOME)
    assert path is not None and len(path) == len(poses)
    for q, pose in zip(path, poses):
        assert np.linalg.norm(ARM.fk(q)[:3, 3] - pose[:3, 3]) < 2e-4
    assert max(np.max(np.abs(b - a)) for a, b in zip([HOME, *path], path)) < 0.1
    far = interpolate_line(start, start[:3, 3] + np.array([1.0, 0, 0]), 0.05)
    assert ik_path(ARM, far, HOME) is None


def test_spheres_and_helpers():
    c, r = ARM.sphere_world(HOME)
    assert c.shape == (len(r), 3) and len(r) == len(ARM.sphere_links) > 30
    m = ARM.fk(HOME)
    assert np.allclose(invert_pose(m) @ m, np.eye(4), atol=1e-12)
    try:
        ARM.fk(np.zeros(5))
    except ValueError:
        return
    raise AssertionError("관절 수가 다른 입력을 받아들임")


if __name__ == "__main__":
    sys.exit(run_all(globals()))
