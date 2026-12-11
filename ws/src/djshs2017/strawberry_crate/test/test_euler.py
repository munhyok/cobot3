"""euler 단독 테스트: 회전 행렬 ↔ RPY(ROS) ↔ 쿼터니언, ROS·Isaac 경계 함수.

    python3 test/test_euler.py
    python3 -m pytest test/test_euler.py -q
"""

from __future__ import annotations

import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import numpy as np  # noqa: E402

from strawberry_crate.core.crate_pose import CratePose  # noqa: E402
from strawberry_crate.core.euler import (  # noqa: E402
    fill_pose_msg,
    isaac_orientation_to_rpy,
    isaac_pose_to_matrix,
    matrix_to_isaac_orientation,
    pose_msg_to_matrix,
    pose_msg_to_xyz_rpy,
    rpy_to_isaac_orientation,
    matrix_to_quat,
    matrix_to_rpy,
    matrix_to_xyz_rpy,
    quat_to_matrix,
    quat_to_rpy,
    rot_x,
    rot_y,
    rot_z,
    rpy_to_matrix,
    rpy_to_quat,
    xyz_rpy_to_matrix,
)


def _random_rotations(n: int, seed: int = 0):
    rng = np.random.default_rng(seed)
    for _ in range(n):
        q = rng.normal(size=4)
        yield quat_to_matrix(q / np.linalg.norm(q))


def test_hand_computed():
    # yaw 90°: x축이 +y로 간다
    assert np.allclose(rpy_to_matrix((0, 0, np.pi / 2)), [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-12)
    # roll·pitch·yaw 하나씩은 축 회전 하나와 같다
    assert np.allclose(rpy_to_matrix((0.3, 0, 0)), rot_x(0.3))
    assert np.allclose(rpy_to_matrix((0, 0.3, 0)), rot_y(0.3))
    assert np.allclose(rpy_to_matrix((0, 0, 0.3)), rot_z(0.3))
    assert np.allclose(matrix_to_rpy(np.eye(3)), 0)


def test_rpy_round_trip():
    rng = np.random.default_rng(1)
    for _ in range(200):  # 각 → 행렬 → 각 (pitch가 ±90° 안쪽이면 같은 숫자로 돌아온다)
        rpy = rng.uniform((-np.pi, -np.pi / 2 + 1e-3, -np.pi), (np.pi, np.pi / 2 - 1e-3, np.pi))
        assert np.allclose(matrix_to_rpy(rpy_to_matrix(rpy)), rpy, atol=1e-9)
    for r in _random_rotations(200):  # 행렬 → 각 → 행렬
        rpy = matrix_to_rpy(r)
        assert abs(rpy[1]) <= np.pi / 2 + 1e-12
        assert np.allclose(rpy_to_matrix(rpy), r, atol=1e-9)


def test_singularities():
    # RPY 짐벌락 (pitch = ±90°): roll = 0, 행렬은 그대로 복원
    for pitch in (np.pi / 2, -np.pi / 2):
        for roll, yaw in ((0.4, -1.1), (-2.0, 0.7), (0.0, 0.0)):
            r = rpy_to_matrix((roll, pitch, yaw))
            out = matrix_to_rpy(r)
            assert out[0] == 0.0 and np.isclose(out[1], pitch)
            assert np.allclose(rpy_to_matrix(out), r, atol=1e-9)


def test_quaternion_agrees():
    for r in _random_rotations(100, seed=4):
        q = matrix_to_quat(r)
        assert np.allclose(rpy_to_matrix(quat_to_rpy(q)), r, atol=1e-9)
        assert np.allclose(rpy_to_quat(matrix_to_rpy(r)), q, atol=1e-9)
    # yaw만 있는 쿼터니언 (zone_manager가 쓰던 식): z = sin(yaw/2), w = cos(yaw/2)
    yaw = 0.8
    assert np.allclose(quat_to_rpy((0, 0, np.sin(yaw / 2), np.cos(yaw / 2))), (0, 0, yaw), atol=1e-12)


def test_xyz_rpy():
    t = xyz_rpy_to_matrix((0.4, -0.1, 0.25), (0.1, -0.2, 0.3))
    xyz, rpy = matrix_to_xyz_rpy(t)
    assert np.allclose(xyz, (0.4, -0.1, 0.25)) and np.allclose(rpy, (0.1, -0.2, 0.3), atol=1e-12)


def test_boundary_functions():
    from types import SimpleNamespace

    t = xyz_rpy_to_matrix((1.0, -2.0, 0.5), (0.2, -0.4, 2.5))
    # ROS Pose 메시지: 써 넣고 다시 읽으면 같은 변환
    msg = SimpleNamespace(position=SimpleNamespace(), orientation=SimpleNamespace())
    fill_pose_msg(msg, t)
    assert np.allclose(pose_msg_to_matrix(msg), t, atol=1e-12)
    xyz, rpy = pose_msg_to_xyz_rpy(msg)
    assert np.allclose(xyz, (1.0, -2.0, 0.5)) and np.allclose(rpy, (0.2, -0.4, 2.5), atol=1e-12)
    # Isaac 자세 값은 (w, x, y, z) 순서 — ROS 메시지와 w 위치가 다르다
    ori = matrix_to_isaac_orientation(t)
    assert np.allclose(ori, (msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z))
    assert np.allclose(isaac_pose_to_matrix(t[:3, 3], ori), t, atol=1e-12)
    yaw = 0.8  # yaw만: (cos(yaw/2), 0, 0, sin(yaw/2))
    assert np.allclose(rpy_to_isaac_orientation((0, 0, yaw)), (np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)), atol=1e-12)
    assert np.allclose(isaac_orientation_to_rpy(ori), (0.2, -0.4, 2.5), atol=1e-12)


def test_crate_pose_properties():
    t = xyz_rpy_to_matrix((1.9, 0.0, 0.15), (0, 0, np.radians(30)))
    res = CratePose(True, t_arm_seat=t)
    assert np.allclose(res.rpy, (0, 0, np.radians(30)), atol=1e-12)
    bad = CratePose(False, "TF_INVALID", "정지 아님")
    assert bad.rpy is None


def test_bad_inputs():
    bad = [lambda: matrix_to_rpy(np.eye(2)),
           lambda: matrix_to_rpy(np.zeros((3, 4))),
           lambda: matrix_to_xyz_rpy(np.eye(3)),
           lambda: quat_to_matrix([0, 0, 0, 0])]
    for call in bad:
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 입력을 받아들임")


def _run_all() -> int:
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {e!r}")
    print(f"\n{len(tests) - failed}/{len(tests)} 통과")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(_run_all())
