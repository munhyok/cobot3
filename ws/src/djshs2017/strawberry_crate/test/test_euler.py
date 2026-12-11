"""euler 단독 테스트: 회전 행렬 ↔ RPY(ROS) ↔ ZYZ(두산 posx) ↔ 쿼터니언.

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
    matrix_to_posx,
    matrix_to_quat,
    matrix_to_rpy,
    matrix_to_xyz_rpy,
    matrix_to_zyz,
    posx_to_matrix,
    quat_to_matrix,
    quat_to_rpy,
    quat_to_zyz,
    rot_x,
    rot_y,
    rot_z,
    rpy_to_matrix,
    rpy_to_quat,
    xyz_rpy_to_matrix,
    zyz_to_matrix,
    zyz_to_quat,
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
    # 두산 툴 아래 보기 [0, 180, 0]: 툴 z가 베이스 −z
    down = zyz_to_matrix((0, 180, 0))
    assert np.allclose(down, np.diag([-1.0, 1.0, -1.0]), atol=1e-12)
    # ZYZ (90, 90, 0): 툴 z가 베이스 +y
    assert np.allclose(zyz_to_matrix((90, 90, 0))[:, 2], (0, 1, 0), atol=1e-12)
    assert np.allclose(matrix_to_rpy(np.eye(3)), 0) and np.allclose(matrix_to_zyz(np.eye(3)), 0)


def test_rpy_round_trip():
    rng = np.random.default_rng(1)
    for _ in range(200):  # 각 → 행렬 → 각 (pitch가 ±90° 안쪽이면 같은 숫자로 돌아온다)
        rpy = rng.uniform((-np.pi, -np.pi / 2 + 1e-3, -np.pi), (np.pi, np.pi / 2 - 1e-3, np.pi))
        assert np.allclose(matrix_to_rpy(rpy_to_matrix(rpy)), rpy, atol=1e-9)
    for r in _random_rotations(200):  # 행렬 → 각 → 행렬
        rpy = matrix_to_rpy(r)
        assert abs(rpy[1]) <= np.pi / 2 + 1e-12
        assert np.allclose(rpy_to_matrix(rpy), r, atol=1e-9)


def test_zyz_round_trip():
    rng = np.random.default_rng(2)
    for _ in range(200):
        abc = rng.uniform((-180, 0.1, -180), (180, 179.9, 180))
        assert np.allclose(matrix_to_zyz(zyz_to_matrix(abc)), abc, atol=1e-7)
    for r in _random_rotations(200, seed=3):
        abc = matrix_to_zyz(r)
        assert 0.0 <= abc[1] <= 180.0
        assert np.allclose(zyz_to_matrix(abc), r, atol=1e-9)


def test_singularities():
    # RPY 짐벌락 (pitch = ±90°): roll = 0, 행렬은 그대로 복원
    for pitch in (np.pi / 2, -np.pi / 2):
        for roll, yaw in ((0.4, -1.1), (-2.0, 0.7), (0.0, 0.0)):
            r = rpy_to_matrix((roll, pitch, yaw))
            out = matrix_to_rpy(r)
            assert out[0] == 0.0 and np.isclose(out[1], pitch)
            assert np.allclose(rpy_to_matrix(out), r, atol=1e-9)
    # ZYZ 특이점 (B = 0°, 180°): C = 0, 행렬은 그대로 복원
    for b in (0.0, 180.0):
        for a, c in ((30.0, 50.0), (-120.0, 45.0), (0.0, 0.0)):
            r = zyz_to_matrix((a, b, c))
            out = matrix_to_zyz(r)
            assert out[2] == 0.0 and np.isclose(out[1], b)
            assert np.allclose(zyz_to_matrix(out), r, atol=1e-9)
    # 툴 아래 보기에서 yaw만 돌린 자세: A가 그 각이다 (B = 180°에서는 A − C만 정해진다)
    assert np.allclose(matrix_to_zyz(zyz_to_matrix((35.0, 180.0, 0.0))), (35.0, 180.0, 0.0), atol=1e-9)


def test_quaternion_agrees():
    for r in _random_rotations(100, seed=4):
        q = matrix_to_quat(r)
        assert np.allclose(rpy_to_matrix(quat_to_rpy(q)), r, atol=1e-9)
        assert np.allclose(zyz_to_matrix(quat_to_zyz(q)), r, atol=1e-9)
        assert np.allclose(rpy_to_quat(matrix_to_rpy(r)), q, atol=1e-9)
        assert np.allclose(zyz_to_quat(matrix_to_zyz(r)), q, atol=1e-9)
    # yaw만 있는 쿼터니언 (zone_manager가 쓰던 식): z = sin(yaw/2), w = cos(yaw/2)
    yaw = 0.8
    assert np.allclose(quat_to_rpy((0, 0, np.sin(yaw / 2), np.cos(yaw / 2))), (0, 0, yaw), atol=1e-12)


def test_posx():
    t = xyz_rpy_to_matrix((0.4, -0.1, 0.25), (0.1, -0.2, 0.3))
    posx = matrix_to_posx(t)
    assert posx.shape == (6,) and np.allclose(posx[:3], (400.0, -100.0, 250.0))  # m → mm
    assert np.allclose(posx_to_matrix(posx), t, atol=1e-9)
    xyz, rpy = matrix_to_xyz_rpy(t)
    assert np.allclose(xyz, (0.4, -0.1, 0.25)) and np.allclose(rpy, (0.1, -0.2, 0.3), atol=1e-12)
    # 팔 앞 0.5 m, 툴 아래 보기
    t_down = np.eye(4)
    t_down[:3, :3] = zyz_to_matrix((0, 180, 0))
    t_down[:3, 3] = (0.5, 0.0, 0.2)
    assert np.allclose(matrix_to_posx(t_down), (500, 0, 200, 0, 180, 0), atol=1e-9)


def test_crate_pose_properties():
    t = xyz_rpy_to_matrix((1.9, 0.0, 0.15), (0, 0, np.radians(30)))
    res = CratePose(True, t_arm_seat=t)
    assert np.allclose(res.rpy, (0, 0, np.radians(30)), atol=1e-12)
    assert np.allclose(res.posx, (1900, 0, 150, 30, 0, 0), atol=1e-9)  # 평면 yaw만 → A에 실린다
    bad = CratePose(False, "TF_INVALID", "정지 아님")
    assert bad.rpy is None and bad.posx is None


def test_bad_inputs():
    bad = [lambda: matrix_to_rpy(np.eye(2)),
           lambda: matrix_to_zyz(np.zeros((3, 4))),
           lambda: matrix_to_posx(np.eye(3)),
           lambda: posx_to_matrix([0, 0, 0, 0, 0]),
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
