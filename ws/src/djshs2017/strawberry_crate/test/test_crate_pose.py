"""crate_pose 단독 테스트 (설계 문서 4.4): 변환 계산, 정지 판정, TF_INVALID, ground_truth_noisy.

    python3 test/test_crate_pose.py
    python3 -m pytest test/test_crate_pose.py -q
"""

from __future__ import annotations

import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import numpy as np  # noqa: E402
import yaml  # noqa: E402

from strawberry_crate.core.camera_model import pose_from_xyz_rpy  # noqa: E402
from strawberry_crate.core.crate_pose import (  # noqa: E402
    CratePoseEstimator,
    PoseProviderParams,
    arm_to_crate,
    invert,
    matrix_to_quat,
    pose_config,
    pose_to_matrix,
    quat_to_matrix,
    yaw_deg,
)
from strawberry_crate.core.error_codes import TF_INVALID  # noqa: E402

T_ARM = pose_from_xyz_rpy((0.10, 0.0, 0.40), (0, 0, 0))  # 수확 로봇 → 팔
T_SEAT = pose_from_xyz_rpy((0.0, 0.0, 0.55), (0, 0, 0))  # MiR → 상자


def _planar(x, y, yaw_deg_):
    return pose_from_xyz_rpy((x, y, 0.0), (0, 0, np.radians(yaw_deg_)))


def test_quaternion_round_trip():
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        q = q if q[3] >= 0 else -q
        assert np.allclose(matrix_to_quat(quat_to_matrix(q)), q, atol=1e-9)
    assert np.allclose(quat_to_matrix([0, 0, np.sin(np.pi / 4), np.cos(np.pi / 4)]),
                       [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-12)
    t = pose_to_matrix((1, 2, 3), (0, 0, 0, 1))
    assert np.allclose(invert(t) @ t, np.eye(4))


def test_arm_to_crate_hand_computed():
    """수확 로봇 (2, 1) yaw 90°, MiR (2, 3) yaw 90° → MiR가 수확 로봇의 +X 2 m 앞, 같은 방향."""
    t = arm_to_crate(_planar(2, 1, 90), T_ARM, _planar(2, 3, 90), T_SEAT)
    # 팔은 수확 로봇 +X 0.10 m, 높이 0.40 → 상자는 팔 기준 x = 2 − 0.10 = 1.90, z = 0.55 − 0.40 = 0.15
    assert np.allclose(t[:3, 3], (1.90, 0.0, 0.15), atol=1e-12) and abs(yaw_deg(t)) < 1e-9
    # MiR가 수확 로봇 기준 30° 돌아 있으면 상자도 30°
    t2 = arm_to_crate(_planar(0, 0, 0), T_ARM, _planar(1.5, 0.5, 30), T_SEAT)
    assert abs(yaw_deg(t2) - 30.0) < 1e-9 and np.allclose(t2[:2, 3], (1.40, 0.5))


def _feed(est, t0, t1, harvest, mir, dt=1 / 30, mir_motion=None):
    t = t0
    while t <= t1 + 1e-9:
        est.update_harvest(t, harvest)
        est.update_mir(t, mir if mir_motion is None else mir_motion(t))
        t += dt
    return t - dt


def _still_estimator(source="ground_truth", seed=0, **kw):
    est = CratePoseEstimator(T_ARM, T_SEAT, source, PoseProviderParams(**kw), np.random.default_rng(seed))
    est.locked = True
    return est


def test_valid_only_after_still_window():
    est = _still_estimator()
    h, m = _planar(0, 0, 0), _planar(1.5, 0, 0)
    t = _feed(est, 0.0, 0.3, h, m)
    r = est.compute(t)
    assert not r.ok and r.error_code == TF_INVALID and "정지 확인 중" in r.reason
    t = _feed(est, t + 1 / 30, 0.6, h, m)
    r = est.compute(t)
    assert r.ok and np.allclose(r.t_arm_seat[:3, 3], (1.40, 0, 0.15)), r.reason


def test_moving_robot_is_invalid():
    est = _still_estimator()
    h = _planar(0, 0, 0)
    t = _feed(est, 0.0, 1.0, h, None, mir_motion=lambda s: _planar(1.5 + 0.02 * s, 0, 0))  # 2 cm/s
    r = est.compute(t)
    assert not r.ok and "MiR 움직임" in r.reason, r.reason
    est2 = _still_estimator()
    t = _feed(est2, 0.0, 1.0, h, None, mir_motion=lambda s: _planar(1.5, 0, 1.0 * s))  # 1°/s 회전 (창 0.5 s에 0.5° > 0.3°)
    assert "MiR 움직임" in est2.compute(t).reason
    est3 = _still_estimator()  # 아주 느린 흔들림(1 mm)은 정지
    t = _feed(est3, 0.0, 1.0, h, None, mir_motion=lambda s: _planar(1.5 + 0.001 * np.sin(9 * s), 0, 0))
    assert est3.compute(t).ok


def test_stale_and_unlocked_are_invalid():
    est = _still_estimator()
    t = _feed(est, 0.0, 1.0, _planar(0, 0, 0), _planar(1.5, 0, 0))
    assert est.compute(t).ok
    r = est.compute(t + 0.5)
    assert not r.ok and "오래됨" in r.reason
    est.locked = False
    r = est.compute(t)
    assert not r.ok and "잠금" in r.reason
    empty = CratePoseEstimator(T_ARM, T_SEAT)
    assert "정답 위치 없음" in empty.compute(0.0).reason or "기록 부족" in empty.compute(0.0).reason


def test_noisy_offset_fixed_while_still_and_resampled_after_move():
    est = _still_estimator("ground_truth_noisy", seed=3)
    h, m = _planar(0, 0, 0), _planar(1.5, 0, 0)
    t = _feed(est, 0.0, 1.0, h, m)
    true = arm_to_crate(h, T_ARM, m, T_SEAT)
    first = est.compute(t)
    again = est.compute(t)
    assert first.ok and first.offset == again.offset and first.offset != (0.0, 0.0, 0.0)
    dx, dy, dyaw = first.offset
    assert abs(dx) <= 0.02 and abs(dy) <= 0.02 and abs(dyaw) <= 1.0
    d = invert(true) @ first.t_arm_seat  # 상자 기준 오차가 offset과 같음
    assert np.allclose(d[:2, 3], (dx, dy)) and abs(yaw_deg(d) - dyaw) < 1e-9
    # MiR가 움직였다가 다시 서면 새 오차
    t = _feed(est, t + 1 / 30, t + 1.0, h, None, mir_motion=lambda s: _planar(1.5 + 0.1 * (s - t), 0, 0))
    assert not est.compute(t).ok
    m2 = _planar(1.5 + 0.1, 0, 0)
    t = _feed(est, t + 1 / 30, t + 1.0, h, m2)
    second = est.compute(t)
    assert second.ok and second.offset != first.offset
    # 오차 분포: 범위 안에서 고르게
    offs = []
    for s in range(200):
        e = _still_estimator("ground_truth_noisy", seed=100 + s)
        _feed(e, 0.0, 0.6, h, m)
        offs.append(e.compute(0.6).offset)
    offs = np.array(offs)
    assert np.all(np.abs(offs[:, :2]) <= 0.02) and np.all(np.abs(offs[:, 2]) <= 1.0)
    assert offs[:, 0].std() > 0.009  # 균등분포 ±2 cm 표준편차 ≈ 11.5 mm


def test_config_and_bad_inputs():
    cfg = yaml.safe_load((PKG_ROOT / "config" / "crate_pose.yaml").read_text(encoding="utf-8"))
    source, params, t_arm, t_seat, seed = pose_config(cfg, "robot_b")
    assert source == "ground_truth" and params == PoseProviderParams() and seed == -1
    assert np.allclose(t_arm[:3, 3], (0, 0, 0.40)) and np.allclose(t_seat[:3, 3], (-0.004485, 0, 0.51))
    bad = [lambda: pose_config(cfg, "robot_c"),
           lambda: CratePoseEstimator(T_ARM, T_SEAT, "tag_corrected"),
           lambda: CratePoseEstimator(T_ARM, T_SEAT, "gps"),
           lambda: PoseProviderParams(max_age=0),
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
