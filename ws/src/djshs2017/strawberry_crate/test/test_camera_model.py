"""camera_model 단독 테스트 (설계 문서 C6~C8, 3.2, 8.4).

다른 기능 모듈을 쓰지 않는다 (numpy, PyYAML만).
    python3 test/test_camera_model.py      # pytest 없이 실행
    python3 -m pytest test/test_camera_model.py -q
"""

from __future__ import annotations

import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import numpy as np  # noqa: E402
import yaml  # noqa: E402

from strawberry_crate.core.camera_model import (  # noqa: E402
    CameraModel,
    Intrinsics,
    camera_from_config,
    depth_to_meters,
    look_at,
    pose_from_xyz_rpy,
)

D435_COLOR = Intrinsics.from_fov(848, 480, 69.4, 42.5)  # 깊이를 컬러에 정렬 → 컬러 화각
INNER_X, INNER_Y, DEPTH = 0.570, 0.370, 0.100
EYE_Y = 0.225  # 600 × 400 외벽(0.200) 바깥 2.5 cm
D435_MIN_Z = 0.28


def _camera(height=0.6, intr=D435_COLOR):
    return CameraModel(intr, look_at((0.0, EYE_Y, height), (0.0, 0.0, 0.0)))


def _floor_depth(cam: CameraModel, z_plane: float = 0.0) -> np.ndarray:
    """각 픽셀 광선이 평면 z = z_plane과 만나는 Z 깊이 (합성 깊이 영상)."""
    r = cam.t_seat_cam[:3, :3]
    p = cam.position
    dz = cam.rays @ r.T[:, 2]  # 깊이 1 m 점의 crate_seat z 변화량
    with np.errstate(divide="ignore", invalid="ignore"):
        d = (z_plane - p[2]) / dz
    d[~(d > 0)] = np.nan
    return d


def test_intrinsics_from_fov_and_k():
    i = D435_COLOR
    assert abs(i.hfov_deg - 69.4) < 1e-9 and abs(i.vfov_deg - 42.5) < 1e-9
    assert (i.cx, i.cy) == (423.5, 239.5)
    j = Intrinsics.from_k(i.k.ravel().tolist(), 848, 480)
    assert j == i


def test_look_at_centers_target_and_keeps_world_up_up():
    cam = _camera()
    u, v, z = cam.project(np.array([0.0, 0.0, 0.0]))
    assert abs(u - D435_COLOR.cx) < 1e-9 and abs(v - D435_COLOR.cy) < 1e-9
    assert abs(z - np.hypot(EYE_Y, 0.6)) < 1e-9
    # 위쪽 점은 영상 위(v 작음), 카메라에서 볼 때 오른쪽(−X, 카메라가 −Y를 보므로)은 u 큼
    _, v_up, _ = cam.project(np.array([0.0, 0.0, 0.05]))
    u_right, _, _ = cam.project(np.array([-0.1, 0.0, 0.0]))
    assert v_up < D435_COLOR.cy and u_right > D435_COLOR.cx


def test_floor_backprojects_to_z_zero():
    cam = _camera()
    d = _floor_depth(cam)
    pts = cam.backproject(d)
    ok = np.isfinite(d)
    assert ok.mean() > 0.9
    assert np.nanmax(np.abs(pts[..., 2][ok])) < 1e-9
    # 높이 0.05 평면도 그대로 복원
    pts5 = cam.backproject(_floor_depth(cam, 0.05))
    assert np.nanmax(np.abs(pts5[..., 2] - 0.05)) < 1e-9


def test_project_backproject_round_trip():
    cam = _camera(0.5)
    d = _floor_depth(cam)
    pts = cam.backproject(d)
    u, v, z = cam.project(pts)
    uu, vv = np.meshgrid(np.arange(848.0), np.arange(480.0))
    ok = np.isfinite(d)
    assert np.max(np.abs(u[ok] - uu[ok])) < 1e-6 and np.max(np.abs(v[ok] - vv[ok])) < 1e-6
    assert np.max(np.abs(z[ok] - d[ok])) < 1e-9


def test_invalid_depth_becomes_nan():
    cam = _camera()
    d = _floor_depth(cam)
    d[0, 0], d[1, 1], d[2, 2], d[3, 3] = 0.0, -1.0, np.inf, np.nan
    pts = cam.backproject(d)
    for k in range(4):
        assert np.all(np.isnan(pts[k, k]))
    assert np.all(np.isfinite(pts[300, 400]))


def test_depth_to_meters():
    raw = np.array([[0, 600], [1234, 65535]], dtype=np.uint16)
    m = depth_to_meters(raw)
    assert np.isnan(m[0, 0]) and m[0, 1] == 0.6 and abs(m[1, 0] - 1.234) < 1e-12
    f = depth_to_meters(np.array([0.5, 0.0, np.nan, -0.1, np.inf], dtype=np.float32))
    assert f[0] == 0.5 and np.all(np.isnan(f[1:]))


def test_project_behind_camera_is_nan():
    cam = _camera()
    u, v, z = cam.project(np.array([[0.0, 0.0, 0.0], [0.0, 1.0, 1.2]]))  # 두 번째 점은 카메라 뒤
    assert np.isfinite(u[0]) and np.isnan(u[1]) and np.isnan(v[1]) and np.isnan(z[1])
    assert not cam.in_image(u, v)[1]


def test_pose_from_xyz_rpy():
    t = pose_from_xyz_rpy((1, 2, 3), (0, 0, np.pi / 2))
    assert np.allclose(t[:3, :3] @ [1, 0, 0], [0, 1, 0]) and np.allclose(t[:3, 3], [1, 2, 3])
    # look_at과 같은 자세를 rpy로 만들어 투영 결과 비교
    la = look_at((0.0, EYE_Y, 0.6), (0.0, 0.0, 0.0))
    r = la[:3, :3]
    pitch = -np.arcsin(r[2, 0])
    roll = np.arctan2(r[2, 1], r[2, 2])
    yaw = np.arctan2(r[1, 0], r[0, 0])
    assert np.allclose(pose_from_xyz_rpy(la[:3, 3], (roll, pitch, yaw)), la)


def test_invalid_inputs_rejected():
    bad = [
        lambda: Intrinsics(0, 480, 600, 600, 0, 0),
        lambda: Intrinsics(848, 480, -1, 600, 0, 0),
        lambda: Intrinsics.from_k([1, 2, 3], 848, 480),
        lambda: CameraModel(D435_COLOR, np.diag([2.0, 1, 1, 1])),  # 회전 아님
        lambda: look_at((0, 0, 1), (0, 0, 0)),  # 바로 아래 = up과 평행
        lambda: look_at((0, 0, 1), (0, 0, 1)),
        lambda: _camera().backproject(np.zeros((10, 10))),
    ]
    for call in bad:
        try:
            call()
        except ValueError:
            continue
        raise AssertionError("잘못된 입력을 받아들임")


def test_config_file_builds_both_robots():
    cfg = yaml.safe_load((PKG_ROOT / "config" / "crate_cam.yaml").read_text(encoding="utf-8"))
    for robot in ("robot_a", "robot_b"):
        cam = camera_from_config(cfg, robot)
        assert cam.intrinsics == Intrinsics.from_fov(848, 480, 87.0, 58.0)  # 손목 D455 (깊이 화각)
        assert abs(np.linalg.norm(cam.position) - np.hypot(0.30, 0.50)) < 1e-9  # 공칭 촬영 자세: 중심까지 0.58 m
        u, v, _ = cam.project(np.array([0.0, 0.0, 0.0]))
        assert abs(u - 423.5) < 1e-9 and abs(v - 239.5) < 1e-9
    other = Intrinsics.from_fov(640, 480, 69.4, 42.5)
    assert camera_from_config(cfg, "robot_a", other).intrinsics == other
    try:
        camera_from_config(cfg, "robot_c")
    except ValueError:
        pass
    else:
        raise AssertionError("없는 로봇을 받아들임")


def _corners(z):
    return np.array([(sx * INNER_X / 2, sy * INNER_Y / 2, z) for sx in (-1, 1) for sy in (-1, 1)])


def test_design_crate_floor_in_view_at_all_mast_heights():
    """문제 1 확인: 마스트 0.5~0.7 m에서 상자 안쪽 바닥 네 모서리가 컬러 화각 안, 거리는 최소 거리 이상."""
    for h in (0.5, 0.6, 0.7):
        cam = _camera(h)
        u, v, z = cam.project(_corners(0.0))
        assert np.all(cam.in_image(u, v)), h
        # 쌓인 더미 꼭대기(70 mm)까지 포함해 D435 최소 거리 0.28 m 이상
        _, _, z_top = cam.project(_corners(0.070))
        assert np.nanmin(z_top) > D435_MIN_Z, h


def test_design_rim_corners_in_view_from_0_6_m():
    """테두리(깊이 0.1 m) 네 모서리: 0.6, 0.7 m에서는 화각 안. 0.5 m에서는 가까운 쪽 모서리가 벗어남
    (깊이 87° × 58°라면 들어오지만 컬러에 정렬하면 69° × 42°로 좁아짐)."""
    for h in (0.6, 0.7):
        cam = _camera(h)
        u, v, _ = cam.project(_corners(DEPTH))
        assert np.all(cam.in_image(u, v)), h
    cam = _camera(0.5)
    u, v, _ = cam.project(_corners(DEPTH))
    assert not np.all(cam.in_image(u, v))
    wide = _camera(0.5, Intrinsics.from_fov(848, 480, 87.0, 58.0))
    u, v, _ = wide.project(_corners(DEPTH))
    assert np.all(wide.in_image(u, v))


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
