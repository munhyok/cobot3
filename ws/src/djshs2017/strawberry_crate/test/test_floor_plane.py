"""floor_plane 단독 테스트 (설계 문서 8.4 T0, 5.1, 9.5).

완성된 camera_model, depth_filter와 테스트용 합성 장면(synthetic_scene.py)만 쓴다.
    python3 test/test_floor_plane.py      # pytest 없이 실행
    python3 -m pytest test/test_floor_plane.py -q
"""

from __future__ import annotations

import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, Path(__file__).resolve().parent):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

from strawberry_crate.core.camera_model import CameraModel, Intrinsics, look_at  # noqa: E402
from strawberry_crate.core.depth_filter import spatial_median3, temporal_median  # noqa: E402
from strawberry_crate.core.error_codes import CAMERA_INVALID, CRATE_POSE_INVALID  # noqa: E402
from strawberry_crate.core.floor_plane import (  # noqa: E402
    FloorCheckParams,
    FloorPlane,
    FloorPlaneError,
    check_empty_crate,
    fit_floor_plane,
)
from strawberry_crate.core.types import CrateGeometry  # noqa: E402
from synthetic_scene import CrateScene, add_gaussian_noise, render_depth  # noqa: E402

INTR = Intrinsics.from_fov(848, 480, 69.4, 42.5)
CRATE = CrateGeometry(0.570, 0.370, 0.100)
EYE_Y = 0.225


def _nominal(height=0.6):
    return CameraModel(INTR, look_at((0.0, EYE_Y, height), (0.0, 0.0, 0.0)))


def _rotated_about_x(cam: CameraModel, deg: float) -> CameraModel:
    """카메라 위치는 그대로, crate_seat X축 둘레로 deg만큼 더 기운 실제 자세 (마스트 장착 오차)."""
    a = np.radians(deg)
    rx = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    t = cam.t_seat_cam.copy()
    t[:3, :3] = rx @ t[:3, :3]
    return CameraModel(INTR, t)


def _measure(true_cam: CameraModel, scene: CrateScene | None = None, assumed: CameraModel | None = None):
    """실제 자세로 렌더링한 깊이를 가정 자세로 역투영 → T0 점검."""
    depth = render_depth(true_cam, scene)
    pts = (assumed or true_cam).backproject(depth)
    return check_empty_crate(pts, CRATE, camera_position=(assumed or true_cam).position)


def _walls(result):
    return {w.name: w for w in result.walls}


def test_nominal_mount_passes_for_all_mast_heights():
    for h in (0.5, 0.6, 0.7):
        r = _measure(_nominal(h))
        assert r.ok and r.error_code == "", (h, r.message)
        assert r.plane.rms < 1e-9 and abs(r.plane.offset) < 1e-9 and r.plane.tilt_deg < 1e-6
        w = _walls(r)
        # 카메라(+Y 바깥) 쪽 벽은 안쪽 면이 반대를 향해 보이지 않음 → 나머지 세 벽만 점검
        assert w["+x"].checked and w["-x"].checked and w["-y"].checked, h
        assert not w["+y"].checked, h
        for name in ("+x", "-x", "-y"):
            assert abs(w[name].shift) < 1e-3 and w[name].angle_deg < 0.05, (h, name, w[name])


def test_noisy_frames_pass_after_filters():
    rng = np.random.default_rng(0)
    cam = _nominal()
    clean = render_depth(cam)
    frames = [add_gaussian_noise(clean, 0.003, rng) for _ in range(5)]
    depth = spatial_median3(temporal_median(frames))
    r = check_empty_crate(cam.backproject(depth), CRATE, camera_position=cam.position)
    assert r.ok, r.message
    assert r.plane.rms < 0.003 and abs(r.plane.offset) < 0.001 and r.plane.tilt_deg < 0.2


def test_crate_shifted_10_mm_fails_wall_check():
    r = _measure(_nominal(), CrateScene(dx=0.010))
    assert not r.ok and r.error_code == CRATE_POSE_INVALID
    w = _walls(r)
    assert abs(w["+x"].shift - 0.010) < 0.002 and abs(w["-x"].shift + 0.010) < 0.002
    assert not w["+x"].ok and not w["-x"].ok and w["-y"].ok
    assert _measure(_nominal(), CrateScene(dx=0.003)).ok  # 3 mm는 통과


def test_crate_yawed_2_deg_fails():
    r = _measure(_nominal(), CrateScene(yaw=np.radians(2.0)))
    assert not r.ok and r.error_code == CRATE_POSE_INVALID
    assert any(w.checked and w.angle_deg > 1.5 for w in r.walls)


def test_mast_tilt_small_passes_large_fails():
    nominal = _nominal()
    small = _measure(_rotated_about_x(nominal, 0.3), assumed=nominal)
    assert small.ok, small.message
    assert abs(small.plane.tilt_deg - 0.3) < 0.01
    large = _measure(_rotated_about_x(nominal, 2.0), assumed=nominal)
    assert not large.ok and large.error_code == CRATE_POSE_INVALID
    assert abs(large.plane.tilt_deg - 2.0) < 0.01


def test_floor_offset_8_mm_fails():
    nominal = _nominal()
    lower = CameraModel(INTR, look_at((0.0, EYE_Y, 0.592), (0.0, 0.0, -0.008)))  # 실제 카메라가 8 mm 낮음
    r = _measure(lower, assumed=nominal)
    assert not r.ok and r.error_code == CRATE_POSE_INVALID
    assert abs(r.plane.offset - 0.008) < 0.0005


def test_too_few_points_is_camera_invalid():
    cam = _nominal()
    depth = render_depth(cam)
    depth[:, 40:] = np.nan  # 거의 다 측정 실패
    r = check_empty_crate(cam.backproject(depth), CRATE, camera_position=cam.position)
    assert not r.ok and r.error_code == CAMERA_INVALID and r.plane is None


def test_high_residual_is_camera_invalid():
    rng = np.random.default_rng(1)
    cam = _nominal()
    pts = cam.backproject(add_gaussian_noise(render_depth(cam), 0.002, rng))
    try:
        fit_floor_plane(pts, CRATE, FloorCheckParams(max_rms=0.0005))
    except FloorPlaneError as e:
        assert e.code == CAMERA_INVALID
    else:
        raise AssertionError("잔차가 큰데 통과함")


def test_plane_height_function():
    # z = 0.01·x + 0.002 인 기운 평면 위·아래 점
    n = np.array([-0.01, 0.0, 1.0])
    n /= np.linalg.norm(n)
    plane = FloorPlane(tuple(n), float(-n @ [0, 0, 0.002]), 0.0, 0)
    assert abs(plane.offset - 0.002) < 1e-12
    on = np.array([0.2, 0.1, 0.01 * 0.2 + 0.002])
    assert abs(plane.height(on)) < 1e-12
    above = on + n * 0.03
    assert abs(plane.height(above) - 0.03) < 1e-12
    assert abs(plane.tilt_deg - np.degrees(np.arctan(0.01))) < 1e-9


def test_synthetic_scene_sanity():
    cam = _nominal()
    depth = render_depth(cam)
    assert np.isfinite(depth).mean() > 0.99  # 받침면까지 모두 맞음
    pts = cam.backproject(depth)
    z = pts[..., 2]
    assert np.nanmin(z) >= -0.010 - 1e-9 and np.nanmax(z) <= 0.100 + 1e-9
    u, v, _ = cam.project(np.array([0.0, 0.0, 0.0]))
    assert abs(depth[int(round(v)), int(round(u))] - np.hypot(EYE_Y, 0.6)) < 1e-3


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
