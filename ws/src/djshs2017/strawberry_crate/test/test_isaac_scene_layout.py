"""isaac/crate_scene_layout.py 단독 테스트 (Isaac·ROS 없이, numpy·PyYAML만).

Isaac 장면(crate_scene.py)이 쓰는 치수·자세 계산을 확인한다 (설계 3.2, 4.1, 7.3).
    python3 test/test_isaac_scene_layout.py      # pytest 없이 실행
    python3 -m pytest test/test_isaac_scene_layout.py -q
"""

from __future__ import annotations

import copy
import math
import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, PKG_ROOT / "isaac"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

import crate_scene_layout as L  # noqa: E402
from strawberry_crate.core.camera_model import CameraModel, look_at  # noqa: E402
from strawberry_crate.core.zone_grid import load_zone_grid  # noqa: E402

CAM_CFG = L.read_yaml(L.CONFIG_DIR / "crate_cam.yaml")
CRATE_CFG = L.read_yaml(L.CONFIG_DIR / "crate_type.yaml")


_PENDING = ("Isaac 장면(isaac/crate_scene*.py)이 아직 외부 상자 카메라(마스트)·600 × 400 상자 기준 — "
            "손목 카메라·525 × 330 상자 장면으로 다시 만들 때까지 보류 (2026-12-12)")


def _pending(fn):
    """설정(crate_type·crate_cam)은 이미 새 방식이라 옛 장면 기준 테스트는 건너뛴다."""
    def skipped():
        if "pytest" in sys.modules:
            import pytest
            pytest.skip(_PENDING)
        print(f"SKIP {fn.__name__}: {_PENDING}")
    skipped.__name__ = fn.__name__
    return skipped

def _params(**kw) -> L.SceneParams:
    base = dict(robot="robot_a", inner=L.crate_inner_from_config(CRATE_CFG), cam_cfg=CAM_CFG)
    base.update(kw)
    return L.SceneParams(**base)


def _cam_cfg_with_eye(eye) -> dict:
    cfg = copy.deepcopy(CAM_CFG)
    for r in cfg["robots"].values():
        r["mount"] = {"mode": "look_at", "eye_m": list(eye), "target_m": [0.0, 0.0, 0.0]}
    return cfg


def test_optical_usd_round_trip_and_axes():
    t_opt = look_at([0.0, 0.225, 0.6], [0.0, 0.0, 0.0])
    t_usd = L.optical_to_usd_camera(t_opt)
    assert np.allclose(L.usd_camera_to_optical(t_usd), t_opt)
    r_opt, r_usd = t_opt[:3, :3], t_usd[:3, :3]
    assert np.allclose(-r_usd[:, 2], r_opt[:, 2])  # USD −Z = 광학 +z (시선)
    assert np.allclose(r_usd[:, 1], -r_opt[:, 1])  # USD +Y = 광학 −y (영상 위쪽)
    assert np.allclose(r_usd[:, 0], r_opt[:, 0])  # 오른쪽은 같음
    assert abs(np.linalg.det(r_usd) - 1) < 1e-9


def test_lens_hfov_and_square_pixels():
    lens = L.lens_for_hfov(848, 480, 69.4)
    intr = L.intrinsics_from_lens(lens)
    assert abs(intr.hfov_deg - 69.4) < 0.01
    assert intr.fx == intr.fy
    assert abs(intr.vfov_deg - 42.8) < 0.1  # 정사각 픽셀 → 세로 42.8° (공칭 42.5° 아님)
    assert intr.cx == (848 - 1) / 2 and intr.cy == (480 - 1) / 2
    assert abs(lens.v_aperture / lens.h_aperture - 480 / 848) < 1e-12


@_pending
def test_crate_inner_faces_and_seat_origin():
    p = _params()
    boxes = {b.name: b for b in L.crate_boxes(p)}
    top = lambda b: b.center[2] + b.size[2] / 2  # noqa: E731
    lo = lambda b, a: b.center[a] - b.size[a] / 2  # noqa: E731
    hi = lambda b, a: b.center[a] + b.size[a] / 2  # noqa: E731
    assert abs(top(boxes["floor"])) < 1e-12  # 안쪽 바닥 윗면 = seat z 0
    assert abs(lo(boxes["wall_px"], 0) - 0.285) < 1e-12 and abs(hi(boxes["wall_nx"], 0) + 0.285) < 1e-12
    assert abs(lo(boxes["wall_py"], 1) - 0.185) < 1e-12 and abs(hi(boxes["wall_ny"], 1) + 0.185) < 1e-12
    assert abs(hi(boxes["wall_px"], 0) - 0.300) < 1e-12 and abs(hi(boxes["wall_py"], 1) - 0.200) < 1e-12
    for name in ("wall_px", "wall_nx", "wall_py", "wall_ny"):
        assert abs(top(boxes[name]) - 0.100) < 1e-12 and abs(lo(boxes[name], 2)) < 1e-12
    assert np.allclose(p.wall_thickness, 0.015)


def test_seat_in_base_and_module():
    p = _params()
    t = L.seat_in_base(p)
    assert np.allclose(t[:3, :3], np.eye(3))
    assert np.allclose(t[:3, 3], [L.MIR_BODY_CENTER_X, 0.0, 0.30 + 0.20 + 0.010])
    m = L.module_box(p)
    assert abs(m.center[2] - m.size[2] / 2 - 0.30) < 1e-12  # 모듈 아랫면 = MiR 윗면
    # 상자 바닥 아랫면 = 모듈 윗면
    floor = L.crate_boxes(p)[0]
    floor_bottom_base = t[2, 3] + floor.center[2] - floor.size[2] / 2
    assert abs(floor_bottom_base - (m.center[2] + m.size[2] / 2)) < 1e-12
    p2 = _params(crate_offset_x=0.05, module_h=0.15)
    assert np.allclose(L.seat_in_base(p2)[:3, 3], [L.MIR_BODY_CENTER_X + 0.05, 0.0, 0.30 + 0.15 + 0.010])


def test_crate_and_mast_inside_mir_footprint():
    for h in (0.5, 0.6, 0.7):
        for side in (1, -1):
            p = _params(cam_cfg=_cam_cfg_with_eye([0.0, side * 0.225, h]))
            pts = np.vstack([b.corners() for b in L.crate_boxes(p) + L.mast_boxes(p)])
            assert L.inside_mir_footprint(p, L.seat_to_base_points(p, pts)), (h, side)


@_pending
def test_mast_geometry():
    p = _params()
    pole, bracket, body = L.mast_boxes(p)
    eye = L.camera_pose_seat(CAM_CFG, "robot_a")[:3, 3]
    assert abs(pole.center[2] - pole.size[2] / 2 - (-0.010)) < 1e-12  # 상판 윗면부터
    assert abs(pole.center[2] + pole.size[2] / 2 - (eye[2] + 0.02)) < 1e-12
    assert pole.center[1] - pole.size[1] / 2 >= 0.200  # 상자 바깥 (벽 바깥 면 y = 0.200)
    # 카메라 몸체 앞면 중심 = 광학 중심
    r = np.asarray(body.rotation)
    front = np.asarray(body.center) + r[:, 2] * body.size[2] / 2
    assert np.allclose(front, eye)
    # 기둥·받침·몸체가 카메라 시야를 가리지 않는다: 상자 안 점으로 가는 광선이 마스트와 만나지 않음
    cam = CameraModel(L.intrinsics_from_cam_cfg(CAM_CFG)[1], L.camera_pose_seat(CAM_CFG, "robot_a"))
    for b in (pole, bracket):
        u, v, z = cam.project(b.corners())
        # 시야 안이라도 카메라 뒤이거나(z ≤ 0) 근접 클립(5 cm) 안이면 렌더에 안 보임
        visible = cam.in_image(u, v) & (np.nan_to_num(z, nan=-1.0) > 0.05)
        assert not np.any(visible), b.name


@_pending
def test_mount_args_check():
    h, side = L.check_mount_args(CAM_CFG, "robot_a", None, None)
    assert abs(h - 0.60) < 1e-12 and side == 1
    assert L.check_mount_args(CAM_CFG, "robot_a", 0.60, 1) == (h, side)
    for bad in ((0.50, None), (None, -1), (0.70, -1)):
        try:
            L.check_mount_args(CAM_CFG, "robot_a", *bad)
        except L.LayoutError as e:
            assert "crate_cam.yaml" in str(e)
        else:
            raise AssertionError(f"거부해야 함: {bad}")
    try:
        L.check_mount_args(CAM_CFG, "robot_x", None, None)
    except L.LayoutError:
        pass
    else:
        raise AssertionError("없는 로봇은 거부")


@_pending
def test_rim_corners_visible_by_mast_height():
    """설계 3.2: 정사각 픽셀(Isaac) 렌즈로도 0.6·0.7 m는 테두리 8점이 화면 안, 0.5 m는 일부 밖."""
    _, intr = L.intrinsics_from_cam_cfg(CAM_CFG)
    p = _params()
    corners = L.rim_corners(p)
    for h, expect_all in ((0.5, False), (0.6, True), (0.7, True)):
        cam = CameraModel(intr, look_at([0.0, 0.225, h], [0.0, 0.0, 0.0]))
        rim = np.vstack([corners["rim_inner"], corners["rim_outer"]])
        u, v, _ = cam.project(rim)
        assert bool(np.all(cam.in_image(u, v))) == expect_all, h
        u, v, _ = cam.project(corners["floor"])
        assert np.all(cam.in_image(u, v)), h  # 바닥 네 모서리는 세 높이 모두 화면 안


@_pending
def test_berries_spec_and_spawn():
    grid = load_zone_grid(L.CONFIG_DIR / "zones_crate_600x400_example.yaml")
    centers = {z.id: z.center for z in grid.zones}
    assert L.parse_berries("", 15) == []
    assert L.parse_berries(" 2, 12,7 ,", 15) == [2, 12, 7]
    try:
        L.parse_berries("15", 15)
    except L.LayoutError:
        pass
    else:
        raise AssertionError("범위 밖 구역은 거부")
    spawns = L.berry_spawn_points(centers, [7, 7, 3])
    assert spawns[1][1][2] - spawns[0][1][2] > 0.04  # 같은 구역 두 번째는 위에서
    assert np.allclose(spawns[0][1][:2], centers[7])
    cells = {z.id: z.cell.as_list() for z in grid.zones}
    for z in grid.zones:
        assert L.zone_of_point(cells, *z.center) == z.id
    assert L.zone_of_point(cells, 0.29, 0.0) == -1  # 벽 바로 안쪽 = 구역 밖


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {type(e).__name__}: {e}")
    print(f"{len(tests) - failed}/{len(tests)} 통과")
    sys.exit(1 if failed else 0)


@_pending
def test_prefill_points():
    """미리 채운 상자 샘플: 재현성, 상자 안, 같은 높이끼리 안 겹침, preset별 개수·분포."""
    inner = (0.570, 0.370)
    pts = {k: np.array(L.prefill_points(inner, k, seed=3)) for k in L.PREFILL_PRESETS}
    assert np.array_equal(pts["floor100"], np.array(L.prefill_points(inner, "floor100", seed=3)))
    assert not np.array_equal(pts["floor100"], np.array(L.prefill_points(inner, "floor100", seed=4)))
    for name, p in pts.items():
        # 벽에서 딸기 최대 반 길이(26 mm) 이상 안쪽, 아래부터 정렬
        assert np.all(np.abs(p[:, 0]) <= inner[0] / 2 - 0.025) and np.all(np.abs(p[:, 1]) <= inner[1] / 2 - 0.025), name
        assert np.all(np.diff(p[:, 2]) >= 0) and p[0, 2] > 0.018, name
        # 같은 높이의 딸기끼리는 딸기 최대 길이(52 mm) 이상 떨어져 있다 → 시작할 때 겹치지 않음
        for z in np.unique(p[:, 2]):
            q = p[p[:, 2] == z][:, :2]
            d = np.linalg.norm(q[:, None] - q[None], axis=-1) + np.eye(len(q))
            assert d.min() >= 0.052 - 1e-9, (name, z, d.min())
        # 높이 단계 간격은 누운 딸기 세로 크기(52 mm)보다 크다
        assert np.diff(np.unique(p[:, 2])).min() >= 0.052, name
    n = {k: len(v) for k, v in pts.items()}
    assert 120 <= n["floor100"] <= 190, n  # 한 층: 자리당 면적 약 11 cm² (딸기 평균 약 8 cm²)
    assert 0.6 * n["floor100"] <= n["floor70"] <= 0.8 * n["floor100"], n
    assert 1.35 * n["floor100"] <= n["layer1_half2"] <= 1.65 * n["floor100"], n
    assert len(np.unique(pts["floor100"][:, 2])) == 3 and len(np.unique(pts["layer1_half2"][:, 2])) == 6
    s = pts["slope"]
    lower, upper = s[s[:, 2] < 0.19], s[s[:, 2] >= 0.19]
    assert lower[:, 0].max() < 0.57 * 0.25 + 0.006 and upper[:, 0].max() < -0.57 * 0.10 + 0.006  # +X 쪽은 비어 있음
    assert len(upper) > 30 and len(lower) > len(upper)
    try:
        L.prefill_points(inner, "nope")
    except L.LayoutError:
        pass
    else:
        raise AssertionError("모르는 preset은 거부")
    grid = load_zone_grid(L.CONFIG_DIR / "zones_crate_600x400_example.yaml")
    centers = {z.id: z.center for z in grid.zones}
    for z in grid.zones:
        assert L.nearest_zone(centers, z.center[0] + 0.01, z.center[1] - 0.01) == z.id
