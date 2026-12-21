"""synth_math 단위 테스트 (pytest 없이 `python tests/test_synth_math.py`)."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ml" / "tests"))

import numpy as np  # noqa: E402
from _helpers import run_all  # noqa: E402

from synth_math import (APPROACH_RANGE_M, Randomizer, berry_keypoints_local, dark_fraction, intrinsics,  # noqa: E402
                        kpt_flags, look_at, pose_row, project)

W, H = 640, 480


def _K():
    return intrinsics(focal=1.93, h_aperture=2.6, W=W, H=H)


def test_intrinsics_square_pixels_center():
    fx, fy, cx, cy = _K()
    assert abs(fx - 1.93 / 2.6 * W) < 1e-9 and fx == fy and (cx, cy) == (W / 2, H / 2)


def test_project_front_point_center_and_axes():
    T = np.eye(4)  # 카메라 = 월드: USD 카메라는 −Z 를 본다, +Y 위
    uv, depth = project(T, _K(), np.array([[0, 0, -1.0], [0.1, 0, -1.0], [0, 0.1, -1.0], [0, 0, 1.0]]))
    assert np.allclose(uv[0], [W / 2, H / 2]) and abs(depth[0] - 1.0) < 1e-12
    assert uv[1, 0] > W / 2          # +X → 오른쪽
    assert uv[2, 1] < H / 2          # +Y → 위 (v 작아짐)
    assert depth[3] < 0              # 카메라 뒤


def test_kpt_flags_visible_occluded_outside_behind():
    depth_img = np.full((H, W), 1.0)
    depth_img[100, 100] = 0.5        # 앞에 다른 물체
    uv = np.array([[320, 240], [100, 100], [700, 10], [10, 10]], float)
    depth = np.array([1.0, 1.0, 1.0, -1.0])
    assert kpt_flags(uv, depth, depth_img, W, H) == [2, 1, 0, 0]


def test_pose_row_zeroes_invisible_points():
    row = pose_row((0, 0.5, 0.5, 0.1, 0.1), np.array([[64, 48], [700, 48], [32, 24]], float), [2, 0, 1], W, H)
    assert row[:5] == (0, 0.5, 0.5, 0.1, 0.1)
    assert np.allclose(row[5:8], (0.1, 0.1, 2)) and row[8:11] == (0.0, 0.0, 0)
    assert np.allclose(row[11:14], (0.05, 0.05, 1)) and len(row) == 14


def test_berry_keypoints_local_order():
    k = berry_keypoints_local(calyx_to_top=0.0016, tip_z=0.03, stem_offset=0.01)
    assert np.allclose(k[0], [0, 0, -0.0116]) and np.allclose(k[1], [0, 0, -0.0016]) and np.allclose(k[2], [0, 0, 0.03])


def test_randomizer_deterministic_and_in_range():
    a, b = Randomizer(3), Randomizer(3)
    la, lb = a.light(), b.light()
    assert la == lb
    assert 0.3 <= la["sun_scale"] <= 1.3 and 4000 <= la["color_temp"] <= 7000
    for ripe in (True, False):
        t = Randomizer(1).berry_tint(ripe)
        assert len(t["tint"]) == 3 and all(0 <= v <= 1.5 for v in t["tint"])
        assert 0 <= t["clearcoat"] <= 0.6


def test_tint_centered():
    # 실측 분포 딸기(2026-12-14)는 색이 이미 실사에 맞춰져 있어 틴트는 1 을 중심으로 한 흔들림이어야 한다
    from synth_math import TINT_SPREAD, CLEARCOAT_MAX
    for ripe in (True, False):
        rz = Randomizer(7)
        T = np.array([rz.berry_tint(ripe)["tint"] for _ in range(10000)])
        assert np.allclose(T.mean(axis=0), 1.0, atol=0.01)
        assert T.min() >= 1 - TINT_SPREAD - 1e-9 and T.max() <= 1 + TINT_SPREAD + 1e-9
    cc = [Randomizer(s).berry_tint(True)["clearcoat"] for s in range(200)]
    assert 0 <= min(cc) and max(cc) <= CLEARCOAT_MAX
    assert Randomizer(5).berry_tint(False) == Randomizer(5).berry_tint(False)


def test_camera_jitter_bounded():
    T = np.eye(4)
    P = Randomizer(0).camera_jitter(T)
    assert np.all(np.abs(P[:3, 3]) <= 0.05 + 1e-9)
    ang = np.degrees(np.arccos(np.clip((np.trace(P[:3, :3]) - 1) / 2, -1, 1)))
    assert ang <= 10 + 1e-6


def test_plant_assignment_uses_variants():
    v = [f"v{i}.usd" for i in range(32)]
    asg = Randomizer(0).plant_assignment(40, v)
    assert len(asg) == 40 and set(asg) <= set(v) and len(set(asg)) > 10


def test_look_at_centers_target():
    T = look_at(np.array([1.0, 2.0, 1.5]), np.array([1.3, 2.4, 1.0]))
    uv, depth = project(T, _K(), np.array([[1.3, 2.4, 1.0]]))
    assert np.allclose(uv[0], [W / 2, H / 2]) and abs(depth[0] - np.linalg.norm([0.3, 0.4, -0.5])) < 1e-9
    assert abs(np.linalg.det(T[:3, :3]) - 1) < 1e-9
    assert T[2, 1] > 0  # 카메라 +Y(화면 위)가 월드 위쪽을 향함


def test_look_at_straight_down_is_finite():
    T = look_at(np.array([0, 0, 1.0]), np.array([0, 0, 0.0]))
    assert np.all(np.isfinite(T)) and abs(np.linalg.det(T[:3, :3]) - 1) < 1e-9


def test_approach_distance_covers_real_box_sizes():
    lo, hi = APPROACH_RANGE_M
    d = [Randomizer(s).approach_distance() for s in range(200)]
    assert lo <= min(d) and max(d) <= hi
    # 실사 box_side640 p50 79 · p95 152 px → 3.5 cm 딸기, fx 317 기준 0.14 · 0.073 m 까지 다가가야 한다.
    # 먼 쪽(작은 박스)은 운용 시점이 이미 덮는다
    assert lo <= 0.073 and hi >= 0.5


def test_dark_fraction():
    img = np.full((10, 10, 3), 200, np.uint8)
    assert dark_fraction(img) == 0.0
    img[:4] = 5                       # 위 40 % 거의 검정 (구조물 안쪽에 들어간 카메라)
    assert abs(dark_fraction(img) - 0.4) < 1e-9


def test_class_names_by_file_v1_v2():
    from synth_math import class_names_by_file
    berries = [{"file": "a.usd", "ripe": True, "ripeness": 0.95}, {"file": "b.usd", "ripe": False, "ripeness": 0.74}]
    assert class_names_by_file(berries, None) == {"a.usd": "ripe", "b.usd": "unripe"}
    b = {"r40": 0.63, "r50": 0.675, "r60": 0.72, "r70": 0.765, "r80": 0.81, "r90": 0.855}
    assert class_names_by_file(berries, b) == {"a.usd": "c90", "b.usd": "c60"}


def test_fixed_variant_files_keeps_world_layout():
    from pathlib import Path
    from synth_math import fixed_variant_files
    refs = [["./variants/v2/strawberry_plant_s1_t1_00.usd"],
            ["../strawberry_plant.usd", "/abs/variants/v2_realdist_c/strawberry_plant_s3_t2_01.usd"]]
    out = fixed_variant_files(refs, Path("/w/variants/v2_realdist_c"))
    assert out == [Path("/w/variants/v2_realdist_c/strawberry_plant_s1_t1_00.usd"),
                   Path("/w/variants/v2_realdist_c/strawberry_plant_s3_t2_01.usd")]


def test_fixed_variant_files_rejects_slot_without_variant():
    from pathlib import Path
    from synth_math import fixed_variant_files
    try:
        fixed_variant_files([["./other.usd"]], Path("/w"))
    except ValueError:
        return
    raise AssertionError("변형 참조가 없는 자리는 오류여야 한다")


if __name__ == "__main__":
    run_all(globals())
