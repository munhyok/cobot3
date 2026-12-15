"""greenhouse_views 단위 테스트 (pytest 없이 `python tests/test_greenhouse_views.py`)."""
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "domain_gap"))
sys.path.insert(0, str(HERE.parents[1] / "ml" / "tests"))

import numpy as np  # noqa: E402
from _helpers import run_all  # noqa: E402

from gap_stats import cluster_of  # noqa: E402
from greenhouse_views import BASE_Z, LIGHT_SCALES, base_pose, build_views  # noqa: E402


def test_view_count_and_unique_stems():
    views = build_views()
    assert len(views) == 288
    assert len({v.stem for v in views}) == 288


def test_sixteen_clusters():
    views = build_views()
    clusters = {cluster_of(v.stem) for v in views}
    assert len(clusters) == 16
    assert "sim_aisle0_z1_left" in clusters


def test_stem_format_and_lights():
    v = build_views()[0]
    assert v.stem == "sim_aisle0_z1_left_v0" and v.light == 1.0 and v.pose_index == 0
    assert [w.light for w in build_views()[:3]] == list(LIGHT_SCALES)


def test_base_pose_rotation_and_height():
    T = base_pose(1.0, 2.0, math.pi / 2)
    assert np.allclose(T[:3, 3], [1.0, 2.0, BASE_Z])
    assert np.allclose(T[:3, :3] @ [1, 0, 0], [0, 1, 0])


def test_stop_matches_zone_config():
    v = build_views()[0]
    assert np.allclose(v.t_world_base[:3, 3], [0.18, -3.06, BASE_Z], atol=1e-6)


def test_right_side_is_left_rotated_j1():
    views = build_views()
    left = [v for v in views if v.zone_id == "aisle1_z1" and v.side == "left" and v.light == 1.0]
    right = [v for v in views if v.zone_id == "aisle1_z1" and v.side == "right" and v.light == 1.0]
    assert len(left) == len(right) == 6
    for a, b in zip(left, right):
        assert abs((a.joints_rad[0] - b.joints_rad[0]) - math.pi) < 1e-9
        assert np.allclose(a.joints_rad[1:], b.joints_rad[1:])


def test_yaw_180_aisle():
    v = next(v for v in build_views() if v.zone_id.startswith("aisle1"))
    assert np.allclose(v.t_world_base[:3, :3] @ [1, 0, 0], [-1, 0, 0], atol=1e-9)


if __name__ == "__main__":
    run_all(globals())
