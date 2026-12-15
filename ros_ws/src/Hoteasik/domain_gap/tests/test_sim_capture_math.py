"""sim_capture_math 단위 테스트 (pytest 없이 `python tests/test_sim_capture_math.py`)."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ml" / "tests"))
COBOT3 = HERE.parents[4]

import numpy as np  # noqa: E402
from _helpers import run_all  # noqa: E402

from gap_stats import cluster_of  # noqa: E402
from sim_capture_math import (ANG_JITTER_DEG, LIGHT_SCALES, N_VIEWS, POS_JITTER_M, image_stem,  # noqa: E402
                              ripe_by_berry_file, shard, view_poses, yolo_rows)


def test_shard_covers_all_without_overlap():
    items = list(range(33))
    parts = [shard(items, f"{i}/3") for i in range(3)]
    assert sorted(sum(parts, [])) == items
    assert shard(items, None) == items


def test_shard_bad_spec():
    for bad in ("3/3", "a/2", "1", "-1/2"):
        try:
            shard([1], bad)
        except ValueError:
            continue
        raise AssertionError(f"ValueError 가 안 남: {bad}")


def test_view_poses_first_is_original_and_bounded():
    T = np.eye(4)
    T[:3, 3] = [0.1, 0.0, 0.7]
    poses = view_poses(T, seed=0)
    assert len(poses) == N_VIEWS
    assert np.allclose(poses[0][0], T) and poses[0][1] == 1.0
    for P, light in poses[1:]:
        assert np.all(np.abs(P[:3, 3] - T[:3, 3]) <= POS_JITTER_M + 1e-9)
        ang = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3].T @ P[:3, :3]) - 1) / 2, -1, 1)))
        assert ang <= ANG_JITTER_DEG + 1e-6
        assert np.allclose(P[:3, :3] @ P[:3, :3].T, np.eye(3))
        assert light in LIGHT_SCALES
    assert any(not np.allclose(P, T) for P, _ in poses[1:])


def test_view_poses_deterministic():
    T = np.eye(4)
    a, b = view_poses(T, 5), view_poses(T, 5)
    assert all(np.allclose(x[0], y[0]) and x[1] == y[1] for x, y in zip(a, b))


def test_yolo_rows_filters_and_normalizes():
    boxes = [dict(cls=0, x_min=100, y_min=200, x_max=140, y_max=260, occlusion=0.1),
             dict(cls=1, x_min=0, y_min=0, x_max=50, y_max=50, occlusion=0.9),      # 많이 가림 → 제외
             dict(cls=0, x_min=10, y_min=10, x_max=12, y_max=30, occlusion=0.0),    # 2 px → 제외
             dict(cls=1, x_min=-20, y_min=600, x_max=30, y_max=700, occlusion=0.0)]  # 경계 자르기
    rows = yolo_rows(boxes, 640, 640)
    assert len(rows) == 2
    c, x, y, w, h = rows[0]
    assert c == 0 and abs(x - 120 / 640) < 1e-9 and abs(w - 40 / 640) < 1e-9 and abs(h - 60 / 640) < 1e-9
    c, x, y, w, h = rows[1]
    assert c == 1 and abs(w - 30 / 640) < 1e-9 and abs(h - 40 / 640) < 1e-9


def test_image_stem_matches_cluster():
    s = image_stem("strawberry_plant_s10_t3_00.usd", 3)
    assert s == "sim_s10_t3_00_v3"
    assert cluster_of(s) == "sim_s10_t3_00"


def test_ripe_by_berry_file_real_json():
    m = ripe_by_berry_file(COBOT3 / "world" / "strawberries" / "berries.json")
    assert m["berry_000.usd"] is True and len(m) > 1
    assert set(m.values()) <= {True, False}


if __name__ == "__main__":
    run_all(globals())
