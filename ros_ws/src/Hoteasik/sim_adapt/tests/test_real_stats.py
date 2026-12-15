"""real_stats 단위 테스트 (pytest 없이 `python tests/test_real_stats.py`, ml .venv)."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ml" / "tests"))

import numpy as np  # noqa: E402
from _helpers import run_all  # noqa: E402

from real_stats import FEATURES, features_from_labels, hsv_of_box, merge  # noqa: E402


def test_features_from_labels_box_ripe_count_axis():
    # 640×480: 박스 64×48 px → 640 레터박스 기준 sqrt(64·48)·640/640
    rows = [(0, 0.5, 0.5, 0.1, 0.1, 0.5, 0.40, 2, 0.5, 0.45, 2, 0.5, 0.55, 2),   # 꼭지 위, 끝점 아래 → 축 0°
            (1, 0.2, 0.2, 0.05, 0.05, 0, 0, 0, 0.2, 0.2, 2, 0.25, 0.2, 2)]        # 끝점이 오른쪽 → 90°
    f = features_from_labels(rows, 640, 480)
    assert abs(f["box_side640"][0] - np.sqrt(64 * 48)) < 1e-6
    assert f["ripe"] == [1, 0]
    assert f["count"] == [2]
    assert abs(f["axis_deg"][0] - 0.0) < 1e-6 and abs(abs(f["axis_deg"][1]) - 90.0) < 1e-6


def test_axis_skipped_without_keypoints():
    f = features_from_labels([(0, 0.5, 0.5, 0.1, 0.1)], 640, 640)
    assert f["axis_deg"] == []


def test_hsv_of_box_red_patch():
    img = np.zeros((100, 100, 3), np.uint8)
    img[20:80, 20:80] = (0, 0, 255)  # BGR 빨강
    h, s, v = hsv_of_box(img, (20, 20, 80, 80))
    assert (h < 5 or h > 175) and s > 250 and v > 250


def test_merge_keeps_all_features():
    a = {k: [1] for k in FEATURES}
    m = merge(a, a)
    assert all(m[k] == [1, 1] for k in FEATURES)


if __name__ == "__main__":
    run_all(globals())
