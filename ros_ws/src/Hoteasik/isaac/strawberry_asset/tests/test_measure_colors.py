"""measure_colors 순수 함수 (numpy + OpenCV, 시스템 python3 pytest)."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "color_calib"))
import measure_colors as mc  # noqa: E402


def test_box_rows_filters():
    boxes = [[0, 10, 10, 40, 40, 0.1], [1, 10, 10, 40, 40, 0.5], [2, 10, 10, 16, 40, 0.0]]
    rows = mc.box_rows(boxes, 640, 480, max_occ=0.3, min_px=8)
    assert [r[0] for r in rows] == [0]
    c, cx, cy, w, h = rows[0][1]
    assert abs(cx - 25 / 640) < 1e-9 and abs(h - 30 / 480) < 1e-9


def test_center_linear_median_uniform():
    img = np.full((50, 50, 3), 128, np.uint8)
    m = mc.center_linear_median(img, (0, 0, 50, 50))
    assert np.allclose(m, 0.2158, atol=1e-3)


def test_seg_rows_filters():
    ax = {"calyx_uv": [0, 0], "tip_uv": [0, 40]}
    entries = {"1": {"cand": 4, "occlusion": 0.1, **ax}, "2": {"cand": 5, "occlusion": 0.5, **ax},
               "3": {"cand": 6, "occlusion": None, **ax},
               "4": {"cand": 7, "occlusion": 0.0, "calyx_uv": [0, 0], "tip_uv": [0, 20]}}  # 축 20 px < 30: 실사 목표에 없는 크기
    entries["5"] = {"cand": 8, "occlusion": 0.0, "touches_border": True, **ax}  # 화면에 잘림: 실사 목표에 없는 모양
    assert mc.seg_rows(entries, max_occ=0.3) == [(1, 4), (3, 6)]


def test_mask_linear_median():
    img = np.zeros((20, 20, 3), np.uint8)
    img[5:10, 5:10] = 128
    mask = np.zeros((20, 20), bool)
    mask[5:10, 5:10] = True
    assert np.allclose(mc.mask_linear_median(img, mask), 0.2158, atol=1e-3)
