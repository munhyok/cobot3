"""relabel_real 단위 테스트 (ml .venv)."""
from pathlib import Path

import numpy as np
from _common import raises, run_all

import relabel_real as rr


def test_ann_json_for():
    orig = Path("/r/imanlab/strawberry_dataset2022/2/011/strawberry_dyson_lincoln_tbd__011_1_rgb.png")
    p = rr.ann_json_for(orig, Path("/r/imanlab/strawberry_dataset2022"), Path("/a"))
    assert p == Path("/a/2/011/strawberry_dyson_lincoln_tbd__011_1_keypoint.json")


def test_relabel_lines_keeps_rest():
    lines = ["1 0.5 0.5 0.1 0.2 0.5 0.4 2 0.5 0.45 2 0.5 0.6 2", "0 0.2 0.2 0.1 0.1 0 0 0 0 0 0 0 0 0"]
    out = rr.relabel_lines(lines, [2, 3])
    assert out[0] == "2" + lines[0][1:] and out[1] == "3" + lines[1][1:]


def test_relabel_lines_count_mismatch():
    with raises(ValueError, "행"):
        rr.relabel_lines(["0 0.5 0.5 0.1 0.1"], [0, 1])


def test_berry_colorings_area_and_axis():
    img = np.full((100, 100, 3), 220, np.uint8); img[:, :50] = (0, 0, 200)  # 왼쪽 빨강, 오른쪽 흰색
    sq = [[30, 10, 70, 10, 70, 40, 30, 40]]
    anns = [{"segmentation": [[10, 10, 40, 10, 40, 40, 10, 40]]},
            {"segmentation": sq},
            # 꼭지(오른쪽 70, 25) → 끝(왼쪽 30, 25): 끝 쪽 절반이 빨강
            {"segmentation": sq, "keypoints": [0, 0, 0, 70, 25, 2, 30, 25, 2, 0, 0, 0, 0, 0, 0]},
            {"segmentation": [[1, 1, 2, 2]]}]
    c = rr.berry_colorings(img, anns)
    assert c[0] == (1.0, "area") and c[3] is None
    assert c[1][1] == "area" and abs(c[1][0] - 0.5) < 0.06
    assert c[2][1] == "axis" and abs(c[2][0] - 0.5) < 0.06


if __name__ == "__main__":
    run_all(globals())
