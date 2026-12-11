"""Task 2: imanlab 키포인트 변환."""
import _helpers
from _helpers import approx, run_all

from convert import _imanlab_kpts, convert_one_imanlab

IM = _helpers.RAW / "imanlab"
JSON_1_239_1 = IM / "repo/annotations/dyson_annotations/1/239/strawberry_dyson_lincoln_tbd__239_1_keypoint.json"
IMG_1_239_1 = IM / "strawberry_dataset2022/1/239/strawberry_dyson_lincoln_tbd__239_1_rgb.png"


def test_kpts_normalized():
    o = {"keypoints": [[312, 109, 2], [305, 158, 1], [320, 271, 2], [266, 196, 2], [347, 183, 2]]}
    assert approx(_imanlab_kpts(o, 640, 480), [312 / 640, 109 / 480, 2, 305 / 640, 158 / 480, 1, 320 / 640, 271 / 480, 2])


def test_kpts_invisible_and_outside():
    o = {"keypoints": [[-5, 10, 2], [100, 100, -1], [700, 100, 2]]}
    assert _imanlab_kpts(o, 640, 480) == [0.0] * 9


def test_kpts_missing_key():
    assert _imanlab_kpts({"bbox": [0, 0, 1, 1]}, 640, 480) == [0.0] * 9


def test_real_sample_pairs_kpts_with_box():
    rows = convert_one_imanlab(JSON_1_239_1, IMG_1_239_1)
    assert len(rows[0]) == 14
    assert abs(rows[0][1] - (262.5 + 348.5) / 2 / 640) < 1e-6      # 박스 중심 x
    assert abs(rows[0][8] - 305 / 640) < 1e-6 and rows[0][10] == 1  # 꼭지 x, 보임 1


if __name__ == "__main__":
    run_all(globals())
