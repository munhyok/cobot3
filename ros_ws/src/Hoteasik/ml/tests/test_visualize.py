"""시각화: 박스·키포인트·파지점이 그려지는지 (키포인트 신뢰도와 상관없이)."""
import _helpers
from _helpers import run_all

import numpy as np

from visualize import draw


def test_draws_grasp_even_with_low_kpt_conf():
    img = np.zeros((480, 640, 3), np.uint8)
    det = {"cls": 0, "conf": 0.9, "box": [280, 200, 360, 320],
           "kpts": np.array([[320, 180, 0.01], [320, 220, 0.01], [320, 300, 0.01]])}  # 신뢰도 낮음
    out = draw(img.copy(), [det])
    gx, gy = 320, int(220 + 0.5 * (180 - 220))  # 2D 파지점 = 꼭지·줄기 점 가운데 (320, 200)
    assert out[gy - 3 : gy + 4, gx - 3 : gx + 4].any()  # 파지점 표시
    assert out[300, 316:325].any()  # 끝점 표시
    assert out[200, 280:284].any()  # 박스 윗변


def test_no_detection_keeps_image():
    img = np.zeros((480, 640, 3), np.uint8)
    assert not draw(img.copy(), []).any()


if __name__ == "__main__":
    run_all(globals())
