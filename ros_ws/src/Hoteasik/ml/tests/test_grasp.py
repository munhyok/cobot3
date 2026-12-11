"""파지점 계산 (2026-12-11 변경: 꼭지와 줄기 점 사이, GRASP_RATIO = 0.5)."""
import _helpers
from _helpers import run_all

import math

import numpy as np

from inference.grasp import backproject, depth_at, grasp2d, grasp3d

K = np.array([[500.0, 0, 320], [0, 500.0, 240], [0, 0, 1]])


def test_grasp2d_midpoint():
    assert np.allclose(grasp2d((100, 60), (100, 100)), [100, 80])  # (줄기 점, 꼭지)


def test_backproject():
    assert np.allclose(backproject(320, 240, 0.3, K), [0, 0, 0.3])
    assert np.allclose(backproject(420, 240, 0.5, K), [0.1, 0, 0.5])


def test_depth_at_ignores_invalid():
    d = np.zeros((480, 640), np.float32)
    d[238:243, 318:323] = 0.3
    d[240, 320] = 0  # 구멍
    assert abs(depth_at(d, 320, 240) - 0.3) < 1e-6
    assert math.isnan(depth_at(np.zeros((480, 640)), 320, 240))


def test_grasp3d_between_calyx_and_stem():
    d = np.full((480, 640), 0.3, np.float32)  # 카메라와 평행한 평면
    g = grasp3d((320, 190), (320, 240), d, K)  # 줄기 점이 꼭지 50 px 위 = 3 cm
    assert g["ok"] and g["stem_depth"] == "stem"
    assert np.allclose(g["calyx_xyz"], [0, 0, 0.3]) and np.allclose(g["stem_xyz"], [0, -0.03, 0.3])
    assert np.allclose(g["xyz"], [0, -0.015, 0.3], atol=1e-6)


def test_grasp3d_stem_depth_on_background_uses_calyx_depth():
    d = np.full((480, 640), 0.3, np.float32)
    d[185:196, 315:326] = 1.5  # 가는 줄기 대신 뒤 배경 깊이
    g = grasp3d((320, 190), (320, 240), d, K)
    assert g["ok"] and g["stem_depth"] == "calyx"
    assert np.allclose(g["xyz"], [0, -0.015, 0.3], atol=1e-6)


def test_grasp3d_depth_scale_mm():
    d = np.full((480, 640), 300, np.uint16)  # D455 원시 깊이 (mm)
    g = grasp3d((320, 190), (320, 240), d, K, depth_scale=0.001)
    assert g["ok"] and np.allclose(g["xyz"], [0, -0.015, 0.3], atol=1e-6)


def test_grasp3d_invalid_depth_and_degenerate_axis():
    assert grasp3d((320, 190), (320, 240), np.zeros((480, 640)), K)["reason"] == "no_depth"
    d = np.full((480, 640), 0.3, np.float32)
    assert grasp3d((320, 240), (320, 240), d, K)["reason"] == "zero_axis"


if __name__ == "__main__":
    run_all(globals())
