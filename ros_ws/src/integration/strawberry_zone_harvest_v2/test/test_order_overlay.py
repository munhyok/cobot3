"""자르는 순서 이미지 그리기 테스트 (ROS 없음)."""

import numpy as np
import pytest

from strawberry_zone_harvest_v2.order_overlay import (
    CIRCLE_RADIUS_PX,
    draw_order_label,
    image_to_bgr,
    ORDER_COLOR,
    project,
    SKIP_COLOR,
    stamp_key_from_berry_id,
)


def test_project_matches_pinhole() -> None:
    k = np.array([[500.0, 0.0, 320.0], [0.0, 500.0, 240.0], [0.0, 0.0, 1.0]])
    assert project((0.1, -0.05, 0.5), k) == (420, 190)
    assert project((0.1, 0.0, -0.5), k) is None     # 카메라 뒤


def test_label_is_drawn_left_of_point_only() -> None:
    img = np.zeros((200, 300, 3), np.uint8)
    draw_order_label(img, (200, 100), '#3')
    left = img[:, : 200 - CIRCLE_RADIUS_PX]
    right = img[:, 200 - CIRCLE_RADIUS_PX:]
    assert (left.reshape(-1, 3) == ORDER_COLOR).all(axis=1).any()   # 주황 상자 (원 앞)
    assert not right.any()                                          # 원 자리는 건드리지 않음


def test_skip_label_is_gray() -> None:
    img = np.zeros((100, 200, 3), np.uint8)
    draw_order_label(img, (150, 50), 'dup', skipped=True)
    assert (img.reshape(-1, 3) == SKIP_COLOR).all(axis=1).any()
    assert not (img.reshape(-1, 3) == ORDER_COLOR).all(axis=1).any()


def test_image_to_bgr_handles_rgb_and_padding() -> None:
    rgb = np.zeros((2, 3, 3), np.uint8)
    rgb[0, 0] = (10, 20, 30)
    step = 3 * 3 + 2                                 # 줄 끝 패딩
    raw = np.zeros((2, step), np.uint8)
    raw[:, :9] = rgb.reshape(2, 9)
    bgr = image_to_bgr(2, 3, step, 'rgb8', raw.tobytes())
    assert tuple(bgr[0, 0]) == (30, 20, 10)
    bgr[0, 0] = 0                                    # 쓰기 가능한 복사본
    with pytest.raises(ValueError):
        image_to_bgr(2, 3, step, 'mono8', raw.tobytes())


def test_stamp_key_from_detector_berry_id() -> None:
    assert stamp_key_from_berry_id('1712_500000000_2') == (1712, 500000000)
    assert stamp_key_from_berry_id('berry_1') is None
    assert stamp_key_from_berry_id('a_b_c') is None
