"""v4: 수확 대상 사진의 원본을 /tmp 파일이 아니라 카메라 토픽에서 받는 부분의 단위 테스트."""

import threading

import numpy as np
from sensor_msgs.msg import Image

from integration_v4.harvest_coordinator_v2_node import (
    HarvestCoordinatorV2,
    image_msg_to_bgr,
    MAX_PINNED_RGB,
    MAX_RECENT_RGB,
    newest_berry_stamp_ns,
)


def _frame(sec: int, nanosec: int, value: int, encoding: str = 'rgb8') -> Image:
    msg = Image(height=2, width=3, encoding=encoding, is_bigendian=0, step=9)
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nanosec
    arr = np.zeros((2, 3, 3), dtype=np.uint8)
    arr[:, :, 0] = value          # 첫 채널에만 값을 넣는다
    msg.data = arr.tobytes()
    return msg


def _bare_coordinator() -> HarvestCoordinatorV2:
    """ROS 를 띄우지 않고 사진 보관 로직만 시험한다."""
    node = HarvestCoordinatorV2.__new__(HarvestCoordinatorV2)
    node._lock = threading.RLock()
    node._recent_rgb = {}
    node._pinned_rgb = {}
    node._service_images = {}
    node._image_event = threading.Event()
    return node


def test_newest_berry_stamp_ns() -> None:
    assert newest_berry_stamp_ns(['5_100_0', '7_3_1', '7_2_0']) == 7 * 1_000_000_000 + 3
    assert newest_berry_stamp_ns(['berry_0', 'x']) is None
    assert newest_berry_stamp_ns([]) is None


def test_image_msg_to_bgr_swaps_rgb_and_copies() -> None:
    bgr = image_msg_to_bgr(_frame(1, 0, 200, 'rgb8'))
    assert bgr.shape == (2, 3, 3) and int(bgr[0, 0, 2]) == 200 and int(bgr[0, 0, 0]) == 0
    bgr[0, 0, 0] = 9              # 그림을 그릴 수 있어야 한다 (읽기 전용이 아니다)
    same = image_msg_to_bgr(_frame(1, 0, 200, 'bgr8'))
    assert int(same[0, 0, 0]) == 200
    assert image_msg_to_bgr(_frame(1, 0, 0, 'mono8')) is None


def test_raw_frame_is_the_one_the_detector_used() -> None:
    """딸기마다 그 딸기를 탐지한 프레임을 돌려준다. 그 뒤에 온 프레임과 섞이지 않는다."""
    node = _bare_coordinator()
    node._on_rgb(_frame(10, 1, 50))
    node._on_rgb(_frame(10, 2, 60))
    node._on_service_image(_frame(10, 1, 0))      # 탐지기가 (10, 1) 프레임으로 추론했다
    for i in range(MAX_RECENT_RGB + 5):            # 수확하는 동안 새 프레임이 계속 들어온다
        node._on_rgb(_frame(11, i, 70))
    assert (10, 1) not in node._recent_rgb
    assert int(node._raw_bgr_for_berry('10_1_0')[0, 0, 2]) == 50
    assert node._raw_bgr_for_berry('10_2_0') is None      # 탐지에 쓰이지 않고 밀려난 프레임
    assert node._raw_bgr_for_berry('berry_0') is None     # 촬영 시각을 모르는 berry_id


def test_pinned_frames_are_bounded() -> None:
    node = _bare_coordinator()
    for i in range(MAX_PINNED_RGB + 3):
        node._on_rgb(_frame(20, i, i))
        node._on_service_image(_frame(20, i, 0))
    assert len(node._pinned_rgb) == MAX_PINNED_RGB
    assert (20, 0) not in node._pinned_rgb                 # 가장 오래된 것부터 버린다
    assert (20, MAX_PINNED_RGB + 2) in node._pinned_rgb
    assert node._raw_bgr_for_berry(f'20_{MAX_PINNED_RGB + 2}_0') is not None
    assert len(node._pinned_rgb) == MAX_PINNED_RGB
