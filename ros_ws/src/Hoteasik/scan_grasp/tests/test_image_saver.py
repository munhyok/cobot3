"""image_saver: 탐지·파지 이미지 메시지를 PNG 파일로 저장하는지."""
import numpy as np
import pytest

cv2 = pytest.importorskip('cv2')
pytest.importorskip('rclpy')
saver = pytest.importorskip('image_saver')

from builtin_interfaces.msg import Time  # noqa: E402
from std_msgs.msg import Header  # noqa: E402

from ros_image import numpy_to_image  # noqa: E402


def _msg(sec=12, nanosec=5):
    img = np.zeros((4, 6, 3), np.uint8)
    img[0, 0] = (255, 0, 0)  # BGR 파랑
    return numpy_to_image(img, Header(stamp=Time(sec=sec, nanosec=nanosec), frame_id='sim_camera'))


def test_image_path_uses_kind_and_stamp(tmp_path):
    path = saver.image_path(tmp_path, 'detect', _msg().header.stamp)
    assert path == tmp_path / 'detect_12_000000005.png'


def test_image_path_does_not_overwrite(tmp_path):
    first = saver.image_path(tmp_path, 'grasp', _msg().header.stamp)
    first.write_bytes(b'x')  # Stop/Play 로 sim 시각이 되돌아가 같은 stamp 가 다시 와도 덮어쓰지 않는다
    second = saver.image_path(tmp_path, 'grasp', _msg().header.stamp)
    assert second == tmp_path / 'grasp_12_000000005_1.png'


def test_save_image_writes_png_with_same_pixels(tmp_path):
    path = tmp_path / 'a.png'
    saver.save_image(_msg(), path)
    img = cv2.imread(str(path))
    assert img.shape == (4, 6, 3)
    assert tuple(img[0, 0]) == (255, 0, 0)
