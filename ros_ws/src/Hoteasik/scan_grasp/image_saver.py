"""이미지 저장 노드: 탐지 이미지와 파지 이미지를 트리거마다 PNG 로 저장한다 (rqt 창 대신 확인용).

구독: detect_service_image (detect_objects 탐지 결과), grasp_service_image (grasp_point_server 파지점)
저장: <save_dir>/<노드 시작 시각>/detect_<stamp>.png, grasp_<stamp>.png
  - stamp 는 촬영 프레임의 시각이라 같은 트리거의 두 이미지가 같은 이름 뒤쪽을 가진다.
  - 같은 이름이 이미 있으면 _1, _2 … 를 붙인다 (Isaac Stop/Play 로 sim 시각이 되돌아갈 때).
  - 촬영·탐지가 실패하면 이미지가 발행되지 않으므로 저장되는 것도 없다.

실행 (scan_grasp/.venv, README "준비" 후: /opt/ros/jazzy·ros_ws/install source):
  .venv/bin/python image_saver.py --ros-args -p use_sim_time:=true
"""
from datetime import datetime
from pathlib import Path

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

from ros_image import image_to_numpy  # noqa: I100  같은 폴더 (우리 코드)

QOS_DEPTH = 10
DEFAULT_SAVE_DIR = Path(__file__).resolve().parent / 'images'  # scan_grasp/images
RUN_DIR_FORMAT = '%Y%m%d_%H%M%S'


def image_path(run_dir: Path, kind: str, stamp) -> Path:
    """<run_dir>/<kind>_<sec>_<nanosec>.png. 이미 있으면 _1, _2 … 를 붙여 덮어쓰지 않는다."""
    base = f'{kind}_{stamp.sec}_{stamp.nanosec:09d}'
    path = run_dir / f'{base}.png'
    n = 0
    while path.exists():
        n += 1
        path = run_dir / f'{base}_{n}.png'
    return path


def save_image(msg: Image, path: Path) -> None:
    """sensor_msgs/Image (rgb8·bgr8) 를 PNG 로 쓴다."""
    if not cv2.imwrite(str(path), image_to_numpy(msg)):
        raise OSError(f'imwrite 실패: {path}')


class ImageSaver(Node):
    """탐지·파지 이미지 토픽을 받아 파일로 저장한다."""

    def __init__(self):
        super().__init__('image_saver')
        self.declare_parameter('save_dir', str(DEFAULT_SAVE_DIR))
        self.declare_parameter('detect_image_topic', 'detect_service_image')
        self.declare_parameter('grasp_image_topic', 'grasp_service_image')

        param = self.get_parameter
        self._run_dir = Path(param('save_dir').value).expanduser() / datetime.now().strftime(RUN_DIR_FORMAT)
        self._run_dir.mkdir(parents=True, exist_ok=True)
        for kind, topic in (('detect', param('detect_image_topic').value),
                            ('grasp', param('grasp_image_topic').value)):
            self.create_subscription(Image, topic, lambda msg, k=kind: self._on_image(k, msg), QOS_DEPTH)
        self.get_logger().info(f'이미지 저장 폴더 {self._run_dir}')

    def _on_image(self, kind: str, msg: Image) -> None:
        path = image_path(self._run_dir, kind, msg.header.stamp)
        try:
            save_image(msg, path)
        except Exception as e:  # noqa: BLE001  저장 실패로 노드가 죽지 않게
            self.get_logger().error(f'저장 실패 | {kind} | {type(e).__name__}: {e}')
            return
        self.get_logger().info(f'저장 | {path.name}')


def main(args=None):
    rclpy.init(args=args)
    node = ImageSaver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
