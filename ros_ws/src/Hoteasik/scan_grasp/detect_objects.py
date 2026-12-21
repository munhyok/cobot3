"""탐지 노드: rgb 한 장을 받아 딸기 박스·클래스·신뢰도·키포인트를 서비스로 돌려준다.

서비스: perception/detect (strawberry_msgs/srv/DetectStrawberries)
  결과 이미지는 detect_service_image 로 한 번 발행 (rqt 확인용)
테스트용 연속 탐지: stream_hz > 0 이면 rgb 를 그 주기로 추론해 detect_debug_image 로 발행
  (탐지만 본다: 깊이·TF·파지점은 계산하지 않는다)

실행 (scan_grasp/.venv, README "준비" 후: /opt/ros/jazzy·ros_ws/install source):
  .venv/bin/python detect_objects.py --ros-args -p use_sim_time:=true
  .venv/bin/python detect_objects.py --ros-args -p use_sim_time:=true -p stream_hz:=2.0
보기: ros2 run rqt_image_view rqt_image_view /detect_debug_image
"""
from pathlib import Path
import threading

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from strawberry_msgs.srv import DetectStrawberries
from ultralytics import YOLO

from pipeline import MSG_DETECT_FAILED, MSG_OK, pack_detections  # noqa: I100  같은 폴더 (우리 코드)
from ros_image import RGB_TO_BGR, image_to_numpy, numpy_to_image

QOS_DEPTH = 10
DEFAULT_MODEL = Path(__file__).resolve().parents[1] / 'models' / 'best.pt'


class DetectObjects(Node):
    """포즈 모델로 딸기를 탐지한다 (서비스 + 선택적 연속 탐지)."""

    def __init__(self):
        super().__init__('detect_objects')
        self.declare_parameter('model_path', str(DEFAULT_MODEL))
        self.declare_parameter('conf_threshold', 0.25)
        self.declare_parameter('imgsz', 640)                    # px
        self.declare_parameter('service_name', 'perception/detect')
        self.declare_parameter('rgb_topic', 'rgb')
        self.declare_parameter('stream_hz', 0.0)                # Hz, 0 = 연속 탐지 끔
        self.declare_parameter('debug_image_topic', 'detect_debug_image')
        self.declare_parameter('service_image_topic', 'detect_service_image')

        param = self.get_parameter
        self._conf = param('conf_threshold').value
        self._imgsz = param('imgsz').value
        self._model = YOLO(param('model_path').value)
        self._lock = threading.Lock()
        self._latest_rgb = None

        model_group = MutuallyExclusiveCallbackGroup()  # 서비스·타이머가 모델을 동시에 쓰지 않게
        self._service_pub = self.create_publisher(
            Image, param('service_image_topic').value, QOS_DEPTH)
        self.create_service(DetectStrawberries, param('service_name').value, self._on_detect,
                            callback_group=model_group)

        stream_hz = float(param('stream_hz').value)
        if stream_hz > 0.0:
            self._debug_pub = self.create_publisher(
                Image, param('debug_image_topic').value, QOS_DEPTH)
            self.create_subscription(Image, param('rgb_topic').value, self._on_rgb, QOS_DEPTH,
                                     callback_group=ReentrantCallbackGroup())
            self.create_timer(1.0 / stream_hz, self._on_stream, callback_group=model_group)
        self.get_logger().info(
            f'모델 {param("model_path").value} | 서비스 {param("service_name").value}'
            f' | 연속 탐지 {"끔" if stream_hz <= 0.0 else f"{stream_hz:.1f} Hz"}')

    def _predict(self, rgb: Image):
        """rgb 메시지 한 장 추론 -> Ultralytics Results."""
        return self._model.predict(
            image_to_numpy(rgb), conf=self._conf, imgsz=self._imgsz, verbose=False)[0]

    # ------------------------------------------------------------
    # 서비스
    # ------------------------------------------------------------
    def _on_detect(self, request, response):
        response.success = False
        rgb = request.rgb
        if rgb.encoding not in RGB_TO_BGR:
            response.message = f'{MSG_DETECT_FAILED}: encoding {rgb.encoding}'
            self.get_logger().error(response.message)
            return response
        try:
            result = self._predict(rgb)
            packed = pack_detections(result)
            image = numpy_to_image(result.plot(), rgb.header)
        except Exception as e:  # noqa: BLE001  추론·변환 실패(OOM, 잘못된 이미지 등)는 응답으로 알린다
            response.message = f'{MSG_DETECT_FAILED}: {type(e).__name__}: {e}'
            self.get_logger().error(response.message)
            return response

        response.class_ids = packed['class_ids']
        response.confidences = packed['confidences']
        response.boxes_xyxy = packed['boxes_xyxy']
        response.keypoints_xy = packed['keypoints_xy']
        response.success = True
        response.message = MSG_OK
        self._service_pub.publish(image)
        self.get_logger().info(f'탐지 OK | 딸기 {len(response.class_ids)} 개')
        return response

    # ------------------------------------------------------------
    # 테스트용 연속 탐지
    # ------------------------------------------------------------
    def _on_rgb(self, msg: Image) -> None:
        with self._lock:
            self._latest_rgb = msg

    def _on_stream(self) -> None:
        with self._lock:
            rgb = self._latest_rgb
        if rgb is None:
            self.get_logger().info('rgb 기다리는 중', throttle_duration_sec=5.0)
            return
        if rgb.encoding not in RGB_TO_BGR:
            self.get_logger().error(f'지원 안 하는 인코딩 {rgb.encoding}',
                                    throttle_duration_sec=5.0)
            return
        try:
            result = self._predict(rgb)
            self._debug_pub.publish(numpy_to_image(result.plot(), rgb.header))
        except Exception as e:  # noqa: BLE001  테스트용 화면이므로 로그만 남기고 계속
            self.get_logger().error(f'연속 탐지 실패: {type(e).__name__}: {e}',
                                    throttle_duration_sec=5.0)
            return
        self.get_logger().info(f'연속 탐지 | 딸기 {len(result.boxes) if result.boxes is not None else 0} 개')

def main(args=None):
    rclpy.init(args=args)
    node = DetectObjects()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
