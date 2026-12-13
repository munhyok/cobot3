"""촬영 노드: 요청을 받은 뒤에 들어온 RGB-D 동기 프레임 한 장을 서비스로 돌려준다.

요청 이전 stamp 의 프레임은 쓰지 않는다 (팔이 탐색 자세로 가기 전 프레임 방지).

서비스: perception/capture (strawberry_msgs/srv/CaptureRgbd)
실행 (scan_grasp/.venv, README "준비" 후: /opt/ros/jazzy·ros_ws/install source):
  .venv/bin/python capture_synced.py --ros-args -p use_sim_time:=true
"""
import threading
import time

from message_filters import ApproximateTimeSynchronizer, Subscriber
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from strawberry_msgs.srv import CaptureRgbd

from pipeline import MSG_CAPTURE_FAILED, MSG_OK, frame_is_after  # noqa: I100  같은 폴더 (우리 코드)
from ros_image import DEPTH_SCALE, RGB_TO_BGR

QOS_DEPTH = 10
POLL_S = 0.01  # s, 새 프레임 확인 간격


class CaptureSynced(Node):
    """rgb·depth 동기 프레임을 받아 두고, 요청 이후 프레임 한 장을 서비스로 준다."""

    def __init__(self):
        super().__init__('capture_synced')
        self.declare_parameter('rgb_topic', 'rgb')
        self.declare_parameter('depth_topic', 'depth')
        self.declare_parameter('camera_info_topic', 'camera_info')
        self.declare_parameter('service_name', 'perception/capture')
        self.declare_parameter('sync_slop_s', 0.05)        # s, rgb·depth 시각 차 허용
        self.declare_parameter('capture_timeout_s', 1.0)   # s, 요청 이후 프레임 대기

        param = self.get_parameter
        self._timeout_s = param('capture_timeout_s').value
        self._lock = threading.Lock()
        self._latest = None       # (rgb, depth)
        self._camera_info = None

        sub_group = ReentrantCallbackGroup()
        self.create_subscription(CameraInfo, param('camera_info_topic').value,
                                 self._on_camera_info, QOS_DEPTH, callback_group=sub_group)
        sync = ApproximateTimeSynchronizer(
            [Subscriber(self, Image, param('rgb_topic').value, callback_group=sub_group),
             Subscriber(self, Image, param('depth_topic').value, callback_group=sub_group)],
            QOS_DEPTH, param('sync_slop_s').value)
        sync.registerCallback(self._on_rgbd)
        self.create_service(CaptureRgbd, param('service_name').value, self._on_capture,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info(f'촬영 서비스 {param("service_name").value}')

    # ------------------------------------------------------------
    # 수신 콜백: 최신 값만 저장
    # ------------------------------------------------------------
    def _on_camera_info(self, msg: CameraInfo) -> None:
        with self._lock:
            self._camera_info = msg

    def _on_rgbd(self, rgb: Image, depth: Image) -> None:
        with self._lock:
            self._latest = (rgb, depth)

    # ------------------------------------------------------------
    # 서비스
    # ------------------------------------------------------------
    def _fresh_frame(self, request_ns: int):
        """요청 이후 stamp 의 (rgb, depth, camera_info). 아직 없으면 None."""
        with self._lock:
            latest, info = self._latest, self._camera_info
        if latest is None or info is None:
            return None
        rgb, depth = latest
        stamp = rgb.header.stamp
        if not frame_is_after(stamp.sec, stamp.nanosec, request_ns):
            return None
        return rgb, depth, info

    def _on_capture(self, _request, response):
        request_ns = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + self._timeout_s
        frame = None
        while time.monotonic() < deadline:
            frame = self._fresh_frame(request_ns)
            if frame is not None:
                break
            time.sleep(POLL_S)

        response.success = False
        if frame is None:
            with self._lock:
                no_info = self._camera_info is None
            reason = 'no camera_info' if no_info else 'timeout'
            response.message = f'{MSG_CAPTURE_FAILED}: {reason}'
            self.get_logger().warn(f'촬영 실패: {response.message}')
            return response

        rgb, depth, info = frame
        if rgb.encoding not in RGB_TO_BGR or depth.encoding not in DEPTH_SCALE:
            response.message = f'{MSG_CAPTURE_FAILED}: encoding {rgb.encoding}/{depth.encoding}'
            self.get_logger().error(f'촬영 실패: {response.message}')
            return response

        response.success = True
        response.message = MSG_OK
        response.rgb, response.depth, response.camera_info = rgb, depth, info
        self.get_logger().info(
            f'촬영 OK | stamp {rgb.header.stamp.sec}.{rgb.header.stamp.nanosec:09d}'
            f' | {rgb.width}x{rgb.height} {rgb.encoding} / {depth.encoding}')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = CaptureSynced()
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
