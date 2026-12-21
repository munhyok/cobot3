"""
4단계: 저속 주행 중 1차 원거리 딸기 탐지(완숙 + M0609 실효범위 + K-of-N) 노드.

실행: ros2 run taewon_nav_vision strawberry_detector_node
"""

import math
from pathlib import Path
from typing import List, Optional, Tuple

from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from taewon_nav_vision.workspace_filter import (
    DEFAULT_WORKSPACE_YAML,
    DetectionCandidate,
    WorkspaceFilter,
)
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

# ============================================================
# 1. 상수
# ============================================================
DEFAULT_FX = 615.0  # px
DEFAULT_FY = 615.0  # px
DEFAULT_MIN_RED_PIXELS = 120
DEFAULT_BASE_OFFSET_X_M = 0.0  # m (m0609_base 기준 카메라 X 오프셋)
DEFAULT_BASE_OFFSET_Y_M = 0.10  # m
DEFAULT_BASE_OFFSET_Z_M = 0.35  # m
DEFAULT_CAMERA_FRAME = 'camera_color_optical_frame'
DEFAULT_RESUME_COOLDOWN_DIST_M = 0.30  # m (주행 재개 후 무한 재정지 방지 이동 거리)
SENSOR_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)


# ============================================================
# 2. StrawberryDetectorNode 클래스
# ============================================================
class StrawberryDetectorNode(Node):
    """활성 구역 내에서 1차 원거리 탐지 + WorkspaceFilter로 정지 트리거를 발행한다."""

    def __init__(self) -> None:
        super().__init__('strawberry_detector_node')

        self.declare_parameter('workspace_yaml', str(DEFAULT_WORKSPACE_YAML))
        self.declare_parameter('fx', DEFAULT_FX)
        self.declare_parameter('fy', DEFAULT_FY)
        self.declare_parameter('min_red_pixels', DEFAULT_MIN_RED_PIXELS)
        self.declare_parameter('camera_frame', DEFAULT_CAMERA_FRAME)
        self.declare_parameter('resume_cooldown_dist_m', DEFAULT_RESUME_COOLDOWN_DIST_M)

        ws_path = Path(self.get_parameter('workspace_yaml').get_parameter_value().string_value)
        self._fx = self.get_parameter('fx').get_parameter_value().double_value
        self._fy = self.get_parameter('fy').get_parameter_value().double_value
        self._min_red_pixels = (
            self.get_parameter('min_red_pixels').get_parameter_value().integer_value
        )
        self._camera_frame = (
            self.get_parameter('camera_frame').get_parameter_value().string_value
        )
        self._resume_cooldown_dist_m = (
            self.get_parameter('resume_cooldown_dist_m').get_parameter_value().double_value
        )

        self._filter = WorkspaceFilter(ws_path)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._zone_active = False
        self._latest_depth: Optional[np.ndarray] = None
        self._latest_odom_xy: Optional[Tuple[float, float]] = None
        self._cooldown_start_xy: Optional[Tuple[float, float]] = None
        self._in_resume_cooldown = False

        self._detected_pub = self.create_publisher(Bool, 'vision/strawberry_detected', 10)
        self._det_array_pub = self.create_publisher(
            Detection2DArray, 'vision/strawberry_1st_det', 10
        )

        self.create_subscription(Bool, 'zone/active', self._on_zone_active, 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(Bool, 'nav/resume_event', self._on_resume_event, 10)
        self.create_subscription(
            Image, 'camera/depth/image_raw', self._on_depth, SENSOR_QOS
        )
        self.create_subscription(
            Image, 'camera/color/image_raw', self._on_color, SENSOR_QOS
        )

        self.get_logger().info('1차 원거리 딸기 탐지 노드 시작')

    def _on_zone_active(self, msg: Bool) -> None:
        """구역 활성화 상태 변경 시 K-of-N 슬라이딩 윈도우를 초기화한다."""
        if msg.data != self._zone_active:
            self._zone_active = bool(msg.data)
            self._filter.reset_window()

    def _on_resume_event(self, msg: Bool) -> None:
        """주행 재개 이벤트 수신 시 일정 거리 전진 전까지 1차 탐지 쿨다운을 활성화한다."""
        if not msg.data or self._resume_cooldown_dist_m <= 0.0:
            return
        self._in_resume_cooldown = True
        self._cooldown_start_xy = self._latest_odom_xy
        self._filter.reset_window()
        self.get_logger().info(
            f'주행 재개 쿨다운 시작 ({self._resume_cooldown_dist_m:.2f} m 이동 후 탐지 재개)'
        )

    def _on_odom(self, msg: Odometry) -> None:
        """Odometry 위치 갱신 및 주행 재개 쿨다운 거리를 확인한다."""
        cur_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))
        self._latest_odom_xy = cur_xy
        if not self._in_resume_cooldown:
            return
        if self._cooldown_start_xy is None:
            self._cooldown_start_xy = cur_xy
            return
        moved_m = math.hypot(
            cur_xy[0] - self._cooldown_start_xy[0], cur_xy[1] - self._cooldown_start_xy[1]
        )
        if moved_m >= self._resume_cooldown_dist_m:
            self._in_resume_cooldown = False
            self._cooldown_start_xy = None
            self._filter.reset_window()
            self.get_logger().info(
                f'주행 재개 쿨다운 해제 ({moved_m:.2f} m 이동) -> 1차 탐지 재활성화'
            )

    def _on_depth(self, msg: Image) -> None:
        """32FC1(m) 또는 16UC1(mm) 깊이 영상을 float32(m) 배열로 저장한다."""
        if msg.encoding == '32FC1':
            arr = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)
            self._latest_depth = arr
        elif msg.encoding == '16UC1':
            arr = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
            self._latest_depth = arr.astype(np.float32) * 0.001

    def _camera_point_to_base(
        self, x_cam: float, y_cam: float, z_cam: float, frame_id: str
    ) -> Tuple[float, float, float]:
        """TF2로 카메라 광학 좌표를 m0609_base로 변환하고, 미수신 시 근사 오프셋으로 폴백한다."""
        src_frame = frame_id if frame_id else self._camera_frame
        try:
            tf_msg = self._tf_buffer.lookup_transform(
                self._filter.base_frame, src_frame, rclpy.time.Time()
            )
            q = tf_msg.transform.rotation
            t = tf_msg.transform.translation
            qx, qy, qz, qw = float(q.x), float(q.y), float(q.z), float(q.w)
            # 쿼터니언 회전: p' = p + 2 * q_vec x (q_vec x p + qw * p)
            uv_x = qy * z_cam - qz * y_cam
            uv_y = qz * x_cam - qx * z_cam
            uv_z = qx * y_cam - qy * x_cam
            uuv_x = qy * uv_z - qz * uv_y
            uuv_y = qz * uv_x - qx * uv_z
            uuv_z = qx * uv_y - qy * uv_x
            rx = x_cam + 2.0 * (qw * uv_x + uuv_x) + float(t.x)
            ry = y_cam + 2.0 * (qw * uv_y + uuv_y) + float(t.y)
            rz = z_cam + 2.0 * (qw * uv_z + uuv_z) + float(t.z)
            return rx, ry, rz
        except TransformException:
            x_base = DEFAULT_BASE_OFFSET_X_M + x_cam
            y_base = DEFAULT_BASE_OFFSET_Y_M + z_cam
            z_base = DEFAULT_BASE_OFFSET_Z_M - y_cam
            return x_base, y_base, z_base

    def _detect_ripe_candidates(
        self,
        rgb: np.ndarray,
        depth_m: Optional[np.ndarray],
        frame_id: str = '',
    ) -> Tuple[List[DetectionCandidate], List[Tuple[int, int, int, int, float]]]:
        """색상 기반 1차 완숙 딸기 후보(m0609_base 기준 좌표 포함)를 추출한다."""
        r = rgb[:, :, 0].astype(np.int16)
        g = rgb[:, :, 1].astype(np.int16)
        b = rgb[:, :, 2].astype(np.int16)
        ripe_mask = (r > 150) & ((r - g) > 55) & ((r - b) > 55)

        pixel_count = int(np.count_nonzero(ripe_mask))
        if pixel_count < self._min_red_pixels:
            return [], []

        ys, xs = np.where(ripe_mask)
        x_min, x_max = int(xs.min()), int(xs.max())
        y_min, y_max = int(ys.min()), int(ys.max())
        cx_px = float((x_min + x_max) * 0.5)
        cy_px = float((y_min + y_max) * 0.5)
        w_px = float(max(1, x_max - x_min))
        h_px = float(max(1, y_max - y_min))

        h, w = rgb.shape[:2]
        if depth_m is not None and depth_m.shape[:2] == (h, w):
            patch = depth_m[y_min:y_max + 1, x_min:x_max + 1]
            valid_d = patch[np.isfinite(patch) & (patch > 0.05) & (patch < 2.5)]
            d_m = float(np.median(valid_d)) if valid_d.size > 0 else 0.55
        else:
            d_m = 0.55

        x_cam = ((cx_px - w * 0.5) / self._fx) * d_m
        y_cam = ((cy_px - h * 0.5) / self._fy) * d_m
        x_base, y_base, z_base = self._camera_point_to_base(x_cam, y_cam, d_m, frame_id)

        conf = min(0.99, 0.75 + (pixel_count / max(1, h * w)) * 5.0)
        cand = DetectionCandidate(
            confidence=conf, is_ripe=True, x_m=x_base, y_m=y_base, z_m=z_base
        )
        return [cand], [(cx_px, cy_px, w_px, h_px, conf)]

    def _on_color(self, msg: Image) -> None:
        """구역 활성 중 컬러 프레임을 검사해 확정 시 정지 트리거를 발행한다."""
        if not self._zone_active or self._in_resume_cooldown:
            self._detected_pub.publish(Bool(data=False))
            return

        if msg.encoding not in ('rgb8', 'bgr8'):
            return

        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        rgb = arr[:, :, ::-1] if msg.encoding == 'bgr8' else arr

        candidates, bboxes = self._detect_ripe_candidates(
            rgb, self._latest_depth, msg.header.frame_id
        )
        result = self._filter.evaluate_frame(candidates)

        det_msg = Detection2DArray()
        det_msg.header = msg.header
        for cx_px, cy_px, w_px, h_px, conf in bboxes:
            det = Detection2D()
            det.bbox.center.position.x = float(cx_px)
            det.bbox.center.position.y = float(cy_px)
            det.bbox.size_x = float(w_px)
            det.bbox.size_y = float(h_px)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = 'ripe_strawberry'
            hyp.hypothesis.score = float(conf)
            det.results.append(hyp)
            det_msg.detections.append(det)

        self._det_array_pub.publish(det_msg)
        self._detected_pub.publish(Bool(data=result.confirmed))
        if result.confirmed:
            self.get_logger().info(
                f'완숙 딸기 확정 ({result.window_hits}/{result.window_size}) -> 정지 트리거 발행'
            )


def main(args: Optional[list] = None) -> None:
    """ROS 2 노드를 실행한다."""
    rclpy.init(args=args)
    node = StrawberryDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
