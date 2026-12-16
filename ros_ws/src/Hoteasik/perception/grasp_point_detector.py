"""딸기 상세 탐지 -> 파지점 x, y, z (m0609_base): rgb·depth 로 딸기와 키포인트를 찾고 TF2 로 베이스 좌표로 바꾼다.

처리 흐름
  1. rgb·depth 동기 수신, camera_info 에서 K
  2. 포즈 모델 (박스 + ripe/unripe + 키포인트 0 줄기 점, 1 꼭지, 2 끝점) 추론
  3. grasp.py: 꼭지·줄기 점 깊이로 역투영 -> 카메라(광학 프레임) 파지점 G = C + r (S - C), r = 0.5
     (꼭지와 줄기 점 가운데. 줄기 깊이가 튀면 꼭지 깊이로 대신)
  4. tf2: 이미지 frame_id(sim_camera) -> m0609_base 변환

출력
  - 상시 (period_s 마다): 로그 + grasp_debug_image (박스·키포인트 + 파지점 하늘색 점, 2D 근사 위치)
  - 서비스 vision/get_grasp_point (strawberry_msgs/srv/GetGraspPoint, 흐름도 5장 ①):
    요청이 올 때만 최신 프레임으로 파지점을 구해 응답하고, 그 순간 이미지에 응답한 파지점을
    주황색 원으로 그려 grasp_service_image 로 발행한다 (rqt 는 마지막 이미지를 계속 보여 준다).
  - 보기: ros2 run rqt_image_view rqt_image_view /grasp_service_image   (상시 화면은 /grasp_debug_image)

실행 (strawberry_ml .venv: ultralytics, ROS 2 Jazzy·strawberry_msgs source 후):
  python3 grasp_point_detector.py --ros-args -p use_sim_time:=true
"""

import json
from pathlib import Path
import time

import cv2
from geometry_msgs.msg import PointStamped, TransformStamped
from message_filters import ApproximateTimeSynchronizer, Subscriber
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from strawberry_msgs.srv import GetGraspPoint
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener
from ultralytics import YOLO

from grasp import detections  # noqa: I100  같은 폴더의 grasp.py (우리 코드라 맨 뒤)

QOS_DEPTH = 10
DEFAULT_MODEL = Path(__file__).resolve().parents[1] / 'models' / 'best.pt'
DEPTH_SCALE = {'32FC1': 1.0, '16UC1': 0.001}  # 깊이 인코딩 -> m 배율 (16UC1 은 mm)
RGB_TO_BGR = {'rgb8': True, 'bgr8': False}     # Ultralytics 는 numpy 입력을 BGR 로 본다
RIPE_CLASS = 0                                 # 2클래스 모델(best_v1.pt): 0 = ripe, 1 = unripe
# 7단계 착색 모델(best.pt: c90~c40, u40) 구간 대표 숙도 점수 (0.8=내수 c80+, 0.7=수출 c70+)
STAGE_RIPENESS = {
    'c90': 0.95,
    'c80': 0.85,
    'c70': 0.75,
    'c60': 0.65,
    'c50': 0.55,
    'c40': 0.45,
    'u40': 0.20,
}

# 서비스 응답 message (흐름도 5장 ①)
MSG_OK = 'OK'
MSG_NO_TARGET = 'NO_TARGET'
MSG_CAPTURE_FAILED = 'CAPTURE_FAILED'
SINGLE_FRAME_SIGMA_MM = 0.0  # 한 프레임만 쓰므로 프레임 간 표준편차 없음 (다중 프레임 융합 전)

# 결과 이미지 그리기 (색은 BGR)
GRASP_COLOR = (255, 255, 0)     # 상시 파지점: 하늘색 점
NO_GRASP_COLOR = (0, 0, 255)    # 파지점 없음: 빨간 글씨
SERVICE_COLOR = (0, 165, 255)   # 서비스 응답 파지점: 주황색 원
GRASP_RADIUS_PX = 5             # px
SERVICE_RADIUS_PX = 9           # px
SERVICE_THICKNESS_PX = 2        # px
TEXT_SCALE = 0.4
TEXT_OFFSET_PX = 8              # px, 점 옆 글씨 간격


def image_to_numpy(msg: Image) -> np.ndarray:
    """sensor_msgs/Image -> numpy (cv_bridge 없이: .venv 의 numpy 2 와 충돌하지 않게)."""
    if msg.encoding in RGB_TO_BGR:
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        img = img[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        return img[..., ::-1] if RGB_TO_BGR[msg.encoding] else img
    dtype = np.float32 if msg.encoding == '32FC1' else np.uint16
    item = np.dtype(dtype).itemsize
    img = np.frombuffer(msg.data, dtype).reshape(msg.height, msg.step // item)
    return img[:, : msg.width]


def numpy_to_image(img: np.ndarray, header) -> Image:
    """BGR numpy -> sensor_msgs/Image (bgr8)."""
    h, w = img.shape[:2]
    return Image(header=header, height=h, width=w, encoding='bgr8', is_bigendian=0,
                 step=w * 3, data=np.ascontiguousarray(img).tobytes())


def ripeness_of(d: dict, class_names=None) -> float:
    """숙도 점수 0 ~ 1: 7단계 착색 모델(c90~c40, u40)과 2클래스 모델(ripe/unripe)을 모두 지원한다."""
    if class_names is not None:
        name = str(class_names.get(d['cls'], '')).lower()
        if name in STAGE_RIPENESS:
            return STAGE_RIPENESS[name]
        if name == 'ripe':
            return float(d['conf'])
        if name == 'unripe':
            return 1.0 - float(d['conf'])
    return float(d['conf']) if d['cls'] == RIPE_CLASS else 1.0 - float(d['conf'])


def project(xyz_cam, k: np.ndarray) -> tuple:
    """카메라(광학 프레임) 3D 점 -> 이미지 픽셀 (u, v)."""
    x, y, z = xyz_cam
    return int(round(k[0, 0] * x / z + k[0, 2])), int(round(k[1, 1] * y / z + k[1, 2]))


class GraspPointDetector(Node):
    """rgb·depth 로 딸기 파지점을 찾아 m0609_base 좌표로 로그·서비스로 낸다."""

    def __init__(self):
        super().__init__('grasp_point_detector')
        self.declare_parameter('rgb_topic', 'rgb')
        self.declare_parameter('depth_topic', 'depth')
        self.declare_parameter('camera_info_topic', 'camera_info')
        self.declare_parameter('model_path', str(DEFAULT_MODEL))
        self.declare_parameter('base_frame', 'm0609_base')
        self.declare_parameter('conf_threshold', 0.25)
        self.declare_parameter('imgsz', 640)                 # px
        self.declare_parameter('period_s', 1.0)              # s, 상시 추론 주기
        self.declare_parameter('sync_slop_s', 0.05)          # s, rgb·depth 시각 차 허용
        self.declare_parameter('tf_timeout_s', 0.2)          # s
        self.declare_parameter('debug_image_topic', 'grasp_debug_image')
        self.declare_parameter('service_name', 'vision/get_grasp_point')
        self.declare_parameter('service_image_topic', 'grasp_service_image')
        self.declare_parameter('service_image_file', '/tmp/grasp_service_latest.png')
        self.declare_parameter('service_time_limit_s', 3.0)  # s, 넘으면 CAPTURE_FAILED
        self.declare_parameter('min_cam_z_m', 0.16)          # m, 이보다 가까우면 자기 그리퍼 오탐 제외
        self.declare_parameter('max_cam_z_m', 0.85)          # m, 이보다 멀면 배경/바닥 깊이 튐 제외
        self.declare_parameter('min_base_z_m', 0.05)         # m, 바닥 아래 비정상 좌표 제외
        self.declare_parameter('roi_enabled', False)         # True면 지정된 2D 픽셀 ROI 내부 파지점만 반환
        self.declare_parameter('roi_x_min_ratio', 0.25)
        self.declare_parameter('roi_x_max_ratio', 0.75)
        self.declare_parameter('roi_y_min_ratio', 0.44)
        self.declare_parameter('roi_y_max_ratio', 0.96)

        param = self.get_parameter
        self._base_frame = param('base_frame').value
        self._conf = param('conf_threshold').value
        self._imgsz = param('imgsz').value
        self._tf_timeout = Duration(seconds=param('tf_timeout_s').value)
        self._service_time_limit = param('service_time_limit_s').value
        self._service_image_file = str(param('service_image_file').value).strip()
        self._min_cam_z = float(param('min_cam_z_m').value)
        self._max_cam_z = float(param('max_cam_z_m').value)
        self._min_base_z = float(param('min_base_z_m').value)
        self._roi_enabled = bool(param('roi_enabled').value)
        self._roi_ratios = (
            float(param('roi_x_min_ratio').value),
            float(param('roi_x_max_ratio').value),
            float(param('roi_y_min_ratio').value),
            float(param('roi_y_max_ratio').value),
        )
        period_s = float(param('period_s').value)

        self._model = YOLO(param('model_path').value)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._k = None
        self._latest = None  # (rgb msg, depth msg): 콜백은 저장만, 처리는 타이머·서비스에서

        self.create_subscription(
            CameraInfo, param('camera_info_topic').value, self._on_camera_info, QOS_DEPTH)
        sync = ApproximateTimeSynchronizer(
            [Subscriber(self, Image, param('rgb_topic').value),
             Subscriber(self, Image, param('depth_topic').value)],
            QOS_DEPTH, param('sync_slop_s').value)
        sync.registerCallback(self._on_rgbd)
        self._debug_pub = (
            self.create_publisher(Image, param('debug_image_topic').value, QOS_DEPTH)
            if period_s > 0.0 else None
        )
        self._service_pub = self.create_publisher(
            Image, param('service_image_topic').value, QOS_DEPTH)
        self._bbox_pub = self.create_publisher(String, '/vision/berry_bboxes', 10)
        self.create_service(GetGraspPoint, param('service_name').value, self._on_get_grasp_point)
        if period_s > 0.0:
            self.create_timer(period_s, self._process)
        self.get_logger().info(
            f'모델 {param("model_path").value} | 기준 프레임 {self._base_frame}'
            f' | 서비스 {param("service_name").value}'
            f' | 상시토픽 {"OFF" if period_s <= 0.0 else f"{period_s:.1f}s"}'
            f' | 저장 {self._service_image_file or "OFF"}')

    # ------------------------------------------------------------
    # 수신 콜백: 값만 저장한다
    # ------------------------------------------------------------
    def _on_camera_info(self, msg: CameraInfo) -> None:
        self._k = np.array(msg.k, float).reshape(3, 3)

    def _on_rgbd(self, rgb: Image, depth: Image) -> None:
        self._latest = (rgb, depth)

    # ------------------------------------------------------------
    # 공통 처리: 추론, TF, 베이스 변환
    # ------------------------------------------------------------
    def _frame_ready(self) -> bool:
        if self._latest is None or self._k is None:
            self.get_logger().info('rgb·depth·camera_info 기다리는 중')
            return False
        rgb_msg, depth_msg = self._latest
        if depth_msg.encoding not in DEPTH_SCALE or rgb_msg.encoding not in RGB_TO_BGR:
            self.get_logger().error(
                f'지원 안 하는 인코딩 rgb {rgb_msg.encoding} depth {depth_msg.encoding}')
            return False
        return True

    def _infer(self, rgb_msg: Image, depth_msg: Image):
        """추론 -> (Ultralytics 결과, 딸기 dict 목록 confidence 내림차순)."""
        result = self._model.predict(
            image_to_numpy(rgb_msg), conf=self._conf, imgsz=self._imgsz, verbose=False)[0]
        berries = detections(result, image_to_numpy(depth_msg), self._k,
                             depth_scale=DEPTH_SCALE[depth_msg.encoding])
        berries.sort(key=lambda d: d['conf'], reverse=True)
        return result, berries

    def _lookup_tf(self, rgb_msg: Image) -> TransformStamped | None:
        """촬영 시각의 카메라 -> 베이스 변환 (지금은 정적 TF 라 시각과 상관없이 같다). 없으면 None."""
        cam_frame = rgb_msg.header.frame_id
        try:
            return self._tf_buffer.lookup_transform(
                self._base_frame, cam_frame, rgb_msg.header.stamp, self._tf_timeout)
        except TransformException as e:
            self.get_logger().warn(f'TF {cam_frame} -> {self._base_frame} 없음: {e}')
            return None

    def _to_base(self, d: dict, rgb_msg: Image, tf: TransformStamped | None):
        """딸기 한 개의 파지점 -> (카메라 PointStamped, 베이스 PointStamped). 구할 수 없으면 None."""
        grasp = d['grasp']
        if tf is None or grasp is None or not grasp['ok']:
            return None
        cam = PointStamped()
        cam.header = rgb_msg.header
        cam.point.x, cam.point.y, cam.point.z = (float(v) for v in grasp['xyz'])
        return cam, do_transform_point(cam, tf)

    # ------------------------------------------------------------
    # 상시 처리 (타이머): 로그 + 하늘색 점 이미지
    # ------------------------------------------------------------
    def _process(self) -> None:
        if not self._frame_ready():
            return
        rgb_msg, depth_msg = self._latest
        result, berries = self._infer(rgb_msg, depth_msg)
        tf = self._lookup_tf(rgb_msg)

        self.get_logger().info(
            f'딸기 {len(berries)} 개 탐지 ({rgb_msg.header.frame_id} -> {self._base_frame})')
        debug = result.plot()  # 박스·클래스·키포인트가 그려진 BGR 이미지
        for i, d in enumerate(berries):
            points = self._to_base(d, rgb_msg, tf)
            self._log_berry(i, d, points, tf is not None)
            self._draw_grasp(debug, i, d, None if points is None else points[1].point)
        self._debug_pub.publish(numpy_to_image(debug, rgb_msg.header))

    def _log_berry(self, i: int, d: dict, points, has_tf: bool) -> None:
        head = f'  [{i}] {self._model.names[d["cls"]]} conf {d["conf"]:.2f}'
        if points is None:
            grasp = d['grasp']
            if not has_tf:
                reason = 'no_tf'
            else:
                reason = 'no_keypoints' if grasp is None else grasp['reason']
            self.get_logger().info(f'{head} | 파지점 없음 ({reason})')
            return
        cam, base = points[0].point, points[1].point
        self.get_logger().info(
            f'{head} | 카메라 z {cam.z:.3f} m'
            f' | {self._base_frame} x {base.x:.3f} y {base.y:.3f} z {base.z:.3f} m')

    def _draw_grasp(self, img: np.ndarray, i: int, d: dict, base) -> None:
        """상시 이미지: 파지점(2D 근사 위치)에 하늘색 점과 번호·base 좌표."""
        if d['grasp_uv'] is None:
            return
        u, v = (int(round(c)) for c in d['grasp_uv'])
        if base is None:
            cv2.putText(img, f'[{i}] no grasp', (u + TEXT_OFFSET_PX, v),
                        cv2.FONT_HERSHEY_SIMPLEX, TEXT_SCALE, NO_GRASP_COLOR, 1, cv2.LINE_AA)
            return
        cv2.circle(img, (u, v), GRASP_RADIUS_PX, GRASP_COLOR, -1)
        cv2.putText(img, f'[{i}] {base.x:.3f} {base.y:.3f} {base.z:.3f}',
                    (u + TEXT_OFFSET_PX, v), cv2.FONT_HERSHEY_SIMPLEX, TEXT_SCALE,
                    GRASP_COLOR, 1, cv2.LINE_AA)

    # ------------------------------------------------------------
    # 서비스: 요청이 올 때만 파지점 응답 + 주황색 원 이미지
    # ------------------------------------------------------------
    def _on_get_grasp_point(self, request, response):
        start = time.monotonic()
        response.success = False
        if not request.scan_trigger:
            response.message = 'SCAN_TRIGGER_FALSE'
            return response
        if not self._frame_ready():
            response.message = MSG_CAPTURE_FAILED
            return response

        rgb_msg, depth_msg = self._latest
        result, berries = self._infer(rgb_msg, depth_msg)
        tf = self._lookup_tf(rgb_msg)
        if tf is None:
            response.message = f'{MSG_CAPTURE_FAILED}: TF 없음'
            return response

        image = result.plot()
        raw_bgr = image_to_numpy(rgb_msg)
        try:
            cv2.imwrite('/tmp/grasp_raw_latest.png', raw_bgr)
        except Exception:
            pass
        roi_box = None
        if self._roi_enabled:
            h_img, w_img = image.shape[:2]
            rx1 = int(round(max(0.0, min(1.0, self._roi_ratios[0])) * w_img))
            rx2 = int(round(max(0.0, min(1.0, self._roi_ratios[1])) * w_img))
            ry1 = int(round(max(0.0, min(1.0, self._roi_ratios[2])) * h_img))
            ry2 = int(round(max(0.0, min(1.0, self._roi_ratios[3])) * h_img))
            roi_box = (rx1, ry1, rx2, ry2)
            cv2.rectangle(image, (rx1, ry1), (rx2, ry2), (0, 0, 255), 2)

        bbox_meta = {}
        for d in berries:  # 이미 confidence 내림차순
            if roi_box is not None and d['grasp_uv'] is not None:
                gu, gv = float(d['grasp_uv'][0]), float(d['grasp_uv'][1])
                if not (roi_box[0] <= gu <= roi_box[2] and roi_box[1] <= gv <= roi_box[3]):
                    continue
            ripeness = ripeness_of(d, self._model.names)
            points = self._to_base(d, rgb_msg, tf)
            if points is None or ripeness < request.min_ripeness:
                continue
            cam, base = points
            if (
                cam.point.z < self._min_cam_z
                or cam.point.z > self._max_cam_z
                or base.point.z < self._min_base_z
            ):
                self.get_logger().info(
                    f'  [skip_range] conf={d["conf"]:.2f} cam_z={cam.point.z:.3f}m '
                    f'base=({base.point.x:.3f},{base.point.y:.3f},{base.point.z:.3f})'
                )
                continue
            base.header.frame_id = self._base_frame
            index = len(response.grasp_points)
            bid_str = f'{rgb_msg.header.stamp.sec}_{rgb_msg.header.stamp.nanosec}_{index}'
            response.grasp_points.append(base)
            response.ripeness_scores.append(float(ripeness))
            response.berry_ids.append(bid_str)
            response.confidences.append(float(d['conf']))
            response.sigma_mm.append(SINGLE_FRAME_SIGMA_MM)
            bbox_meta[bid_str] = {
                'bbox': [round(float(v), 1) for v in d['box']],
                'grasp_uv': [round(float(v), 1) for v in d['grasp_uv']] if d.get('grasp_uv') is not None else None,
                'class': str(self._model.names.get(d['cls'], '')),
                'ripeness': round(float(ripeness), 4),
                'conf': round(float(d['conf']), 4),
            }
            self._draw_service_point(image, index, cam.point, base.point)

        try:
            self._bbox_pub.publish(String(data=json.dumps({
                'berries': bbox_meta,
                'roi_box': list(roi_box) if roi_box is not None else None,
            }, ensure_ascii=False)))
        except Exception:
            pass

        elapsed = time.monotonic() - start
        if elapsed > self._service_time_limit:
            response.grasp_points, response.ripeness_scores, response.berry_ids = [], [], []
            response.confidences, response.sigma_mm = [], []
            response.message = f'{MSG_CAPTURE_FAILED}: {elapsed:.2f} s 초과'
            return response
        response.success = len(response.grasp_points) > 0
        response.message = MSG_OK if response.success else MSG_NO_TARGET
        self._service_pub.publish(numpy_to_image(image, rgb_msg.header))
        if self._service_image_file:
            try:
                cv2.imwrite(self._service_image_file, image)
            except Exception as exc:
                self.get_logger().warn(f'서비스 이미지 저장 실패 ({self._service_image_file}): {exc}')
        self.get_logger().info(
            f'서비스 | {response.message} | 파지점 {len(response.grasp_points)} 개'
            f' (탐지 {len(berries)}, min_ripeness {request.min_ripeness:.2f})'
            f' | {elapsed * 1000:.0f} ms')
        for i, p in enumerate(response.grasp_points):
            self.get_logger().info(
                f'  [{i}] {response.berry_ids[i]} conf {response.confidences[i]:.2f}'
                f' | {self._base_frame} x {p.point.x:.3f} y {p.point.y:.3f} z {p.point.z:.3f} m')
        return response

    def _draw_service_point(self, img: np.ndarray, i: int, cam, base) -> None:
        """서비스 이미지: 응답한 3D 파지점을 이미지로 투영해 주황색 원과 번호·base 좌표."""
        u, v = project((cam.x, cam.y, cam.z), self._k)
        cv2.circle(img, (u, v), SERVICE_RADIUS_PX, SERVICE_COLOR, SERVICE_THICKNESS_PX,
                   cv2.LINE_AA)
        cv2.putText(img, f'[{i}] {base.x:.3f} {base.y:.3f} {base.z:.3f}',
                    (u + SERVICE_RADIUS_PX + TEXT_OFFSET_PX, v), cv2.FONT_HERSHEY_SIMPLEX,
                    TEXT_SCALE, SERVICE_COLOR, 1, cv2.LINE_AA)


def main(args=None):
    rclpy.init(args=args)
    node = GraspPointDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
