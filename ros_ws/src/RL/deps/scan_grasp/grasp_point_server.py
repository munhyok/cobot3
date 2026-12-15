"""파지점 노드: 태원의 이동 완료 토픽을 받으면 촬영 → 탐지 → 파지점 x, y, z (m0609_base) → 전송.

처리 흐름 (트리거 1회)
  1. 촬영 서비스 perception/capture (CaptureRgbd): 요청 이후 RGB-D 한 장 + camera_info
  2. 탐지 서비스 perception/detect (DetectStrawberries): 박스·클래스·신뢰도·키포인트
  3. grasp.py: 꼭지·줄기 점 깊이 역투영 -> 카메라 광학 프레임 파지점 (가운데, r = 0.5)
  4. tf2 (쿼터니언 회전 + 이동): 촬영 stamp 의 카메라 frame -> m0609_base
  5. 숙도 필터 (min_ripeness, 실행 중 ros2 param set 가능) + confidence 내림차순
  6. 결과 저장 (테스트용 조회 서비스가 돌려줌) + grasp_service_image 발행
  7. push_enabled 이면 받는 쪽 서비스 vision/grasp_points (ReportGraspPoints) 로 전송

시작은 이동 완료 토픽(arm/scan_pose_reached, std_msgs/Bool data=true)으로만 한다.
조회 서비스 vision/get_grasp_point (GetGraspPoint) 는 마지막 결과만 돌려준다 (요청 필드는 쓰지 않음).

실행 (scan_grasp/.venv, README "준비" 후: /opt/ros/jazzy·ros_ws/install source):
  .venv/bin/python grasp_point_server.py --ros-args -p use_sim_time:=true
"""
import threading
import time

import cv2
from geometry_msgs.msg import PointStamped
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from strawberry_msgs.srv import CaptureRgbd, DetectStrawberries, GetGraspPoint, ReportGraspPoints
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from pipeline import (MSG_CAPTURE_FAILED, MSG_DETECT_FAILED, MSG_NO_TARGET,  # noqa: I100
                      MSG_OK, MSG_TF_FAILED, SINGLE_FRAME_SIGMA_MM, add_grasps, make_berry_id,
                      select_targets, unpack_detections)
from ros_image import DEPTH_SCALE, image_to_numpy, numpy_to_image, project

QOS_DEPTH = 10
MSG_NO_RESULT_YET = 'NO_RESULT_YET'
MSG_PIPELINE_ERROR = 'PIPELINE_ERROR'  # 예상 못 한 예외 (노드는 계속 돈다)

# 결과 이미지 (색은 BGR, 기존 노드와 같은 주황 원)
SERVICE_COLOR = (0, 165, 255)
SERVICE_RADIUS_PX = 9
SERVICE_THICKNESS_PX = 2
TEXT_SCALE = 0.4
TEXT_OFFSET_PX = 8


class PipelineError(Exception):
    """파이프라인 단계 실패. message 는 응답 message 로 그대로 쓴다."""


class GraspPointServer(Node):
    """이동 완료 토픽 -> 촬영·탐지 서비스 -> 파지점 계산 -> 저장·전송."""

    def __init__(self):
        super().__init__('grasp_point_server')
        self.declare_parameter('trigger_topic', 'arm/scan_pose_reached')
        self.declare_parameter('capture_service', 'perception/capture')
        self.declare_parameter('detect_service', 'perception/detect')
        self.declare_parameter('query_service', 'vision/get_grasp_point')
        self.declare_parameter('push_enabled', False)
        self.declare_parameter('push_service', 'vision/grasp_points')
        self.declare_parameter('push_timeout_s', 1.0)       # s
        self.declare_parameter('min_ripeness', 0.8)
        self.declare_parameter('base_frame', 'm0609_base')
        self.declare_parameter('tf_timeout_s', 0.2)         # s
        self.declare_parameter('capture_timeout_s', 2.0)    # s, 촬영 서비스 응답 대기
        self.declare_parameter('detect_timeout_s', 3.0)     # s, 탐지 서비스 응답 대기
        self.declare_parameter('service_image_topic', 'grasp_service_image')

        param = self.get_parameter
        self._base_frame = param('base_frame').value
        self._tf_timeout = Duration(seconds=param('tf_timeout_s').value)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._busy_lock = threading.Lock()
        self._result_lock = threading.Lock()
        self._last = GetGraspPoint.Response(success=False, message=MSG_NO_RESULT_YET)

        work_group = ReentrantCallbackGroup()  # 트리거 콜백 안에서 서비스 응답을 기다리므로 재진입 가능
        self._capture_cli = self.create_client(
            CaptureRgbd, param('capture_service').value, callback_group=work_group)
        self._detect_cli = self.create_client(
            DetectStrawberries, param('detect_service').value, callback_group=work_group)
        self._push_cli = self.create_client(
            ReportGraspPoints, param('push_service').value, callback_group=work_group)
        self.create_subscription(Bool, param('trigger_topic').value, self._on_trigger, QOS_DEPTH,
                                 callback_group=work_group)
        self.create_service(GetGraspPoint, param('query_service').value, self._on_query,
                            callback_group=MutuallyExclusiveCallbackGroup())
        self._image_pub = self.create_publisher(
            Image, param('service_image_topic').value, QOS_DEPTH)
        self.get_logger().info(
            f'트리거 {param("trigger_topic").value} | 조회 {param("query_service").value}'
            f' | 전송 {param("push_service").value} ({"켬" if param("push_enabled").value else "끔"})')

    # ------------------------------------------------------------
    # 트리거
    # ------------------------------------------------------------
    def _on_trigger(self, msg: Bool) -> None:
        if not msg.data:
            return
        if not self._busy_lock.acquire(blocking=False):
            self.get_logger().warn('처리 중, 트리거 무시')
            return
        try:
            self._run_once()
        finally:
            self._busy_lock.release()

    def _run_once(self) -> None:
        start = time.monotonic()
        try:
            response, image = self._compute()
        except PipelineError as e:
            response, image = GetGraspPoint.Response(success=False, message=str(e)), None
        except Exception as e:  # noqa: BLE001  예상 못 한 예외로 노드가 죽지 않게 실패 결과로 남긴다
            message = f'{MSG_PIPELINE_ERROR}: {type(e).__name__}: {e}'
            response, image = GetGraspPoint.Response(success=False, message=message), None
        with self._result_lock:
            self._last = response
        elapsed_ms = (time.monotonic() - start) * 1000
        self._log_result(response, elapsed_ms)
        if image is not None:
            self._image_pub.publish(image)
        if response.success and self.get_parameter('push_enabled').value:
            self._push(response)

    # ------------------------------------------------------------
    # 파이프라인
    # ------------------------------------------------------------
    def _call(self, client, request, timeout_s: float, fail_msg: str):
        """서비스 호출 후 응답을 기다린다 (콜백 스레드에서). 실패하면 PipelineError."""
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise PipelineError(f'{fail_msg}: service {client.srv_name} not available')
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout_s):
            client.remove_pending_request(future)
            raise PipelineError(f'{fail_msg}: service timeout {timeout_s:.1f} s')
        return future.result()

    def _compute(self):
        """촬영 → 탐지 → 파지점 → 베이스 변환 → 선택. -> (GetGraspPoint.Response, 결과 Image | None)."""
        param = self.get_parameter
        cap = self._call(self._capture_cli, CaptureRgbd.Request(),
                         param('capture_timeout_s').value, MSG_CAPTURE_FAILED)
        if not cap.success:
            raise PipelineError(cap.message)
        rgb, depth = cap.rgb, cap.depth
        k = np.array(cap.camera_info.k, float).reshape(3, 3)

        det = self._call(self._detect_cli, DetectStrawberries.Request(rgb=rgb),
                         param('detect_timeout_s').value, MSG_DETECT_FAILED)
        if not det.success:
            raise PipelineError(det.message)
        try:
            berries = unpack_detections(det.class_ids, det.confidences, det.boxes_xyxy,
                                        det.keypoints_xy)
        except ValueError as e:
            raise PipelineError(f'{MSG_DETECT_FAILED}: bad arrays ({e})') from e

        add_grasps(berries, image_to_numpy(depth), k, DEPTH_SCALE[depth.encoding])

        cam_frame = rgb.header.frame_id
        try:
            tf = self._tf_buffer.lookup_transform(
                self._base_frame, cam_frame, rgb.header.stamp, self._tf_timeout)
        except TransformException as e:
            raise PipelineError(f'{MSG_TF_FAILED}: {cam_frame} -> {self._base_frame} ({e})') from e

        for d in berries:
            d['cam_xyz'], d['base_xyz'] = None, None
            grasp = d['grasp']
            if grasp is None or not grasp['ok']:
                continue
            cam = PointStamped(header=rgb.header)
            cam.point.x, cam.point.y, cam.point.z = (float(v) for v in grasp['xyz'])
            base = do_transform_point(cam, tf).point
            d['cam_xyz'] = (cam.point.x, cam.point.y, cam.point.z)
            d['base_xyz'] = (base.x, base.y, base.z)

        targets = select_targets(berries, float(param('min_ripeness').value))
        response = GetGraspPoint.Response()
        stamp = rgb.header.stamp
        for i, d in enumerate(targets):
            p = PointStamped()
            p.header.stamp = stamp
            p.header.frame_id = self._base_frame
            p.point.x, p.point.y, p.point.z = d['base_xyz']
            response.grasp_points.append(p)
            response.berry_ids.append(make_berry_id(stamp.sec, stamp.nanosec, i))
            response.ripeness_scores.append(float(d['ripeness']))
            response.confidences.append(float(d['conf']))
            response.sigma_mm.append(SINGLE_FRAME_SIGMA_MM)
        response.success = len(targets) > 0
        response.message = MSG_OK if response.success else MSG_NO_TARGET
        self.get_logger().info(
            f'탐지 {len(berries)} 개 → 파지점 {len(targets)} 개'
            f' (min_ripeness {float(param("min_ripeness").value):.2f})')
        return response, self._draw(rgb, k, targets)

    def _draw(self, rgb: Image, k: np.ndarray, targets: list) -> Image:
        """rgb 위에 응답 파지점을 주황 원과 번호·base 좌표로 그린다."""
        img = image_to_numpy(rgb).copy()
        for i, d in enumerate(targets):
            u, v = project(d['cam_xyz'], k)
            x, y, z = d['base_xyz']
            cv2.circle(img, (u, v), SERVICE_RADIUS_PX, SERVICE_COLOR, SERVICE_THICKNESS_PX,
                       cv2.LINE_AA)
            cv2.putText(img, f'[{i}] {x:.3f} {y:.3f} {z:.3f}',
                        (u + SERVICE_RADIUS_PX + TEXT_OFFSET_PX, v), cv2.FONT_HERSHEY_SIMPLEX,
                        TEXT_SCALE, SERVICE_COLOR, 1, cv2.LINE_AA)
        return numpy_to_image(img, rgb.header)

    def _log_result(self, r, elapsed_ms: float) -> None:
        # rclpy 는 한 호출 자리에서 로그 수준이 바뀌면 ValueError 를 낸다: info·warn 을 다른 자리에서 부른다
        text = f'결과 | {r.message} | 파지점 {len(r.grasp_points)} 개 | {elapsed_ms:.0f} ms'
        if r.success:
            self.get_logger().info(text)
        else:
            self.get_logger().warn(text)
        for i, p in enumerate(r.grasp_points):
            self.get_logger().info(
                f'  [{i}] {r.berry_ids[i]} conf {r.confidences[i]:.2f}'
                f' | {self._base_frame} x {p.point.x:.3f} y {p.point.y:.3f} z {p.point.z:.3f} m')

    # ------------------------------------------------------------
    # 전송 / 조회
    # ------------------------------------------------------------
    def _push(self, r) -> None:
        req = ReportGraspPoints.Request(
            grasp_points=r.grasp_points, ripeness_scores=r.ripeness_scores,
            berry_ids=r.berry_ids, confidences=r.confidences)
        try:
            ack = self._call(self._push_cli, req, self.get_parameter('push_timeout_s').value,
                             'PUSH_FAILED')
        except PipelineError as e:
            self.get_logger().warn(f'전송 실패 (결과는 저장됨): {e}')
            return
        if ack.accepted:
            self.get_logger().info(f'전송 OK ({len(r.grasp_points)} 개)')
        else:
            self.get_logger().warn(f'받는 쪽이 거부: {ack.message}')

    def _on_query(self, _request, response):
        with self._result_lock:
            last = self._last
        response.success = last.success
        response.message = last.message
        response.grasp_points = list(last.grasp_points)
        response.ripeness_scores = list(last.ripeness_scores)
        response.berry_ids = list(last.berry_ids)
        response.confidences = list(last.confidences)
        response.sigma_mm = list(last.sigma_mm)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = GraspPointServer()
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
