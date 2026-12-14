"""상자 높이맵 측정 노드 (설계 문서 4.2, 4.3, 6.1). 로봇마다 하나, 네임스페이스 /robot_a 또는 /robot_b.

판단은 core.crate_measurement.CrateMeasurementSession이 하고, 이 노드는 ROS 연결만 한다.

카메라는 수확 로봇 팔 손목의 D455다 (2026-12-12). 파라미터 camera_ns(기본 /camera) 아래 토픽을 구독한다.
구독 (c = camera_ns. 절대 이름이 아니면 네임스페이스 기준 상대 이름)
    <c>/color/image_raw                            sensor_msgs/Image (rgb8/bgr8)
    <c>/aligned_depth_to_color/image_raw           sensor_msgs/Image (16UC1 mm 또는 32FC1 m)
    <c>/color/camera_info                          sensor_msgs/CameraInfo (처음 받은 값으로 카메라 모델 생성)
    <c>/semantic_segmentation                      sensor_msgs/Image (mask_source=gt_semantic일 때만)
    mir_stopped, crate_locked                      std_msgs/Bool   ⚠ RobotStatus·ConveyorStatus 정의 전 임시
    mir_moved, crate_exchanged, crate_external_placement   std_msgs/Empty  저장된 높이맵 무효화 (임시)
    TF  <crate_seat_frame> ← <camera_frame>        프레임마다 그 시각의 카메라 자세 (camera_pose_source=tf)
카메라 자세 (camera_pose_source)
    tf      (기본) 프레임 stamp 시각의 TF를 읽어 Frame.t_seat_cam에 넣는다. 못 읽으면 그 프레임을 버린다
            → 묶음에 프레임이 모자라 CAMERA_INVALID. 최근 자세가 arm_still_sec 동안 같아야 팔이 멈춘 것으로 본다
    nominal 설정 파일(crate_cam.yaml)의 공칭 촬영 자세를 쓴다. 팔은 항상 멈춘 것으로 본다 (가짜 카메라 시험용)
서비스
    measure_crate                                  strawberry_crate_msgs/MeasureCrate
발행
    crate_height_map                               strawberry_crate_msgs/CrateHeightMap (Reliable, Transient Local, depth 1)

실행 예:
    ros2 run strawberry_crate crate_height_mapper --ros-args -r __ns:=/robot_a
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import replace
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Empty
from tf2_ros import Buffer, TransformException, TransformListener

from strawberry_crate_msgs.msg import CrateHeightMap
from strawberry_crate_msgs.srv import MeasureCrate

from ..core.camera_model import Intrinsics
from ..core.crate_measurement import (
    BASELINE,
    POST_PLACE,
    PRE_SELECT,
    CrateMeasurementSession,
    Frame,
    MeasureResult,
    RobotState,
)
from ..core.error_codes import CAMERA_INVALID
from ..core.euler import quat_to_matrix
from ..crate_setup import CrateSetup, load_crate_setup
from ..frame_io import FrameBuffer, PoseStillness, StampPairer, color_to_rgb, depth_to_m, image_to_array

REASON_BY_CODE = {MeasureCrate.Request.BASELINE: BASELINE, MeasureCrate.Request.PRE_SELECT: PRE_SELECT,
                  MeasureCrate.Request.POST_PLACE: POST_PLACE}


def _stamp(msg_stamp) -> float:
    return msg_stamp.sec + msg_stamp.nanosec * 1e-9


def _default_config_dir() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory("strawberry_crate")) / "config")
    except Exception:  # noqa: BLE001  (소스 폴더에서 바로 실행)
        return str(Path(__file__).resolve().parents[2] / "config")


def height_map_msg(r: MeasureResult, setup: CrateSetup, robot: str, frame_id: str, stamp) -> CrateHeightMap:
    m = CrateHeightMap()
    m.header.frame_id = frame_id
    m.header.stamp = stamp
    m.request_id, m.robot_id, m.crate_id, m.reason = r.request_id, robot, r.crate_id, r.reason
    m.grid_hash = setup.grid.grid_hash
    m.zone_centers = [Point(x=float(z.center[0]), y=float(z.center[1]), z=0.0) for z in setup.grid.zones]

    def f32(a):
        return [] if a is None else [float(v) for v in np.asarray(a, dtype=np.float32)]

    m.zone_height_m = f32(r.zone_height)
    m.zone_mean_height_m = f32(r.zone_mean_height)
    m.zone_valid_ratio = f32(r.zone_valid_ratio)
    m.zone_state = [] if r.zone_state is None else [int(v) for v in r.zone_state]
    m.berry_instance_count = int(min(r.berry_instance_count, 65535))
    m.mask_source, m.valid, m.uncertain = r.mask_source, r.valid, r.uncertain
    m.error_code = r.error_code
    m.placement_result, m.detected_zone_index = r.placement_result, int(r.detected_zone_index)
    return m


class CrateHeightMapper(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("crate_height_mapper", **kwargs)
        ns = self.get_namespace().strip("/")
        self.robot = self.declare_parameter("robot", ns or "robot_a").value
        config_dir = self.declare_parameter("config_dir", _default_config_dir()).value
        zones_file = self.declare_parameter("zones_file", "").value or None
        self.use_camera_info = bool(self.declare_parameter("use_camera_info", True).value)
        slop = float(self.declare_parameter("sync_slop_sec", 0.02).value)
        self.frame_timeout = float(self.declare_parameter("frame_timeout_sec", 0.5).value)
        self.require_status = bool(self.declare_parameter("require_status", True).value)
        cam_ns = str(self.declare_parameter("camera_ns", "/camera").value).rstrip("/")
        self.camera_frame = self.declare_parameter("camera_frame", "camera_color_optical_frame").value
        self.seat_frame = self.declare_parameter("crate_seat_frame", "").value or f"{self.robot}/crate_seat"
        self.pose_source = self.declare_parameter("camera_pose_source", "tf").value
        if self.pose_source not in ("tf", "nominal"):
            raise ValueError(f"camera_pose_source는 tf 또는 nominal: {self.pose_source}")
        self.tf_timeout = float(self.declare_parameter("tf_timeout_sec", 0.2).value)
        still_sec = float(self.declare_parameter("arm_still_sec", 0.3).value)
        ids = list(self.declare_parameter("berry_semantic_ids", [0]).value)
        self.berry_ids = tuple(int(i) for i in ids if int(i) > 0) or None  # [0] = 설정 파일 값 사용

        self.setup = load_crate_setup(config_dir, self.robot, zones_file)
        source = self.setup.segmenter_cfg.get("mask_source", "hsv")
        self.pairer = StampPairer(slop, need_rgb=source != "gt_semantic", need_semantic=source == "gt_semantic")
        self.buffer = FrameBuffer()
        self.session: CrateMeasurementSession | None = None
        self._lock = threading.Lock()  # 측정·무효화 알림 (측정 중 알림은 끝난 뒤 반영)
        self._session_lock = threading.Lock()  # 세션 생성만 (영상 콜백이 측정에 막히지 않게 따로 둔다)
        self._status = {"mir_stopped": False, "crate_locked": False}
        mp = self.setup.measure_params
        self._still = PoseStillness(mp.pose_tol_m, mp.pose_tol_deg, still_sec)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        img = ReentrantCallbackGroup()
        srv = MutuallyExclusiveCallbackGroup()
        q = qos_profile_sensor_data
        self.create_subscription(Image, f"{cam_ns}/color/image_raw", self._on_color, q, callback_group=img)
        self.create_subscription(Image, f"{cam_ns}/aligned_depth_to_color/image_raw", self._on_depth, q,
                                 callback_group=img)
        self.create_subscription(CameraInfo, f"{cam_ns}/color/camera_info", self._on_info, q, callback_group=img)
        if source == "gt_semantic":
            self.create_subscription(Image, f"{cam_ns}/semantic_segmentation", self._on_semantic, q,
                                     callback_group=img)
        for name in self._status:
            self.create_subscription(Bool, name, lambda m, k=name: self._status.__setitem__(k, bool(m.data)), 10,
                                     callback_group=img)
        events = MutuallyExclusiveCallbackGroup()  # 측정 중이면 끝날 때까지 기다렸다 반영
        for topic, method in (("mir_moved", "notify_mir_moved"), ("crate_exchanged", "notify_crate_exchanged"),
                              ("crate_external_placement", "notify_placement")):
            self.create_subscription(Empty, topic, lambda _m, k=method: self._notify(k), 10, callback_group=events)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(CrateHeightMap, "crate_height_map", latched)
        self.create_service(MeasureCrate, "measure_crate", self._on_measure, callback_group=srv)

        if not self.use_camera_info:
            self._make_session(None)
        self.get_logger().info(
            f"{self.robot}: 상자 {self.setup.crate_type}, 구역 {len(self.setup.grid.zones)}개 "
            f"(grid_hash {self.setup.grid.grid_hash}), mask_source={source}, 카메라 {cam_ns}, "
            f"카메라 자세 = {self.pose_source}"
            + (f" ({self.seat_frame} ← {self.camera_frame})" if self.pose_source == "tf" else " (설정 파일의 공칭 자세)"))

    # -------------------------------------------------------------- 연결
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _make_session(self, intrinsics: Intrinsics | None) -> None:
        cam = self.setup.camera(intrinsics)
        seg = self.setup.segmenter(cam, self.berry_ids)
        self.session = CrateMeasurementSession(
            cam, self.setup.grid, seg, clock=self._now, sleep=time.sleep,
            get_frame=self._next_frame, get_state=self._state,
            params=self.setup.measure_params)

    def _notify(self, method: str) -> None:
        with self._lock:
            if self.session is not None:
                getattr(self.session, method)()
        self.get_logger().info(f"{method}")

    def _camera_pose(self, stamp: float | None, timeout: float) -> np.ndarray | None:
        """crate_seat ← 카메라 광학 프레임 (4×4). stamp가 None이면 가장 최근 값. 못 읽으면 None."""
        when = Time() if stamp is None else Time(seconds=int(stamp), nanoseconds=int(round((stamp % 1.0) * 1e9)),
                                                 clock_type=self.get_clock().clock_type)
        try:
            t = self.tf_buffer.lookup_transform(self.seat_frame, self.camera_frame, when,
                                                timeout=Duration(seconds=timeout))
        except TransformException as e:
            self.get_logger().warn(f"카메라 자세 TF 없음 ({self.seat_frame} ← {self.camera_frame}): {e}",
                                   throttle_duration_sec=5.0)
            return None
        tr, q = t.transform.translation, t.transform.rotation
        m = np.eye(4)
        m[:3, :3] = quat_to_matrix((q.x, q.y, q.z, q.w))[:3, :3]
        m[:3, 3] = (tr.x, tr.y, tr.z)
        return m

    def _next_frame(self) -> Frame | None:
        """다음 새 프레임. tf 방식이면 그 프레임을 찍은 시각의 카메라 자세를 붙인다 (못 읽으면 프레임을 버림)."""
        f = self.buffer.next_frame(self.frame_timeout)
        if f is None or self.pose_source != "tf":
            return f
        pose = self._camera_pose(f.stamp, self.tf_timeout)
        return None if pose is None else replace(f, t_seat_cam=pose)

    def _state(self) -> RobotState:
        stopped = self._status["mir_stopped"] or not self.require_status
        locked = self._status["crate_locked"] or not self.require_status
        if self.pose_source != "tf":
            return RobotState(stopped, locked, True)
        pose = self._camera_pose(None, 0.0)
        if pose is None:
            # 자세를 아예 못 읽는 것은 '팔이 움직임'이 아니다. 여기서는 통과시키고, 프레임마다 자세를 붙이는
            # _next_frame이 프레임을 버려 CAMERA_INVALID로 끝나게 한다 (자세 없는 프레임은 측정에 쓰이지 않는다)
            self._still.reset()
            return RobotState(stopped, locked, True)
        return RobotState(stopped, locked, self._still.update(self._now(), pose))

    # -------------------------------------------------------------- 영상
    def _push(self, frames) -> None:
        for f in frames:
            self.buffer.push(f)

    def _on_color(self, msg: Image) -> None:
        try:
            rgb = color_to_rgb(msg.encoding, msg.height, msg.width, msg.step, msg.data)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        self._push(self.pairer.add("rgb", _stamp(msg.header.stamp), rgb))

    def _on_depth(self, msg: Image) -> None:
        try:
            d = depth_to_m(msg.encoding, msg.height, msg.width, msg.step, msg.data,
                           self.setup.depth_scale, bool(msg.is_bigendian))
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        self._push(self.pairer.add("depth", _stamp(msg.header.stamp), d))

    def _on_semantic(self, msg: Image) -> None:
        try:
            lab = image_to_array(msg.encoding, msg.height, msg.width, msg.step, msg.data, bool(msg.is_bigendian))
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        self._push(self.pairer.add("semantic", _stamp(msg.header.stamp), lab))

    def _on_info(self, msg: CameraInfo) -> None:
        if not self.use_camera_info:
            return
        intr = Intrinsics.from_k(list(msg.k), int(msg.width), int(msg.height))
        if self.session is None:
            with self._session_lock:
                if self.session is None:
                    self._make_session(intr)
                    self.get_logger().info(f"camera_info 수신: {msg.width}×{msg.height}, fx {intr.fx:.1f}")
                    return
        if self.session.camera.intrinsics != intr:
            self.get_logger().warn("camera_info가 바뀜 — 무시함 (노드 재시작 필요)", throttle_duration_sec=10.0)

    # -------------------------------------------------------------- 서비스
    def _on_measure(self, req: MeasureCrate.Request, resp: MeasureCrate.Response) -> MeasureCrate.Response:
        reason = REASON_BY_CODE.get(req.reason)
        if reason is None:
            resp.success, resp.message = False, f"알 수 없는 reason {req.reason}"
            return resp
        with self._lock:
            if self.session is None:
                resp.success, resp.error_code, resp.message = False, CAMERA_INVALID, "camera_info를 아직 받지 못함"
                return resp
            self.buffer.reset()
            self._still.reset()  # 요청을 받은 뒤부터 arm_still_sec 동안 멈춰 있어야 한다
            timeout = float(req.timeout_sec) if req.timeout_sec > 0 else None
            try:
                r = self.session.measure(reason, int(req.target_zone_index), timeout, req.request_id, req.crate_id)
            except ValueError as e:
                resp.success, resp.message = False, str(e)
                return resp
        resp.success, resp.error_code, resp.message = r.success, r.error_code, r.message
        stamp = self.get_clock().now().to_msg()
        if not math.isnan(r.stamp):
            stamp.sec, stamp.nanosec = int(r.stamp), int(round((r.stamp % 1.0) * 1e9)) % 1_000_000_000
        resp.map = height_map_msg(r, self.setup, self.robot, self.seat_frame, stamp)
        resp.placement_result = r.placement_result
        resp.detected_zone_index = r.detected_zone_index
        resp.rise_volume_m3 = float(r.rise_volume)
        if r.valid:
            self.pub.publish(resp.map)
        text = f"{reason} {req.request_id}: success={r.success} {r.error_code} {r.placement_result} {r.message}"
        if r.success and not r.error_code:
            self.get_logger().info(text)
        else:  # rclpy는 한 호출 위치에서 수준을 바꿀 수 없어 따로 부른다
            self.get_logger().warn(text)
        return resp


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CrateHeightMapper()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
