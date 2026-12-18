"""구역 정지 수확 코디네이터 v2 (6~10단계, 정지 후 팔만 돌려 양쪽 베드 수확).

시작: 팔을 Home 자세(카메라가 그리퍼 위)로 먼저 옮긴 뒤 /zone/arm_ready(true) 발행 -> 순회 시작.
/robot/world_pose 수신 -> 구역의 쪽(left/right)마다 관측 자세 순회
  (정면 -> J1 조금 회전) -> 자세마다 GetGraspPoint -> 새 딸기만 HarvestStem
  -> 한 개 자를 때마다 관측 자세로 복귀 (다음 접근도 카메라-위 경로로 계획되게)
-> Home 자세 복귀 -> /nav/resume_patrol (다음 구역).

v2 변경
  - 카메라가 그리퍼보다 항상 위: 관측 -> 접근 -> 절단 -> 후퇴 -> 관측 복귀 전 구간을 FK로 검사
    (approach_planner), IK warm start = 관측 자세 (goal.backup_joints로 모션 노드에도 전달)
  - 자르는 순서 표시: /grasp_service_image 주황색 원 앞에 구역 누적 순서 '#n'을 그려
    /zone/harvest_order_image 로 발행 (중복 = 'dup', 카메라-위 계획 불가 = 'X', 회색)
  - Isaac Play / Pause / Stop 따라가기 (/sim/state, L5 메인 루프 패턴):
    Pause = 그 자리에서 대기 (팔 보간·시간 제한 멈춤), Stop = 하던 구역 수확 취소 + arm_ready 해제,
    Stop 다음 Play = 시작 자세(Home)부터 처음부터 다시
"""

import json
import math
import threading
import time
from typing import List, Optional, Sequence, Tuple

from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from strawberry_harvest.m0609_kinematics import ARM_JOINTS, M0609Kinematics
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat
from strawberry_harvest_msgs.action import HarvestStem
from strawberry_msgs.srv import GetGraspPoint
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from integration_v4.approach_planner import (
    camera_height_above_gripper,
    estimate_bed_wall_y_m,
    plan_camera_up_approach,
)
from integration_v4.crate_depth_finder import decode_depth_image_m
from integration_v4.sim_state import (
    Aborted,
    EV_NONE,
    EV_RESTART,
    EV_STOP,
    SIM_STOPPED,
    SimGate,
    node_clock,
    wait_clock_started,
)
from integration_v4.order_overlay import (
    draw_order_label,
    image_to_bgr,
    project,
    stamp_key_from_berry_id,
)
from integration_v4.zone_config import (
    is_duplicate_point,
    load_zone_plan,
    scan_poses_rad,
)
from integration_v4.zone_patrol_node import LATCHED_QOS

DEFAULT_SIDES = ('left', 'right')
MAX_SERVICE_IMAGES = 5
MAX_RECENT_RGB = 45                 # 최근 원본 카메라 프레임 보관 수 (탐지 추론이 끝날 때까지 기다리는 용도)
MAX_PINNED_RGB = 12                 # 탐지에 쓰인 원본 프레임 보관 수 (그 딸기를 딸 때까지 남겨 둔다)


def newest_berry_stamp_ns(berry_ids: Sequence[str]) -> Optional[int]:
    """berry_id 들 가운데 가장 늦게 찍힌 사진의 촬영 시각 [ns]. 하나도 못 읽으면 None."""
    keys = [k for k in (stamp_key_from_berry_id(b) for b in berry_ids) if k is not None]
    if not keys:
        return None
    sec, nanosec = max(keys)
    return sec * 1_000_000_000 + nanosec


def image_msg_to_bgr(msg: Image) -> Optional[np.ndarray]:
    """sensor_msgs/Image(rgb8·bgr8·rgba8·bgra8) -> 그림을 그릴 수 있는 BGR 복사본. 그 밖의 인코딩은 None."""
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(str(msg.encoding).lower())
    if channels is None or len(msg.data) < msg.height * msg.step:
        return None
    rows = np.frombuffer(msg.data, dtype=np.uint8, count=msg.height * msg.step).reshape(msg.height, msg.step)
    arr = rows[:, :msg.width * channels].reshape(msg.height, msg.width, channels)[:, :, :3]
    if str(msg.encoding).lower().startswith('rgb'):
        arr = arr[:, :, ::-1]
    return np.ascontiguousarray(arr)

class _OrderCanvas:
    """한 관측 자세의 서비스 이미지 + 파지점 픽셀 위치. 라벨을 그릴 때마다 다시 발행한다."""

    def __init__(self, img: np.ndarray, header, pixels: List[Optional[Tuple[int, int]]]) -> None:
        self.img = img
        self.header = header
        self.pixels = pixels


class HarvestCoordinatorV2(Node):
    """정지 위치에서 관측 자세를 바꿔 가며 닿는 딸기를 모두 수확한 뒤 다음 구역으로 보낸다."""

    def __init__(self, **kwargs) -> None:
        super().__init__('harvest_coordinator_v2', **kwargs)
        self.declare_parameter('zones_file', '')
        self.declare_parameter('min_ripeness', 0.8)
        self.declare_parameter('base_frame', 'm0609_base')
        self.declare_parameter('service_timeout_s', 5.0)
        self.declare_parameter('action_timeout_s', 60.0)
        self.declare_parameter('capture_retry', 1)
        self.declare_parameter('captures_per_pose', 3)      # 관측 자세마다 탐지 서비스 호출 횟수 (합침)
        self.declare_parameter('capture_interval_s', 0.3)   # 호출 사이 대기 (새 카메라 프레임)
        self.declare_parameter('max_pose_age_s', 2.0)
        self.declare_parameter('duplicate_tol_m', 0.03)
        self.declare_parameter('max_reapproach_retries', 3)
        self.declare_parameter('max_shake_retries', 2)
        self.declare_parameter('max_place_retries', 3)
        self.declare_parameter('loader_ready_wait_s', 15.0)
        self.declare_parameter('settle_s', -1.0)  # 음수면 zones 파일 값
        self.declare_parameter('arm_speed_deg_s', -1.0)  # 음수면 zones 파일 값, 0이면 보간 없음
        self.declare_parameter('init_arm_on_start', True)   # 시작 시 Home(카메라 위)로 옮긴 뒤 arm_ready
        self.declare_parameter('service_image_topic', '/grasp_service_image')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('rgb_topic', '/camera/color/image_raw')
        self.declare_parameter('target_image_topic', '/zone/harvest_target_image')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('order_image_topic', '/zone/harvest_order_image')
        self.declare_parameter('service_image_wait_s', 1.0)
        self.declare_parameter('enable_depth_bed_guard', True)
        self.declare_parameter('follow_sim_state', True)    # /sim/state 로 Pause·Stop 따라가기
        self.declare_parameter('sim_state_topic', '/sim/state')
        self.declare_parameter('rescan_each_pick', True)    # 1개 수확 후 관측 자세 복귀 -> 매번 재촬영 (차체 밀림 보정)
        self.declare_parameter('max_picks_per_pose', 15)    # 한 관측 자세당 최대 재촬영·수확 횟수 (무한루프 방지)
        self.declare_parameter('hold_brake_on_harvest', True)  # 구역 수확 중 /cmd_vel=0 능동 브레이크 유지
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('brake_hz', 20.0)
        self.declare_parameter('enable_place_and_exchange', False)  # True면 수확 후 상자 적재 + FULL 시 Y-스테이션 교환
        self.declare_parameter('min_confidence', 0.70)
        self.declare_parameter('max_target_abs_x_m', 0.25)
        self.declare_parameter('min_target_abs_y_m', 0.48)
        self.declare_parameter('max_target_abs_y_m', 0.79)
        self.declare_parameter('occlusion_min_dy_m', 0.04)
        self.declare_parameter('occlusion_max_dx_m', 0.08)

        zones_file = str(self.get_parameter('zones_file').value)
        if not zones_file:
            raise RuntimeError('zones_file 파라미터가 필요합니다')
        self._plan = load_zone_plan(zones_file)
        self._zones = {z.zone_id: z for z in self._plan.zones}
        arm = self._plan.arm
        settle = float(self.get_parameter('settle_s').value)
        self._settle_s = settle if settle >= 0.0 else arm.settle_s
        self._home_rad = [math.radians(v) for v in arm.home_pose_deg]
        loading_cfg = self._plan.raw.get('loading', {}) or {}
        park_deg = loading_cfg.get('exchange_park_pose_deg', [0.0, -45.0, 115.0, 0.0, 20.0, 90.0])
        self._park_rad = [math.radians(float(v)) for v in park_deg]
        self._joint_tol = math.radians(arm.joint_tolerance_deg)
        self._move_timeout = arm.move_timeout_s
        speed = float(self.get_parameter('arm_speed_deg_s').value)
        self._arm_speed = math.radians(speed if speed >= 0.0 else arm.arm_speed_deg_s)
        self._command_dt = 1.0 / arm.command_hz
        self._kin = M0609Kinematics()

        gp = self.get_parameter
        self._min_ripeness = float(gp('min_ripeness').value)
        self._min_confidence = float(gp('min_confidence').value)
        self._max_target_abs_x_m = float(gp('max_target_abs_x_m').value)
        self._min_target_abs_y_m = float(gp('min_target_abs_y_m').value)
        self._max_target_abs_y_m = float(gp('max_target_abs_y_m').value)
        self._occ_min_dy = float(gp('occlusion_min_dy_m').value)
        self._occ_max_dx = float(gp('occlusion_max_dx_m').value)
        self._base_frame = str(gp('base_frame').value)
        self._service_timeout = float(gp('service_timeout_s').value)
        self._action_timeout = float(gp('action_timeout_s').value)
        self._capture_retry = int(gp('capture_retry').value)
        self._captures_per_pose = max(1, int(gp('captures_per_pose').value))
        self._capture_interval = float(gp('capture_interval_s').value)
        self._max_pose_age = float(gp('max_pose_age_s').value)
        self._dup_tol = float(gp('duplicate_tol_m').value)
        self._max_reapproach = int(gp('max_reapproach_retries').value)
        self._max_shake = int(gp('max_shake_retries').value)
        self._max_place_retries = max(0, int(gp('max_place_retries').value))
        self._loader_ready_wait_s = max(0.0, float(gp('loader_ready_wait_s').value))
        self._berry_holding: Optional[bool] = None
        self._last_harvest_retries: Tuple[int, int] = (0, 0)
        self._loader_status: dict = {'front': 'IDLE', 'back': 'IDLE'}
        self._loader_moving: dict = {'front': False, 'back': False}
        self._cam_offset = arm.camera_offset_link6_m
        self._min_cam_above = arm.min_camera_above_m
        self._image_wait = float(gp('service_image_wait_s').value)
        self._rescan_each_pick = bool(gp('rescan_each_pick').value)
        self._max_picks_per_pose = max(1, int(gp('max_picks_per_pose').value))
        self._hold_brake = bool(gp('hold_brake_on_harvest').value)
        self._braking = False
        self._enable_place = bool(gp('enable_place_and_exchange').value)
        self._enable_depth_bed_guard = bool(gp('enable_depth_bed_guard').value)
        self._k: Optional[np.ndarray] = None
        self._latest_depth: Optional[Tuple[np.ndarray, str, float]] = None
        self._berry_bboxes: dict = {}
        self._roi_box: Optional[List[int]] = None
        self._tuck_tail_rad = [math.radians(v) for v in (-45.0, 115.0, 0.0, 60.0, 90.0)]
        self._service_images: dict = {}      # (sec, nanosec) -> Image
        # 탐지기와 다른 PC 에서도 돌 수 있게 원본 사진을 /tmp 파일이 아니라 카메라 토픽으로 받는다
        self._recent_rgb: dict = {}          # (sec, nanosec) -> Image, 최근 프레임
        self._pinned_rgb: dict = {}          # (sec, nanosec) -> Image, 탐지에 쓰인 프레임
        self._target_image_stamp_ns: Optional[int] = None  # 방금 발행한 수확 대상 사진의 stamp
        self._image_event = threading.Event()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._cb = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        # 대기·시간 제한은 전부 노드 시계로 잰다 (use_sim_time 이면 시뮬레이션 시간).
        self._now = node_clock(self)
        self._gate = SimGate(self._now)  # Play 중에만 흐르는 시계 + Stop 횟수(epoch)
        self._run_epoch = 0             # 지금 작업이 시작될 때의 epoch
        self._active_goal = None        # 진행 중 HarvestStem goal handle (Stop 때 취소)
        init_arm = bool(gp('init_arm_on_start').value)
        self._busy = init_arm      # 시작 자세를 맞추는 동안 world_pose 무시
        self._last_stamp_ns = -1
        self._zone_id: Optional[str] = None
        self._joints: dict = {}
        self._joint_event = threading.Event()

        self._grasp_client = self.create_client(
            GetGraspPoint, '/vision/get_grasp_point', callback_group=self._cb)
        self._harvest_client = ActionClient(
            self, HarvestStem, '/motion/harvest_stem', callback_group=self._cb)
        self._resume_client = self.create_client(
            Trigger, '/nav/resume_patrol', callback_group=self._cb)
        self._reserve_client = self.create_client(
            Trigger, '/farm/reserve_next_slot', callback_group=self._cb)
        self._commit_client = self.create_client(
            Trigger, '/farm/commit_slot', callback_group=self._cb)
        self._place_client = self.create_client(
            Trigger, '/motion/place_berry', callback_group=self._cb)
        self._exchange_client = self.create_client(
            Trigger, '/transport/exchange_crate', callback_group=self._cb)
        self._dispatch_clients = {
            'front': self.create_client(Trigger, '/transport/dispatch_front', callback_group=self._cb),
            'back': self.create_client(Trigger, '/transport/dispatch_back', callback_group=self._cb),
        }
        self._place_target_pub = self.create_publisher(PointStamped, '/motion/place_target', 10)
        self._arm_pub = self.create_publisher(JointState, '/adapter/arm_joint_target', 10)
        self._cmd_vel_pub = self.create_publisher(
            Twist, str(gp('cmd_vel_topic').value), 10)
        brake_hz = max(1.0, float(gp('brake_hz').value))
        self.create_timer(1.0 / brake_hz, self._on_brake_tick, callback_group=self._cb)
        self._ready_pub = self.create_publisher(Bool, '/zone/arm_ready', LATCHED_QOS)
        self._order_pub = self.create_publisher(Image, str(gp('order_image_topic').value), 10)
        self._db_event_pub = self.create_publisher(String, '/db/harvest_event', 20)
        self._db_capture_pub = self.create_publisher(String, '/db/capture_event', 20)
        self._target_pub = self.create_publisher(Image, str(gp('target_image_topic').value), 10)
        self.create_subscription(
            Image, str(gp('rgb_topic').value), self._on_rgb, 5, callback_group=self._cb)
        self.create_subscription(
            Image, str(gp('service_image_topic').value), self._on_service_image, 10,
            callback_group=self._cb)
        self.create_subscription(
            String, '/vision/berry_bboxes', self._on_berry_bboxes, 10,
            callback_group=self._cb)
        self.create_subscription(
            Image, str(gp('depth_topic').value), self._on_depth, 5,
            callback_group=self._cb)
        self.create_subscription(
            CameraInfo, str(gp('camera_info_topic').value), self._on_camera_info, 10,
            callback_group=self._cb)
        self.create_subscription(
            JointState, '/joint_states', self._on_joint_states, 10, callback_group=self._cb)
        self.create_subscription(
            String, '/zone/active_id', self._on_zone, LATCHED_QOS, callback_group=self._cb)
        self.create_subscription(
            PoseStamped, '/robot/world_pose', self._on_world_pose, LATCHED_QOS,
            callback_group=self._cb)
        self.create_subscription(
            Bool, '/sim/berry_holding', self._on_berry_holding, 10,
            callback_group=self._cb)
        self.create_subscription(
            String, '/sim/exchange_status', self._on_exchange_status, 10,
            callback_group=self._cb)
        self.create_subscription(
            Odometry, '/loader_front/odom', lambda m: self._on_loader_odom('front', m), 10,
            callback_group=self._cb)
        self.create_subscription(
            Odometry, '/loader_back/odom', lambda m: self._on_loader_odom('back', m), 10,
            callback_group=self._cb)
        if bool(gp('follow_sim_state').value):
            self.create_subscription(
                String, str(gp('sim_state_topic').value), self._on_sim_state, LATCHED_QOS,
                callback_group=self._cb)
        self._init_arm_enabled = init_arm
        self.get_logger().info('구역 정지 수확 코디네이터 v2 시작 (/robot/world_pose 대기)')
        if init_arm:
            self._start_worker(self._init_arm)
        else:
            self._ready_pub.publish(Bool(data=True))

    # ------------------------------------------------------------------ 입력
    def _on_brake_tick(self) -> None:
        """수확 구간 동안 /cmd_vel=0 을 주기 발행해 차동 구동 바퀴의 능동 제동을 유지한다."""
        if self._hold_brake and self._braking and self._gate.state == 'playing':
            self._cmd_vel_pub.publish(Twist())

    def _on_zone(self, msg: String) -> None:
        self._zone_id = msg.data

    def _on_berry_holding(self, msg: Bool) -> None:
        self._berry_holding = bool(msg.data)

    def _on_exchange_status(self, msg: String) -> None:
        raw = str(msg.data or '').strip()
        if ':' in raw:
            lid, st = raw.split(':', 1)
            lid = lid.strip().lower()
            st = st.strip().upper()
        else:
            lid, st = 'front', raw.upper()
        if lid in self._loader_status:
            self._loader_status[lid] = st

    def _on_loader_odom(self, lid: str, msg: Odometry) -> None:
        tw = msg.twist.twist
        self._loader_moving[lid] = (abs(float(tw.linear.x)) >= 0.08) or (abs(float(tw.angular.z)) >= 0.12)

    def _on_berry_bboxes(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        berries = payload.get('berries')
        if isinstance(berries, dict):
            with self._lock:
                self._berry_bboxes.update(berries)
                if len(self._berry_bboxes) > 200:
                    # 최근 100개만 유지
                    keys = list(self._berry_bboxes.keys())[:-100]
                    for k in keys:
                        self._berry_bboxes.pop(k, None)
        roi = payload.get('roi_box')
        if isinstance(roi, list) and len(roi) == 4:
            self._roi_box = [int(v) for v in roi]

    def _publish_single_target_overlay(
        self,
        berry_id: str,
        order: int,
        ripeness: Optional[float],
        header,
        fallback_canvas: Optional[_OrderCanvas],
    ) -> Optional[List[float]]:
        """깨끗한 원본 이미지 위에 지금 수확할 딸기 1개의 BBox만 그려 발행·저장한다."""
        import cv2

        with self._lock:
            binfo = dict(self._berry_bboxes.get(berry_id) or {})
            roi = list(self._roi_box) if self._roi_box is not None else None

        self._target_image_stamp_ns = None
        img = self._raw_bgr_for_berry(berry_id)
        if img is None and fallback_canvas is not None:
            img = fallback_canvas.img.copy()
        if img is None:
            return binfo.get('bbox')

        if roi is not None:
            cv2.rectangle(img, (roi[0], roi[1]), (roi[2], roi[3]), (0, 0, 255), 2)

        bbox = binfo.get('bbox')
        guv = binfo.get('grasp_uv')
        cls_name = str(binfo.get('class') or '')
        if isinstance(bbox, list) and len(bbox) == 4:
            x1, y1, x2, y2 = (int(round(v)) for v in bbox)
            cv2.rectangle(img, (x1, y1), (x2, y2), (40, 230, 80), 3)
            tag = f'#{order} {cls_name} ({ripeness:.2f})' if ripeness is not None else f'#{order} {cls_name}'
            cv2.putText(
                img, tag.strip(), (x1, max(20, y1 - 8)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (40, 230, 80), 2, cv2.LINE_AA,
            )
        if isinstance(guv, list) and len(guv) == 2:
            cv2.circle(img, (int(round(guv[0])), int(round(guv[1]))), 6, (0, 165, 255), -1)

        data = img.tobytes()
        self._order_pub.publish(Image(
            header=header,
            height=img.shape[0], width=img.shape[1],
            encoding='bgr8', is_bigendian=0,
            step=img.shape[1] * 3, data=data))
        # db_logger 가 받아 DB 에 올린다. HARVEST_START 의 target_image_stamp_ns 와 이 stamp 로 짝을 맞춘다
        target_stamp = self.get_clock().now()
        target_msg = Image(
            height=img.shape[0], width=img.shape[1],
            encoding='bgr8', is_bigendian=0,
            step=img.shape[1] * 3, data=data)
        target_msg.header.frame_id = header.frame_id
        target_msg.header.stamp = target_stamp.to_msg()
        self._target_pub.publish(target_msg)
        self._target_image_stamp_ns = int(target_stamp.nanoseconds)
        return [float(v) for v in bbox] if isinstance(bbox, list) and len(bbox) == 4 else None

    def _on_joint_states(self, msg: JointState) -> None:
        with self._lock:
            for name, pos in zip(msg.name, msg.position):
                self._joints[name] = float(pos)
        self._joint_event.set()

    def _on_camera_info(self, msg: CameraInfo) -> None:
        self._k = np.array(msg.k, dtype=float).reshape(3, 3)

    def _on_depth(self, msg: Image) -> None:
        arr = decode_depth_image_m(msg.height, msg.width, msg.encoding, bytes(msg.data))
        if arr is not None:
            with self._lock:
                self._latest_depth = (arr, msg.header.frame_id or 'camera_color_optical_frame', self._now())

    def _measure_bed_wall_y(self, side_sign: float) -> Optional[float]:
        """스캔 시점의 최신 Depth 프레임으로 타겟 쪽 실제 베드 벽 거리(|y|, m0609_base 기준)를 측정한다."""
        if not self._enable_depth_bed_guard:
            return None
        with self._lock:
            dpack = self._latest_depth
            k_mat = None if self._k is None else self._k.copy()
        if dpack is None or k_mat is None:
            return None
        depth_m, cam_frame, stamp_mono = dpack
        if (self._now() - stamp_mono) > 2.0:
            return None
        tf = None
        for src_frame in (cam_frame, 'camera_color_optical_frame'):
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._base_frame, src_frame, rclpy.time.Time(), timeout=Duration(seconds=0.25)
                )
                break
            except TransformException:
                continue
        if tf is None:
            return None
        tr = tf.transform.translation
        q = tf.transform.rotation
        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = quat_xyzw_to_rotmat(np.array([q.x, q.y, q.z, q.w], dtype=np.float64))
        T[:3, 3] = [float(tr.x), float(tr.y), float(tr.z)]
        return estimate_bed_wall_y_m(depth_m, k_mat, T, side_sign)

    def _on_rgb(self, msg: Image) -> None:
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        with self._lock:
            self._recent_rgb[key] = msg
            while len(self._recent_rgb) > MAX_RECENT_RGB:
                self._recent_rgb.pop(next(iter(self._recent_rgb)))

    def _pin_rgb(self, key: Tuple[int, int]) -> None:
        """탐지에 쓰인 원본 프레임을 따로 남겨 둔다 (호출 전에 self._lock 을 잡는다)."""
        frame = self._recent_rgb.get(key)
        if frame is None or key in self._pinned_rgb:
            return
        self._pinned_rgb[key] = frame
        while len(self._pinned_rgb) > MAX_PINNED_RGB:
            self._pinned_rgb.pop(next(iter(self._pinned_rgb)))

    def _raw_bgr_for_berry(self, berry_id: str) -> Optional[np.ndarray]:
        """그 딸기를 탐지한 원본 카메라 프레임(BGR). 받은 적이 없으면 None."""
        key = stamp_key_from_berry_id(berry_id)
        if key is None:
            return None
        with self._lock:
            self._pin_rgb(key)
            frame = self._pinned_rgb.get(key)
        return image_msg_to_bgr(frame) if frame is not None else None

    def _on_service_image(self, msg: Image) -> None:
        key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        with self._lock:
            self._pin_rgb(key)   # 탐지기가 이 프레임으로 추론했다
            self._service_images[key] = msg
            while len(self._service_images) > MAX_SERVICE_IMAGES:
                self._service_images.pop(next(iter(self._service_images)))
        self._image_event.set()

    # ------------------------------------------------------------------ Play / Pause / Stop
    def _on_sim_state(self, msg: String) -> None:
        ev = self._gate.set_state(msg.data)
        if ev == EV_NONE:
            return
        self.get_logger().info(f'Isaac {msg.data} ({ev})')
        if ev == EV_STOP:
            # L5: Stop 을 감지해 둔다 -> 하던 일 취소, 다음 Play 때 처음부터
            self._ready_pub.publish(Bool(data=False))
            handle = self._active_goal
            if handle is not None:
                handle.cancel_goal_async()
        elif ev == EV_RESTART:
            threading.Thread(target=self._restart, daemon=True).start()

    def _restart(self) -> None:
        """Stop 다음 첫 Play: 이전 작업이 끝나길 기다렸다가 시작 자세부터 다시."""
        while True:
            with self._lock:
                if not self._busy:
                    self._busy = True
                    break
            time.sleep(0.05)
        if not self._init_arm_enabled:
            self._ready_pub.publish(Bool(data=True))
            with self._lock:
                self._busy = False
            return
        self.get_logger().info('Stop 다음 Play: 시작 자세(Home)부터 처음부터 다시')
        self._start_worker(self._init_arm)

    def _start_worker(self, target, *args) -> None:
        """_busy 를 잡은 뒤 부른다. 지금 epoch 으로 작업을 돌리고, Stop 이면 조용히 끝낸다."""
        self._run_epoch = self._gate.epoch

        def run() -> None:
            try:
                wait_clock_started(self._now, rclpy.ok)
                target(*args)
            except Aborted:
                self.get_logger().warn('Isaac Stop: 진행 중이던 작업 취소')
            finally:
                self._active_goal = None
                with self._lock:
                    self._busy = False

        threading.Thread(target=run, daemon=True).start()

    def _cp(self) -> None:
        """체크포인트: Pause 면 Play 까지 대기, Stop 이면 Aborted."""
        self._gate.checkpoint(self._run_epoch)

    def _init_arm(self) -> None:
        """작동 전: 팔을 Home 자세(카메라가 그리퍼 위)로 옮기고 /zone/arm_ready 를 낸다."""
        while rclpy.ok() and self._current_arm() is None:
            self._cp()
            self.get_logger().info('시작 자세: /joint_states 대기')
            self._joint_event.wait(timeout=5.0)
        self._cp()
        cur = self._current_arm()
        if cur is not None:
            h = camera_height_above_gripper(self._kin, cur, self._cam_offset)
            self.get_logger().info(f'시작 자세: 카메라가 그리퍼보다 {h * 1000:.0f} mm 위')
        ok = self._move_arm(self._home_rad, '시작 Home 자세')
        h = camera_height_above_gripper(self._kin, self._home_rad, self._cam_offset)
        self.get_logger().info(
            f'시작 Home 자세 {"도달" if ok else "도달 실패(그대로 진행)"}: '
            f'카메라가 그리퍼보다 {h * 1000:.0f} mm 위 -> /zone/arm_ready')
        self._cp()
        self._ready_pub.publish(Bool(data=True))

    def _on_world_pose(self, msg: PoseStamped) -> None:
        stamp_ns = rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds
        age_s = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        if self._gate.state == SIM_STOPPED:
            self.get_logger().debug('Isaac Stop 중: world_pose 무시')
            return
        with self._lock:
            if self._busy:
                self.get_logger().debug('수확 진행 중: world_pose 무시')
                return
            if stamp_ns <= self._last_stamp_ns:
                self.get_logger().debug('이미 처리한 world_pose: 무시')
                return
            if age_s > self._max_pose_age:
                self.get_logger().warn(f'오래된 world_pose ({age_s:.1f}s 전): 무시')
                self._last_stamp_ns = stamp_ns
                return
            self._last_stamp_ns = stamp_ns
            self._busy = True
        self._start_worker(self._run_zone, msg)

    # ------------------------------------------------------------------ 팔
    def _arm_error(self, target: Sequence[float]) -> Optional[float]:
        with self._lock:
            if not all(j in self._joints for j in ARM_JOINTS):
                return None
            current = [self._joints[j] for j in ARM_JOINTS]
        return max(abs(c - t) for c, t in zip(current, target))

    def _current_arm(self) -> Optional[List[float]]:
        with self._lock:
            if not all(j in self._joints for j in ARM_JOINTS):
                return None
            return [self._joints[j] for j in ARM_JOINTS]

    def _publish_arm(self, q: Sequence[float]) -> None:
        cmd = JointState()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.name = list(ARM_JOINTS)
        cmd.position = [float(v) for v in q]
        self._arm_pub.publish(cmd)

    def _move_arm_direct(self, target: Sequence[float], label: str, settle: bool = True) -> bool:
        # 관절 직선 보간으로 보냄 (한 번에 던지면 관절마다 도착 시점이 달라 경로가 휘어짐)
        start = self._current_arm()
        if start is not None and self._arm_speed > 0.0:
            span = max(abs(t - c) for t, c in zip(target, start))
            n = max(1, math.ceil(span / (self._arm_speed * self._command_dt)))
            t0 = self._gate.active_time()
            for k in range(1, n):
                self._cp()          # Pause 면 보간을 그 자리에서 멈춤
                f = k / n
                self._publish_arm([c + (t - c) * f for c, t in zip(start, target)])
                # 시작 시각 기준으로 맞춘다 (스텝마다 쉬면 시계 갱신 간격만큼 밀려 느려진다)
                self._gate.sleep(t0 + k * self._command_dt - self._gate.active_time(), self._run_epoch, poll_s=0.005)
        self._cp()
        self._publish_arm(target)
        # 시간 제한은 재생 시간으로: Pause 동안은 세지 않음
        # (노드 시계 기반: use_sim_time 이면 시뮬레이션 시간으로 잰다)
        deadline = self._gate.active_time() + self._move_timeout
        while self._gate.active_time() < deadline:
            self._cp()
            err = self._arm_error(target)
            if err is not None and err <= self._joint_tol:
                if settle:
                    self._gate.sleep(self._settle_s, self._run_epoch)
                return True
            self._joint_event.clear()
            self._joint_event.wait(timeout=0.1)
        err = self._arm_error(target)
        self.get_logger().warn(
            f'{label} 도달 실패 (오차 {"없음" if err is None else f"{math.degrees(err):.1f}°"})')
        return False

    def _move_arm(self, target: Sequence[float], label: str) -> bool:
        """베드 충돌 방지를 위해 큰 J1 회전이나 넓은 스윙 이동 시 차체 중앙(반경 33.5cm)으로 접고 회전한다."""
        start = self._current_arm()
        if start is not None:
            need_tuck = abs(float(target[0]) - float(start[0])) >= math.radians(25.0)
            if not need_tuck and hasattr(self._kin, 'link_positions'):
                qa = np.asarray(start, dtype=float)
                qb = np.asarray(target, dtype=float)
                n_chk = max(4, int(math.ceil(float(np.max(np.abs(qb - qa))) / math.radians(8.0))))
                for s_i in range(1, n_chk):
                    pts = self._kin.link_positions(qa + (qb - qa) * (s_i / float(n_chk)))
                    if float(np.max(np.abs(pts[2:, 1]))) > 0.48:
                        need_tuck = True
                        break
            if need_tuck:
                q_tuck_a = [float(start[0])] + list(self._tuck_tail_rad)
                q_tuck_b = [float(target[0])] + list(self._tuck_tail_rad)
                if max(abs(a - b) for a, b in zip(start, q_tuck_a)) > 0.12:
                    self._move_arm_direct(q_tuck_a, f'{label}(접기)', settle=False)
                if abs(q_tuck_b[0] - q_tuck_a[0]) > 0.08:
                    self._move_arm_direct(q_tuck_b, f'{label}(중앙회전)', settle=False)
        return self._move_arm_direct(target, label, settle=True)

    # ------------------------------------------------------------------ 서비스·액션
    def _wait(self, future, timeout_s: float):
        """future 완료 대기. 시간 제한은 재생 시간으로 재고, Stop 이면 Aborted."""
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        deadline = self._gate.active_time() + timeout_s
        while not done.wait(timeout=0.05):
            self._cp()
            if self._gate.active_time() > deadline:
                return None
        return future.result()

    def _get_grasp_points(self) -> Optional[GetGraspPoint.Response]:
        for attempt in range(self._capture_retry + 1):
            if not self._grasp_client.wait_for_service(timeout_sec=self._service_timeout):
                res = None
                self.get_logger().error('/vision/get_grasp_point 서비스 없음')
            else:
                req = GetGraspPoint.Request()
                req.scan_trigger = True
                req.min_ripeness = self._min_ripeness
                res = self._wait(self._grasp_client.call_async(req), self._service_timeout)
            if res is not None and res.message != 'CAPTURE_FAILED':
                return res
            reason = 'NO_RESPONSE' if res is None else res.message
            self.get_logger().warn(f'파지점 요청 실패 ({reason}) 시도 {attempt + 1}')
        return None

    def _capture_merged(self, label: str) -> Tuple[Optional[GetGraspPoint.Response], str]:
        """같은 관측 자세에서 탐지 서비스를 여러 번 불러 파지점을 합친다.

        한 장만 보면 탐지 결과가 장마다 달라 딸기를 놓친다 (같은 자세에서도 0개 <-> 3개).
        같은 딸기(duplicate_tol_m 안)는 처음 나온 것 하나만 남긴다.
        반환: (합친 응답 또는 None, 마지막 실패 사유)
        """
        merged = GetGraspPoint.Response()
        counts = []
        why = 'NO_RESPONSE'
        for k in range(self._captures_per_pose):
            if k > 0:
                self._gate.sleep(self._capture_interval, self._run_epoch)
            self._cp()
            res = self._get_grasp_points()
            if res is None or not res.success or not res.grasp_points:
                why = 'NO_RESPONSE' if res is None else res.message
                counts.append(0)
                continue
            counts.append(len(res.grasp_points))
            kept = [(p.point.x, p.point.y, p.point.z) for p in merged.grasp_points]
            for i, pt in enumerate(res.grasp_points):
                xyz = (pt.point.x, pt.point.y, pt.point.z)
                if is_duplicate_point(xyz, kept, self._dup_tol):
                    continue
                kept.append(xyz)
                merged.grasp_points.append(pt)
                merged.berry_ids.append(
                    res.berry_ids[i] if i < len(res.berry_ids) else f'berry_{k}_{i}')
                if i < len(res.ripeness_scores):
                    merged.ripeness_scores.append(res.ripeness_scores[i])
                if i < len(res.confidences):
                    merged.confidences.append(res.confidences[i])
        self.get_logger().info(
            f'{label}: 탐지 {self._captures_per_pose}회 파지점 {counts} -> 합쳐서 '
            f'{len(merged.grasp_points)}개')
        if not merged.grasp_points:
            return None, why
        merged.success = True
        merged.message = 'OK'
        return merged, ''

    def _plan_harvest(
        self,
        xyz: np.ndarray,
        start_q: Sequence[float],
        bed_wall_y_m: Optional[float] = None,
    ) -> Optional[Tuple[np.ndarray, float]]:
        """카메라 위 + 전 링크 베드 여유 + 최소 전개 조건을 만족하는 (접근 quaternion, yaw_deg) 또는 None."""
        arm = self._plan.arm
        return plan_camera_up_approach(
            self._kin, xyz, arm.harvest_tool_roll_deg, arm.pre_approach_dist_m,
            arm.retreat_dist_m, arm.grasp_z_offset_m, arm.cartesian_steps,
            start_q=start_q, cam_offset_link6=self._cam_offset,
            min_camera_above_m=self._min_cam_above,
            bed_wall_y_m=bed_wall_y_m,
        )

    def _harvest(self, berry_id: str, xyz: np.ndarray, frame_id: str, q: np.ndarray,
                 start_q: Sequence[float]) -> bool:
        self._last_harvest_retries = (0, 0)
        if not self._harvest_client.wait_for_server(timeout_sec=self._service_timeout):
            self.get_logger().error('/motion/harvest_stem 액션 서버 없음')
            return False
        goal = HarvestStem.Goal()
        goal.berry_id = berry_id
        goal.target_pose_base.header.stamp = self.get_clock().now().to_msg()
        goal.target_pose_base.header.frame_id = frame_id
        p = goal.target_pose_base.pose
        p.position.x, p.position.y, p.position.z = (float(v) for v in xyz)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in q)
        goal.backup_joints = [float(v) for v in start_q]   # 모션 노드 IK warm start (계획과 같게)
        goal.max_reapproach_retries = self._max_reapproach
        goal.max_shake_retries = self._max_shake
        handle = self._wait(self._harvest_client.send_goal_async(goal), self._service_timeout)
        if handle is None or not handle.accepted:
            self.get_logger().error(f'HarvestStem 거절: {berry_id}')
            return False
        self._active_goal = handle
        try:
            wrapped = self._wait(handle.get_result_async(), self._action_timeout)
        finally:
            self._active_goal = None
        if wrapped is None:
            self.get_logger().error(f'HarvestStem 결과 시간 초과: {berry_id}')
            return False
        r = wrapped.result
        reapp_cnt = int(getattr(r, 'reapproach_count', 0))
        shake_cnt = int(getattr(r, 'shake_retry_count', 0))
        self._last_harvest_retries = (reapp_cnt, shake_cnt)
        self.get_logger().info(
            f'수확 [{berry_id}] success={r.success} reason={r.fail_reason!r} '
            f'retries=({reapp_cnt},{shake_cnt}) {r.elapsed_sec:.1f}s')
        return bool(r.success)

    # ------------------------------------------------------------------ 자르는 순서 이미지
    def _order_canvas(self, res: GetGraspPoint.Response) -> Optional[_OrderCanvas]:
        """응답과 같은 시각의 서비스 이미지를 찾아 파지점 픽셀을 계산한다."""
        key = stamp_key_from_berry_id(res.berry_ids[0]) if res.berry_ids else None
        if key is None or self._k is None:
            self.get_logger().warn('순서 이미지 생략: berry_id 시각 또는 camera_info 없음')
            return None
        deadline = self._gate.active_time() + self._image_wait
        msg = None
        while msg is None:
            with self._lock:
                msg = self._service_images.get(key)
            if msg is not None or self._gate.active_time() > deadline:
                break
            self._image_event.clear()
            self._image_event.wait(timeout=0.05)
        if msg is None:
            self.get_logger().warn('순서 이미지 생략: 응답과 같은 시각의 /grasp_service_image 없음')
            return None
        try:
            img = image_to_bgr(msg.height, msg.width, msg.step, msg.encoding, bytes(msg.data))
        except ValueError as exc:
            self.get_logger().warn(f'순서 이미지 생략: {exc}')
            return None
        cam_frame = msg.header.frame_id
        pixels: List[Optional[Tuple[int, int]]] = []
        for pt in res.grasp_points:
            src = pt.header.frame_id or self._base_frame
            try:
                tf = self._tf_buffer.lookup_transform(
                    cam_frame, src, rclpy.time.Time.from_msg(msg.header.stamp),
                    timeout=Duration(seconds=0.2))
            except TransformException:
                try:
                    tf = self._tf_buffer.lookup_transform(cam_frame, src, rclpy.time.Time())
                except TransformException as exc:
                    self.get_logger().warn(f'순서 이미지: {src}->{cam_frame} TF 없음 ({exc})')
                    pixels.append(None)
                    continue
            p = do_transform_point(PointStamped(header=pt.header, point=pt.point), tf).point
            pixels.append(project((p.x, p.y, p.z), self._k))
        return _OrderCanvas(img, msg.header, pixels)

    def _label(self, canvas: Optional[_OrderCanvas], i: int, text: str, skipped: bool) -> None:
        if canvas is None or i >= len(canvas.pixels) or canvas.pixels[i] is None:
            return
        draw_order_label(canvas.img, canvas.pixels[i], text, skipped)
        h, w = canvas.img.shape[:2]
        self._order_pub.publish(Image(
            header=canvas.header, height=h, width=w, encoding='bgr8', is_bigendian=0,
            step=w * 3, data=canvas.img.tobytes()))

    def _call_trigger(self, client, name: str, timeout_s: float = 15.0) -> Tuple[bool, str]:
        if not client.wait_for_service(timeout_sec=self._service_timeout):
            self.get_logger().error(f'{name} 서비스 없음')
            return False, 'SERVICE_UNAVAILABLE'
        res = self._wait(client.call_async(Trigger.Request()), timeout_s)
        if res is None:
            self.get_logger().error(f'{name} 시간 초과')
            return False, 'TIMEOUT'
        return bool(res.success), str(res.message)

    def _reserve_slot_or_exchange(self, scan_q: Sequence[float]) -> Optional[Tuple[int, List[float], str]]:
        """빈 슬롯을 예약한다. 상자가 FULL 이면 Home 복귀 후 Y-스테이션 교환을 완료하고 재예약한다."""
        for _ in range(2):
            ok, msg = self._call_trigger(self._reserve_client, '/farm/reserve_next_slot', 10.0)
            try:
                data = json.loads(msg) if msg.startswith('{') else {}
            except ValueError:
                data = {}
            if ok and 'xyz_base' in data:
                return int(data['slot_index']), [float(v) for v in data['xyz_base']], str(data.get('loader_id', 'front'))
            if data.get('full'):
                self.get_logger().info('상자 FULL 감지 -> 팔 중앙 안전 수납 후 Y-스테이션 우회 상자 교환 실행')
                self._move_arm(self._park_rad, '상자 교환 대기 안전 수납 자세')
                ex_ok, ex_msg = self._call_trigger(
                    self._exchange_client, '/transport/exchange_crate', 240.0
                )
                if not ex_ok:
                    self.get_logger().error(f'상자 교환 실패: {ex_msg}')
                    return None
                self._move_arm(scan_q, '상자 교환 후 관측 자세 복귀')
                continue
            self.get_logger().warn(f'슬롯 예약 실패: {msg}')
            return None
        return None

    def _place_into_slot(self, slot_xyz: Sequence[float]) -> Tuple[bool, bool]:
        pt = PointStamped()
        pt.header.stamp = self.get_clock().now().to_msg()
        pt.header.frame_id = self._base_frame
        pt.point.x, pt.point.y, pt.point.z = (float(v) for v in slot_xyz)
        self._place_target_pub.publish(pt)
        self._gate.sleep(0.05, self._run_epoch)
        ok, msg = self._call_trigger(self._place_client, '/motion/place_berry', 140.0)
        if ok:
            c_ok, c_msg = self._call_trigger(self._commit_client, '/farm/commit_slot', 10.0)
            self.get_logger().info(f'상자 적재 완료: {msg}')
            if c_ok and c_msg.startswith('{'):
                try:
                    cdata = json.loads(c_msg)
                except ValueError:
                    cdata = {}
                if cdata.get('loader_just_filled'):
                    lid = str(cdata.get('loader_id', 'front'))
                    cli = self._dispatch_clients.get(lid)
                    if cli is not None:
                        d_ok, d_msg = self._call_trigger(cli, f'/transport/dispatch_{lid}', 5.0)
                        self.get_logger().info(
                            f'[{lid}] 상자 FULL -> 백그라운드 Y-스테이션 우회 출차 '
                            f'({d_ok}: {d_msg}), 반대쪽 로더로 무정지 교대 적재'
                        )
            return True, False
        dropped = 'DROPPED_IN_TRANSIT' in msg
        if dropped:
            self.get_logger().warn(
                f'이송 중 딸기 탈락 -> 상자 슬롯 미커밋(다음 딸기 재사용) 후 복귀: {msg}'
            )
        else:
            self.get_logger().warn(f'상자 적재 실패: {msg}')
        return False, dropped

    def _wait_for_loader_ready(self, loader_slot: Optional[str]) -> None:
        """적재 카트가 교환/복귀·정렬 중이거나 주행 중이면 정지·완료될 때까지 대기한다."""
        if not loader_slot or self._loader_ready_wait_s <= 0.0:
            return
        lid = str(loader_slot).lower()
        if lid not in self._loader_status:
            return
        st = self._loader_status[lid]
        moving = self._loader_moving.get(lid, False)
        if st in ('IDLE', 'DONE') and not moving:
            return
        self.get_logger().info(
            f'[{lid}] 적재 카트 도착·정렬 대기 중 (상태={st}, 주행중={moving}, 최대 {self._loader_ready_wait_s:.0f}s)'
        )
        deadline = self._gate.active_time() + self._loader_ready_wait_s
        while rclpy.ok() and self._gate.active_time() < deadline:
            self._cp()
            st = self._loader_status[lid]
            moving = self._loader_moving.get(lid, False)
            if (st in ('IDLE', 'DONE') and not moving) or st == 'FAILED':
                self.get_logger().info(f'[{lid}] 적재 카트 정렬 완료 (상태={st}) -> 작업 재개')
                return
            self._gate.sleep(0.1, self._run_epoch)
        self.get_logger().warn(
            f'[{lid}] 적재 카트 정렬 대기 시간 초과 (상태={self._loader_status[lid]}, '
            f'주행중={self._loader_moving.get(lid, False)}) -> 작업 진행'
        )

    def _place_into_slot_with_retry(
        self, slot_xyz: Sequence[float], scan_q: Sequence[float], loader_slot: Optional[str] = None
    ) -> Tuple[bool, bool]:
        """적재 카트 정렬 확인 후 상자 적재를 시도하고, 비탈락 실패 시 슬롯 재예약 후 재시도한다."""
        cur_xyz = list(slot_xyz)
        cur_loader = loader_slot
        for attempt in range(self._max_place_retries + 1):
            self._wait_for_loader_ready(cur_loader)
            ok, dropped = self._place_into_slot(cur_xyz)
            if ok or dropped:
                return ok, dropped
            if attempt >= self._max_place_retries:
                break
            self.get_logger().warn(
                f'상자 적재 실패 -> 슬롯 재예약 후 재시도 ({attempt + 1}/{self._max_place_retries})'
            )
            self._gate.sleep(0.2, self._run_epoch)
            re_reserved = self._reserve_slot_or_exchange(scan_q)
            if re_reserved is not None:
                cur_xyz = re_reserved[1]
                cur_loader = re_reserved[2]
        return False, False

    def _resume(self) -> None:
        if not self._resume_client.wait_for_service(timeout_sec=self._service_timeout):
            self.get_logger().error('/nav/resume_patrol 서비스 없음')
            return
        res = self._wait(self._resume_client.call_async(Trigger.Request()), self._service_timeout)
        msg = '시간 초과' if res is None else f'success={res.success} ({res.message})'
        self.get_logger().info(f'/nav/resume_patrol 응답: {msg}')

    # ------------------------------------------------------------------ 시퀀스
    def _zone_sides(self) -> Tuple[str, ...]:
        zone = self._zones.get(self._zone_id or '')
        if zone is None:
            self.get_logger().warn(f'구역 정보 없음({self._zone_id}) -> 양쪽 모두 관측')
            return DEFAULT_SIDES
        return zone.sides

    def _run_zone(self, pose: PoseStamped) -> None:
        """한 구역 수확. _start_worker 로 돌리며, Stop 이면 Aborted 로 빠져나가 주행 재개도 안 함."""
        stats = {'ok': 0, 'drop': 0, 'fail': 0, 'skip_dup': 0, 'skip_cam': 0}
        order = 0
        sides = self._zone_sides()
        self.get_logger().info(
            f'[{self._zone_id}] 정지 수신 (x={pose.pose.position.x:.3f}, '
            f'y={pose.pose.position.y:.3f}) -> 관측 쪽 {list(sides)}')
        try:
            wp_p = pose.pose.position
            wp_q = pose.pose.orientation
            self._db_capture_pub.publish(String(data=json.dumps({
                'event': 'WORLD_REFERENCE',
                'zone_id': self._zone_id or '',
                'world_pose': {
                    'x': round(float(wp_p.x), 4),
                    'y': round(float(wp_p.y), 4),
                    'z': round(float(wp_p.z), 4),
                    'qx': round(float(wp_q.x), 5),
                    'qy': round(float(wp_q.y), 5),
                    'qz': round(float(wp_q.z), 5),
                    'qw': round(float(wp_q.w), 5),
                },
                'stamp_ns': time.time_ns(),  # DB 기록 시각은 sim time 이어도 실제 시계
            }, ensure_ascii=False)))
        except Exception:
            pass
        attempted: List[Tuple[float, float, float]] = []
        if self._hold_brake:
            self._braking = True
            self._cmd_vel_pub.publish(Twist())
            self.get_logger().info(f'[{self._zone_id}] 수확 구간 능동 브레이크 ON (/cmd_vel=0)')
        try:
            for side in sides:
                scan_poses = scan_poses_rad(self._plan.arm, side)
                n_poses = len(scan_poses)
                for idx, q in enumerate(scan_poses):
                    label = f'{side} 관측 자세 {idx + 1}/{n_poses} (J1 {math.degrees(q[0]):.1f}°)'
                    if not self._move_arm(q, label):
                        continue
                    picks_here = 0
                    while picks_here < self._max_picks_per_pose:
                        self._cp()
                        scan_tag = f'{label}' if picks_here == 0 else f'{label} 재촬영#{picks_here}'
                        res, why = self._capture_merged(scan_tag)
                        if res is None:
                            self.get_logger().info(f'{scan_tag}: 대상 없음 ({why})')
                            break
                        # 합친 점을 첫 응답의 서비스 이미지에 투영 (모두 같은 팔 자세에서 찍음)
                        canvas = self._order_canvas(res)
                        try:
                            cap_dets = []
                            for k_i, k_pt in enumerate(res.grasp_points):
                                k_bid = res.berry_ids[k_i] if k_i < len(res.berry_ids) else f'berry_{k_i}'
                                k_conf = float(res.confidences[k_i]) if k_i < len(res.confidences) else 0.9
                                k_ripe = float(res.ripeness_scores[k_i]) if k_i < len(res.ripeness_scores) else None
                                cap_dets.append({
                                    'berry_id': str(k_bid),
                                    'xyz_base': [
                                        round(float(k_pt.point.x), 4),
                                        round(float(k_pt.point.y), 4),
                                        round(float(k_pt.point.z), 4),
                                    ],
                                    'confidence': max(0.0, min(1.0, round(k_conf, 4))),
                                    'ripeness': round(k_ripe, 4) if k_ripe is not None else None,
                                })
                            self._db_capture_pub.publish(String(data=json.dumps({
                                'event': 'CAPTURE_BUNDLE',
                                'zone_id': self._zone_id or '',
                                'side': str(side),
                                'pose_index': int(idx),
                                'picks_here': int(picks_here),
                                'joint_state': [round(float(v), 4) for v in q],
                                'image_stamp_ns': newest_berry_stamp_ns(res.berry_ids),
                                'detections': cap_dets,
                                'stamp_ns': time.time_ns(),  # DB 기록 시각은 sim time 이어도 실제 시계
                            }, ensure_ascii=False)))
                        except Exception:
                            pass
                        # 베드 바깥쪽(통로 중심에 가까운 |y|가 작은 얕은 딸기)부터 먼저 수확해 뒤쪽 접근 시 앞 딸기 건드림 방지
                        sorted_indices = sorted(
                            range(len(res.grasp_points)),
                            key=lambda k: (
                                round(abs(res.grasp_points[k].point.y), 3),
                                abs(res.grasp_points[k].point.x),
                            ),
                        )
                        # 스캔 시점 Depth로 실제 베드 벽 거리 측정 (치우쳐 정차 시 자동 안전한 진입각 선택)
                        live_bed_y = self._measure_bed_wall_y(1.0 if side == 'left' else -1.0)
                        if live_bed_y is not None:
                            self.get_logger().info(
                                f'[BedGuard] {scan_tag}: Depth 실측 베드 벽 거리 |y|={live_bed_y:.3f}m'
                            )
                        picked_one = False
                        for i in sorted_indices:
                            pt = res.grasp_points[i]
                            xyz = (pt.point.x, pt.point.y, pt.point.z)
                            if is_duplicate_point(xyz, attempted, self._dup_tol):
                                stats['skip_dup'] += 1
                                self._label(canvas, i, 'dup', True)
                                continue
                            self._cp()
                            attempted.append(xyz)
                            berry_id = res.berry_ids[i] if i < len(res.berry_ids) else f'berry_{i}'
                            conf_i = float(res.confidences[i]) if i < len(res.confidences) else 1.0
                            if conf_i < self._min_confidence:
                                stats['skip_cam'] += 1
                                self._label(canvas, i, 'X', True)
                                self.get_logger().info(
                                    f'수확 건너뜀 [{berry_id}]: 신뢰도 낮음 (conf={conf_i:.2f} < {self._min_confidence:.2f})'
                                )
                                continue
                            if (
                                abs(xyz[0]) > self._max_target_abs_x_m
                                or abs(xyz[1]) < self._min_target_abs_y_m
                                or abs(xyz[1]) > self._max_target_abs_y_m
                            ):
                                stats['skip_cam'] += 1
                                self._label(canvas, i, 'X', True)
                                self.get_logger().info(
                                    f'수확 건너뜀 [{berry_id}]: 안전 작업영역 외 '
                                    f'(x={xyz[0]:+.3f}, y={xyz[1]:+.3f}, 한계 |x|<={self._max_target_abs_x_m:.2f}, '
                                    f'{self._min_target_abs_y_m:.2f}<=|y|<={self._max_target_abs_y_m:.2f})'
                                )
                                continue
                            occluded = any(
                                j != i
                                and (res.grasp_points[j].point.y * xyz[1]) > 0.0
                                and abs(res.grasp_points[j].point.y) < abs(xyz[1]) - self._occ_min_dy
                                and abs(res.grasp_points[j].point.x - xyz[0]) < self._occ_max_dx
                                and res.grasp_points[j].point.z <= xyz[2] + 0.08
                                for j in range(len(res.grasp_points))
                            )
                            if occluded:
                                stats['skip_cam'] += 1
                                self._label(canvas, i, 'X', True)
                                self.get_logger().info(
                                    f'수확 건너뜀 [{berry_id}]: 앞줄 딸기 가림 '
                                    f'(x={xyz[0]:+.3f}, y={xyz[1]:+.3f})'
                                )
                                continue
                            target = np.array(xyz, dtype=float)
                            planned_h = self._plan_harvest(target, q, bed_wall_y_m=live_bed_y)
                            if planned_h is None:
                                stats['skip_cam'] += 1
                                self._label(canvas, i, 'X', True)
                                self.get_logger().warn(
                                    f'수확 건너뜀 [{berry_id}]: 베드 여유/카메라-위 안전 경로 없음 '
                                    f'{np.round(target, 3)} (bed_y={live_bed_y})')
                                continue
                            quat, chosen_yaw = planned_h
                            if self._enable_place and self._berry_holding is True:
                                self.get_logger().warn(
                                    f'[{berry_id}] 그리퍼에 딸기 잔류 감지(/sim/berry_holding=True) -> 다음 수확 전 적재 복구 시도'
                                )
                                carry_slot = self._reserve_slot_or_exchange(q)
                                if carry_slot is not None:
                                    self._place_into_slot_with_retry(carry_slot[1], q, carry_slot[2])
                                if self._berry_holding is True:
                                    self.get_logger().error(
                                        f'[{berry_id}] 그리퍼에 딸기가 계속 남아있어 중복 파지 방지를 위해 수확 중단'
                                    )
                                    break
                            reserved = self._reserve_slot_or_exchange(q) if self._enable_place else None
                            if self._enable_place and reserved is None:
                                self.get_logger().warn(f'[{berry_id}] 상자 슬롯 확보 불가 -> 수확 중단')
                                break
                            order += 1
                            berry_ripe = (
                                round(float(res.ripeness_scores[i]), 4)
                                if i < len(res.ripeness_scores) else None
                            )
                            berry_conf = (
                                round(float(res.confidences[i]), 4)
                                if i < len(res.confidences) else None
                            )
                            berry_bbox = self._publish_single_target_overlay(
                                str(berry_id), order, berry_ripe, pt.header, canvas
                            )
                            try:
                                self._db_event_pub.publish(String(data=json.dumps({
                                    'event': 'HARVEST_START',
                                    'zone_id': self._zone_id or '',
                                    'order': int(order),
                                    'berry_id': str(berry_id),
                                    'ripeness': berry_ripe,
                                    'confidence': berry_conf,
                                    'bbox': berry_bbox,
                                    'target_image_stamp_ns': self._target_image_stamp_ns,
                                    'stem_pose_base': {
                                        'x': round(float(target[0]), 4),
                                        'y': round(float(target[1]), 4),
                                        'z': round(float(target[2]), 4),
                                        'yaw_deg': round(float(chosen_yaw), 2),
                                    },
                                    'stamp_ns': time.time_ns(),  # DB 기록 시각은 sim time 이어도 실제 시계
                                }, ensure_ascii=False)))
                            except Exception:
                                pass
                            self.get_logger().info(
                                f'자르는 순서 #{order}: [{berry_id}] {np.round(target, 3)} '
                                f'(|y|={abs(target[1]):.3f}m, yaw={chosen_yaw:+.0f}°, '
                                f'r={math.hypot(target[0], target[1]):.3f}m)')
                            if self._enable_place and reserved is not None:
                                self._wait_for_loader_ready(reserved[2])
                            t_pick_start = time.monotonic()
                            cut_ok = self._harvest(berry_id, target,
                                                   pt.header.frame_id or self._base_frame, quat, q)
                            reapp_cnt, shake_cnt = self._last_harvest_retries
                            ok = cut_ok
                            dropped = False
                            place_ok: Optional[bool] = None
                            slot_idx: Optional[int] = None
                            loader_slot: Optional[str] = None
                            if reserved is not None:
                                slot_idx, slot_xyz, loader_slot = reserved
                            if cut_ok and self._enable_place and reserved is not None:
                                place_ok, dropped = self._place_into_slot_with_retry(slot_xyz, q, loader_slot)
                                ok = place_ok
                            cycle_sec = max(0.0, time.monotonic() - t_pick_start)
                            try:
                                ev_payload = {
                                    'event': 'HARVEST_CYCLE',
                                    'zone_id': self._zone_id or '',
                                    'order': int(order),
                                    'berry_id': str(berry_id),
                                    'ripeness': berry_ripe,
                                    'confidence': berry_conf,
                                    'bbox': berry_bbox,
                                    'stem_pose_base': {
                                        'x': round(float(target[0]), 4),
                                        'y': round(float(target[1]), 4),
                                        'z': round(float(target[2]), 4),
                                        'yaw_deg': round(float(chosen_yaw), 2),
                                    },
                                    'cut_success': bool(cut_ok),
                                    'reapproach_count': int(reapp_cnt),
                                    'shake_retry_count': int(shake_cnt),
                                    'cut_retry_count': int(reapp_cnt),
                                    'place_success': place_ok,
                                    'in_transit_dropped': bool(dropped),
                                    'success': bool(ok),
                                    'fail_reason': (
                                        'DROPPED_IN_TRANSIT' if dropped
                                        else (None if ok else ('CUT_FAILED' if not cut_ok else 'PLACE_FAILED'))
                                    ),
                                    'cycle_time_sec': round(cycle_sec, 3),
                                    'loader_slot': loader_slot,
                                    'slot_index': slot_idx,
                                    'bed_wall_y_m': round(float(live_bed_y), 4) if live_bed_y is not None else None,
                                    'stamp_ns': time.time_ns(),  # DB 기록 시각은 sim time 이어도 실제 시계
                                }
                                self._db_event_pub.publish(String(data=json.dumps(ev_payload, ensure_ascii=False)))
                            except Exception:
                                pass
                            if ok:
                                stats['ok'] += 1
                            elif dropped:
                                stats['drop'] += 1
                            else:
                                stats['fail'] += 1
                            # 관측 자세로 복귀: 차체(Nova Carter) 미세 이동 반영을 위해 다음 딸기 전에 다시 촬영
                            self._move_arm(q, f'{label} 복귀')
                            picks_here += 1
                            picked_one = True
                            if self._rescan_each_pick:
                                break
                        if not self._rescan_each_pick or not picked_one:
                            break
            self._move_arm(self._home_rad, 'Home 자세')
        finally:
            if self._braking:
                self._braking = False
                self.get_logger().info(f'[{self._zone_id}] 능동 브레이크 OFF (주행 제어 인계)')
        self.get_logger().info(
            f'[{self._zone_id}] 구역 완료: 성공 {stats["ok"]}, 탈락 {stats["drop"]}, '
            f'실패 {stats["fail"]}, 중복 제외 {stats["skip_dup"]}, '
            f'카메라-위 경로 없음 {stats["skip_cam"]}')
        self._cp()
        self._resume()


def main(args=None) -> None:
    """코디네이터 v2를 실행한다."""
    rclpy.init(args=args)
    node = HarvestCoordinatorV2()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
