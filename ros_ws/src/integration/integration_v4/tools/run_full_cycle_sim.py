"""MiR250 + 아웃리거 + 4베드 클러스터 딸기 + 적재 로봇(Y-스테이션 교환) 풀 사이클 Isaac Sim 실행기.

기능:
  1. `isaac_ws/world/longbed_mir250_integration.usda` 로드 (30프레임 warmup으로 OmniGraph 크래시 방지)
  2. `PlantVariantCutter` (`dynamic_split` + V-홈 포획 절단 + 절단 전 중력 OFF)
  3. MiR250 물리 아웃리거 4개(`outrigger_FL/FR/RL/RR_joint`) 자동 전개(정지 시 -0.004 m) / 수납(주행 시 +0.055 m)
  4. `/sim/state` (Play/Pause/Stop) 발행 및 `/sim/exchange_cmd` <-> `/sim/exchange_status` 적재 로봇 교환 브리지

실행 (ROS 미소스 터미널):
    cd ~/cobot3
    env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
      ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
      ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      LD_LIBRARY_PATH=$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib \
      ~/isaacsim/python.sh ros_ws/src/integration/integration_v4/tools/run_full_cycle_sim.py

ROS 노드를 다른 PC 에서 띄울 때는 LOCALHOST 대신 SUBNET 으로 띄운다 (README 5.2).

시각: 기본은 시뮬레이션 시간이다. `/clock` 을 발행하고 odom·TF·카메라·관절 상태에 시뮬레이션 시각을 찍으므로
ROS 쪽은 `use_sim_time:=true` (런치 기본값) 로 띄운다. `--wall-time` 을 주면 v3 처럼 실제 시계를 쓰고,
그때는 ROS 쪽도 `use_sim_time:=false` 로 띄운다.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import sys
import time
from typing import Optional

HERE = Path(__file__).resolve()
PKG_DIR = HERE.parents[1]
REPO_DIR = HERE.parents[5]
WORLD_DIR = REPO_DIR / 'isaac_ws' / 'world'  # v4: 월드는 isaac_ws/world 의 것을 쓴다
MUNHYOK_TEST_DIR = REPO_DIR / 'ros_ws' / 'src' / 'munhyok' / 'harvest_test'

for p in (str(MUNHYOK_TEST_DIR), str(PKG_DIR), str(HERE.parent)):
    if p not in sys.path:
        sys.path.insert(0, p)

import run_cut_sim  # noqa: E402

OUTRIGGER_JOINTS = [
    'outrigger_FL_joint',
    'outrigger_FR_joint',
    'outrigger_RL_joint',
    'outrigger_RR_joint',
]
OUTRIGGER_RETRACT_M = 0.055
OUTRIGGER_EXTEND_M = -0.004
OUTRIGGER_STOP_DELAY_S = 0.20
LOADER_CENTER_DIST_M = 0.98
LOADER_WHEEL_RADIUS_M = 0.10
LOADER_WHEEL_BASE_M = 0.403


def _wrap_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def _quat_wxyz_yaw(q) -> float:
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _diff_drive_to_pose(
    cur_x: float,
    cur_y: float,
    cur_yaw: float,
    goal_x: float,
    goal_y: float,
    goal_yaw: float,
    pos_tol: float = 0.03,
    yaw_tol: float = 0.012,
    max_v: float = 0.35,
    max_w: float = 0.85,
) -> tuple[float, float, bool]:
    """Compute differential-drive (v, w) to reach (goal_x, goal_y, goal_yaw) dead-straight (supports reverse).

    Uses longitudinal-distance-blended lateral steering (like docking.line_cmd) so lateral offset
    never fights final heading alignment — guarantees zero residual yaw skew on arrival.
    """
    dx, dy = goal_x - cur_x, goal_y - cur_y
    e_yaw = _wrap_angle(goal_yaw - cur_yaw)
    c, s = math.cos(cur_yaw), math.sin(cur_yaw)
    ex_body = c * dx + s * dy
    ey_body = -s * dx + c * dy

    # Longitudinal position reached (and lateral offset within unrecoverable deadband): calm pure heading align
    if abs(ex_body) <= pos_tol and abs(ey_body) <= 0.06:
        if abs(e_yaw) <= yaw_tol:
            return 0.0, 0.0, True
        w_cap = min(max_w, 0.85)
        w_mag = min(w_cap, max(0.18, 2.0 * abs(e_yaw)))
        return 0.0, (w_mag if e_yaw >= 0.0 else -w_mag), False

    # If still laterally far while longitudinally close, nudge slightly so diff-drive can correct y
    if abs(ex_body) <= pos_tol and abs(ey_body) > 0.06:
        ex_drive = 0.15 if ey_body * math.sin(e_yaw) >= 0 else -0.15
    else:
        ex_drive = ex_body

    # Kinematic braking envelope (a_brake=0.50 m/s^2) prevents overshoot -> no stop-then-reverse bounce
    v_mag = min(max_v, 1.2 * abs(ex_drive), math.sqrt(2.0 * 0.50 * abs(ex_drive)))
    dir_sign = 1.0 if ex_drive >= 0.0 else -1.0
    v = dir_sign * v_mag
    # Fade out lateral steering smoothly as |ex_body| -> 0 so final yaw converges cleanly to goal_yaw
    blend = min(1.0, abs(ex_body) / 0.40)
    lat_steer = max(-0.30, min(0.30, math.atan(2.2 * ey_body))) * dir_sign * blend
    yaw_err_eff = _wrap_angle(e_yaw + lat_steer)
    w = max(-max_w, min(max_w, 2.6 * yaw_err_eff))
    # Reduce forward speed slightly when heading error is large so cart doesn't drift off-center
    v *= max(0.35, math.cos(yaw_err_eff))
    return v, w, False


def parse_args(argv=None):
    p = argparse.ArgumentParser(description='MiR250 아웃리거 + 클러스터 딸기 + 적재 교환 풀 사이클 시뮬레이터')
    p.add_argument('--usd', default=str(WORLD_DIR / 'integration' / 'final_test_v3.usd'))
    p.add_argument('--zones', default=str(PKG_DIR / 'config' / 'zones_mir250_4bed.yaml'))
    p.add_argument('--cut-zones', nargs='+', default=['all'],
                   help='절단 물리를 적용할 구역 목록 (전체는 all)')
    p.add_argument('--reach', type=float, default=1.05, help='m0609_base 도달 반경 (m)')
    p.add_argument('--cut-angle', type=float, default=1.130)
    p.add_argument('--stem-flexibility', default='medium', choices=['medium', 'soft'])
    p.add_argument('--warmup-updates', type=int, default=30)
    p.add_argument('--headless', action='store_true')
    p.add_argument('--no-play', action='store_true')
    p.add_argument('--no-sim-state', action='store_true')
    p.add_argument('--wall-time', action='store_true',
                   help='시뮬레이션 시간 대신 실제 시계로 시각을 찍는다 (/clock 미발행, ROS 는 use_sim_time:=false)')
    p.add_argument('--fruit-gravity-before-cut', action='store_true')
    p.add_argument('--sag-report-s', type=float, default=3.0)
    p.add_argument('--render-radius', type=float, default=3.0,
                   help='로봇팔 기준 딸기 식물 렌더링 반경(m). 밖은 숨김(0이면 전체 렌더링)')
    p.add_argument('--phys-radius', type=float, default=1.5,
                   help='로봇팔 기준 절단/줄기 물리 연산 반경(m). 밖은 스킵(0이면 전체 연산)')
    p.add_argument('--full-rtx', action='store_true',
                   help='기본 경량 RTX 설정 대신 풀 RTX(반사/간접광/AO/LED그림자) 사용')
    p.add_argument('--cam-frame-skip', type=int, default=4,
                   help='D455 RGB/Depth ROS 발행 프레임 스킵 수 (기본 4 -> 5프레임당 1회 약 10~12Hz, 0이면 매 프레임)')
    p.add_argument('--belt-speed', type=float, default=0.40,
                   help='Y-스테이션 컨베이어 벨트 속도 (m/s, 기본 0.40, 원본 0.25)')
    p.add_argument('--pivot-rate', type=float, default=50.0,
                   help='Y-스테이션 피벗 턴테이블 회전 속도 (deg/s, 기본 50.0, 원본 20.0)')
    return p.parse_args(argv)


# 동작에 쓰는 대기·지연(아웃리거, 교환, 재정렬)을 재는 시계. 시뮬레이션 시간 모드에서는 main() 이
# 시뮬레이션 시각으로 바꾼다. 발행 주기 제한과 DB 기록 시각은 이 시계를 쓰지 않고 실제 시계 그대로다.
_behavior_clock = time.monotonic


def behavior_now() -> float:
    return _behavior_clock()


SIM_TIME_GRAPH = '/World/ROS2_Bridge'
SIM_TIME_STAMPED_NODES = ('PublishOdometry', 'PublishOdomTF', 'PublishMapTF')
SIM_TIME_CAMERA_NODES = ('PublishRGB', 'PublishDepth', 'PublishCameraInfo')


def sim_time_to_stamp(sim_time_s: float) -> tuple[int, int]:
    """시뮬레이션 시각[s] -> ROS stamp (sec, nanosec)."""
    total_ns = max(0, int(round(float(sim_time_s) * 1e9)))
    return total_ns // 1_000_000_000, total_ns % 1_000_000_000


def switch_ros_graph_to_sim_time(stage) -> None:
    """월드의 ROS 브리지 그래프를 시뮬레이션 시간 기준으로 바꾼다 (메모리에서만, USD 파일은 그대로).

    `/clock` 발행 노드를 추가하고, odom·TF 의 시각 입력을 시스템 시각에서 시뮬레이션 시각으로 옮기고,
    카메라 노드의 useSystemTime 을 끈다. timeline.play() 전에 불러야 한다.
    """
    import omni.graph.core as og

    if not stage.GetPrimAtPath(SIM_TIME_GRAPH).IsValid():
        raise RuntimeError(f'{SIM_TIME_GRAPH} 그래프가 월드에 없습니다')
    # 월드에 이미 있는 노드는 이름만으로는 찾지 못하므로 연결은 전부 절대 경로로 적는다.
    g = SIM_TIME_GRAPH
    keys = og.Controller.Keys
    og.Controller.edit(
        SIM_TIME_GRAPH,
        {
            keys.CREATE_NODES: [
                ('ReadSimTime', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
                ('PublishClock', 'isaacsim.ros2.bridge.ROS2PublishClock'),
            ],
            keys.SET_VALUES: [
                ('ReadSimTime.inputs:resetOnStop', False),
                ('PublishClock.inputs:topicName', 'clock'),
            ],
        },
    )
    og.Controller.edit(
        SIM_TIME_GRAPH,
        {
            keys.CONNECT: [
                (f'{g}/OnPlaybackTick.outputs:tick', f'{g}/PublishClock.inputs:execIn'),
                (f'{g}/ReadSimTime.outputs:simulationTime', f'{g}/PublishClock.inputs:timeStamp'),
            ],
        },
    )
    for name in SIM_TIME_STAMPED_NODES:
        node_path = f'{SIM_TIME_GRAPH}/{name}'
        if not stage.GetPrimAtPath(node_path).IsValid():
            continue
        og.Controller.edit(
            SIM_TIME_GRAPH,
            {
                keys.DISCONNECT: [(f'{g}/ReadSysTime.outputs:systemTime', f'{node_path}.inputs:timeStamp')],
                keys.CONNECT: [(f'{g}/ReadSimTime.outputs:simulationTime', f'{node_path}.inputs:timeStamp')],
            },
        )
    for name in SIM_TIME_CAMERA_NODES:
        prim = stage.GetPrimAtPath(f'{SIM_TIME_GRAPH}/{name}')
        if prim.IsValid() and prim.HasAttribute('inputs:useSystemTime'):
            prim.GetAttribute('inputs:useSystemTime').Set(False)


class FullCycleRosBridge:
    """`/sim/state` 발행 + `/cmd_vel` 감시(아웃리거 자동 전개/수납) + `/sim/exchange_cmd` 브리지."""

    def __init__(self, sim_time_fn=None) -> None:
        # sim_time_fn: 시뮬레이션 시각[s] 을 돌려주는 함수. None 이면 실제 시계로 시각을 찍는다.
        self._sim_time_fn = sim_time_fn
        self._ok = False
        self._last_state = None
        self._last_t = 0.0
        self._last_moving_t: Optional[float] = None
        self.exchange_requests: dict[str, bool] = {'front': False, 'back': False}
        self.front_goal: Optional[tuple[float, float, float]] = None
        self.overview_view: str = 'iso'
        self.last_place_cmd_t: float = 0.0
        self._cut_seq = 0
        try:
            import rclpy
            from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped, Twist
            from nav_msgs.msg import Odometry
            from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import Image, JointState
            from std_msgs.msg import Bool, Float64, String
            from tf2_msgs.msg import TFMessage
        except ImportError as exc:
            print(f'[run_full_cycle_sim] ROS 브리지 비활성 (rclpy 없음: {exc})')
            return
        if not rclpy.ok():
            rclpy.init()
        self._rclpy = rclpy
        self._Bool = Bool
        self._String = String
        self._Image = Image
        self._JointState = JointState
        self._Odometry = Odometry
        self._TFMessage = TFMessage
        self._TransformStamped = TransformStamped
        self._node = rclpy.create_node('isaac_full_cycle_bridge')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cam_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST)
        self._state_pub = self._node.create_publisher(String, '/sim/state', latched)
        self._exch_pub = self._node.create_publisher(String, '/sim/exchange_status', 10)
        self._db_exch_pub = self._node.create_publisher(String, '/db/exchange_event', 20)
        self._cut_pub = self._node.create_publisher(String, '/sim/cut_event', 10)
        self._cut_en_pub = self._node.create_publisher(Bool, '/sim/cut_feedback_enabled', latched)
        self._cut_en_pub.publish(Bool(data=True))
        self._holding_pub = self._node.create_publisher(Bool, '/sim/berry_holding', 10)
        self._last_hold_pub_t = 0.0
        self._last_hold_val: Optional[bool] = None
        self.gripper_target: Optional[float] = None
        self.cut_armed: bool = True  # /motion/cut_armed 미수신 시 단독 테스트 호환을 위해 기본 True
        self._cut_armed_seen: bool = False
        self.cut_fired_this_arm: bool = False
        self._joint_pub = self._node.create_publisher(JointState, '/joint_states', 10)
        self._tf_pub = self._node.create_publisher(TFMessage, '/tf', 10)
        self._loader_odom_pubs = {
            'front': self._node.create_publisher(Odometry, '/loader_front/odom', 10),
            'back': self._node.create_publisher(Odometry, '/loader_back/odom', 10),
        }
        self._overview_pub = self._node.create_publisher(Image, '/sim/overview/image_raw', cam_qos)
        self._ystation_top_pub = self._node.create_publisher(Image, '/sim/ystation_top/image_raw', cam_qos)
        self._node.create_subscription(Bool, '/motion/cut_armed', self._on_cut_armed, latched)
        self._node.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self._node.create_subscription(String, '/sim/exchange_cmd', self._on_exchange_cmd, 10)
        self._node.create_subscription(String, '/sim/overview_view', self._on_overview_view, 10)
        self._node.create_subscription(PoseStamped, '/loader/formation_goal', self._on_loader_goal, latched)
        self._node.create_subscription(PoseStamped, '/loader/front/formation_goal', self._on_loader_goal, latched)
        self._node.create_subscription(PointStamped, '/motion/place_target', self._on_place_target, 10)
        self._node.create_subscription(Float64, '/adapter/gripper_joint_target', self._on_gripper_target, 10)
        self._ok = True
        print('[run_full_cycle_sim] ROS 브리지 시작 (/sim/state, /sim/cut_event, /sim/overview/image_raw, /sim/ystation_top/image_raw, /joint_states, /tf, /loader/front/formation_goal, /cmd_vel->아웃리거, /sim/exchange_cmd)')

    def _on_place_target(self, _msg) -> None:
        self.last_place_cmd_t = behavior_now()

    def _on_gripper_target(self, msg) -> None:
        self.gripper_target = float(msg.data)

    def _on_overview_view(self, msg) -> None:
        v = str(msg.data or '').strip().lower()
        if v in ('iso', 'top', 'follow'):
            self.overview_view = v

    def _publish_rgb_image(self, pub, rgba_or_rgb, frame_id: str) -> None:
        if not self._ok or rgba_or_rgb is None or getattr(rgba_or_rgb, 'ndim', 0) != 3:
            return
        import numpy as np
        rgb = np.ascontiguousarray(rgba_or_rgb[:, :, :3], dtype=np.uint8)
        msg = self._Image()
        msg.header.stamp = self._stamp()
        msg.header.frame_id = frame_id
        msg.height = int(rgb.shape[0])
        msg.width = int(rgb.shape[1])
        msg.encoding = 'rgb8'
        msg.is_bigendian = 0
        msg.step = int(rgb.shape[1] * 3)
        msg.data = rgb.tobytes()
        pub.publish(msg)

    def publish_overview_image(self, img: np.ndarray) -> None:
        self._publish_rgb_image(self._overview_pub, img, 'overview_camera')

    def publish_ystation_top_image(self, img: np.ndarray) -> None:
        self._publish_rgb_image(self._ystation_top_pub, img, 'ystation_top_camera')

    def _on_cut_armed(self, msg) -> None:
        self._cut_armed_seen = True
        armed = bool(msg.data)
        if not armed:
            self.cut_fired_this_arm = False
        self.cut_armed = armed

    def _on_loader_goal(self, msg) -> None:
        p = msg.pose.position
        o = msg.pose.orientation
        yaw = math.atan2(2.0 * (o.w * o.z + o.x * o.y), 1.0 - 2.0 * (o.y * o.y + o.z * o.z))
        self.front_goal = (float(p.x), float(p.y), float(yaw))
        print(
            f'[run_full_cycle_sim] 전방(front) 적재 로봇 선행 목표 수신: '
            f'({p.x:.2f}, {p.y:.2f}, yaw={math.degrees(yaw):.0f}°)'
        )

    def publish_joint_states(self, dof_names, positions, velocities) -> None:
        if not self._ok or positions is None:
            return
        msg = self._JointState()
        msg.header.stamp = self._stamp()
        msg.name = list(dof_names)
        msg.position = [float(v) for v in positions.reshape(-1)]
        if velocities is not None:
            msg.velocity = [float(v) for v in velocities.reshape(-1)]
        self._joint_pub.publish(msg)

    def publish_camera_tf(self, rel_mat) -> None:
        if not self._ok:
            return
        t = rel_mat.ExtractTranslation()
        q = rel_mat.ExtractRotationQuat()
        im = q.GetImaginary()
        stamp = self._stamp()
        transforms = []
        for child_frame in ('camera_color_optical_frame', 'camera_depth_optical_frame'):
            tf = self._TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = 'm0609_base'
            tf.child_frame_id = child_frame
            tf.transform.translation.x = float(t[0])
            tf.transform.translation.y = float(t[1])
            tf.transform.translation.z = float(t[2])
            tf.transform.rotation.x = float(im[0])
            tf.transform.rotation.y = float(im[1])
            tf.transform.rotation.z = float(im[2])
            tf.transform.rotation.w = float(q.GetReal())
            transforms.append(tf)
        self._tf_pub.publish(self._TFMessage(transforms=transforms))

    def _on_cmd_vel(self, msg) -> None:
        if abs(msg.linear.x) > 0.01 or abs(msg.linear.y) > 0.01 or abs(msg.angular.z) > 0.01:
            self._last_moving_t = behavior_now()

    def _on_exchange_cmd(self, msg) -> None:
        raw = msg.data.strip().upper()
        if raw == 'START_EXCHANGE':
            self.exchange_requests['front'] = True
        elif raw.startswith('START_EXCHANGE:'):
            lid = raw.split(':', 1)[1].strip().lower()
            if lid in self.exchange_requests:
                self.exchange_requests[lid] = True

    @property
    def is_stationary(self) -> bool:
        if self._last_moving_t is None:
            return True
        return (behavior_now() - self._last_moving_t) >= OUTRIGGER_STOP_DELAY_S

    def publish_loader_odom(
        self, loader_id: str, x: float, y: float, yaw: float,
        lin_vel: float = 0.0, ang_vel: float = 0.0,
    ) -> None:
        if not self._ok:
            return
        pub = self._loader_odom_pubs.get(loader_id)
        if pub is None:
            return
        msg = self._Odometry()
        msg.header.stamp = self._stamp()
        msg.header.frame_id = 'map'
        msg.child_frame_id = f'loader_{loader_id}/base_link'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        half = 0.5 * float(yaw)
        msg.pose.pose.orientation.z = math.sin(half)
        msg.pose.pose.orientation.w = math.cos(half)
        msg.twist.twist.linear.x = float(lin_vel)
        msg.twist.twist.angular.z = float(ang_vel)
        pub.publish(msg)

    def publish_exchange_status(self, loader_id: str, status: str) -> None:
        if self._ok:
            self._exch_pub.publish(self._String(data=f'{loader_id}:{status}'))

    def publish_exchange_event(self, payload: dict) -> None:
        if self._ok:
            try:
                self._db_exch_pub.publish(self._String(data=json.dumps(payload, ensure_ascii=False)))
            except Exception:
                pass

    def publish_berry_holding(self, holding: bool) -> None:
        if not self._ok:
            return
        now = time.monotonic()
        if self._last_hold_val is not holding or (now - self._last_hold_pub_t) >= 0.08:
            self._holding_pub.publish(self._Bool(data=bool(holding)))
            self._last_hold_val = bool(holding)
            self._last_hold_pub_t = now

    def publish_cut_event(self, sim_time: float, finger_rad: float, detail: str) -> None:
        if not self._ok:
            return
        self._cut_seq += 1
        payload = json.dumps(
            {
                'seq': self._cut_seq,
                'sim_time': round(float(sim_time), 4),
                'finger_rad': round(float(finger_rad), 4),
                'detail': str(detail),
            },
            ensure_ascii=False,
        )
        self._cut_pub.publish(self._String(data=payload))

    def _stamp(self):
        if self._sim_time_fn is None:
            return self._node.get_clock().now().to_msg()
        from builtin_interfaces.msg import Time
        sec, nanosec = sim_time_to_stamp(self._sim_time_fn())
        return Time(sec=sec, nanosec=nanosec)

    def update(self, timeline) -> None:
        if not self._ok:
            return
        self._rclpy.spin_once(self._node, timeout_sec=0.0)
        state = 'playing' if timeline.is_playing() else ('stopped' if timeline.is_stopped() else 'paused')
        now = time.monotonic()
        if state != self._last_state or now - self._last_t >= 1.0:
            self._state_pub.publish(self._String(data=state))
            self._last_state, self._last_t = state, now

    def close(self) -> None:
        if self._ok:
            self._node.destroy_node()
            if self._rclpy.ok():
                self._rclpy.shutdown()


def main() -> None:
    args = parse_args()
    usd_path = Path(args.usd)
    if not usd_path.is_file() or usd_path.stat().st_size < 100:
        raise SystemExit(
            f'[run_full_cycle_sim] USD 파일이 없거나 비어 있습니다: {usd_path}\n'
            '먼저 아래 명령어로 통합 월드를 생성하세요:\n'
            '  ~/isaacsim/python.sh ros_ws/src/integration/integration_v4/tools/build_mir250_world.py'
        )
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless})

    import carb.settings
    import numpy as np
    import omni.timeline
    import omni.usd
    from isaacsim.core.prims import Articulation, SingleRigidPrim
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

    from integration_v4.loader_route_planner import (
        SLOT_SIGN,
        STATION_LOCK_RELEASE_LABELS,
        STATION_LOCK_WAIT_LABELS,
        apply_loader_traffic_control,
        build_loader_return_route,
        build_loader_to_station_route,
        direct_station_segment_from_inbound,
        follow_waypoint_cmd,
        make_station_wait_park_waypoint,
        nearest_aisle_y,
        pick_nearest_free_slot,
        slot_formation_pose,
        station_wait_bay_pose,
        traffic_priority,
    )
    from integration_v4.y_station_conveyor_driver import YStationConveyorDriver
    from integration_v4.zone_config import load_zone_plan
    from ros2_bridge_setup import enable_ros2_bridge_extension

    # Optional precision docking controller from isaac_ws/world/y_station/docking.py
    docking_mod = None
    _ys_dir = str((WORLD_DIR / 'y_station').resolve())
    if _ys_dir not in sys.path:
        sys.path.insert(0, _ys_dir)
    try:
        import docking as docking_mod  # noqa: E402
    except Exception as _dk_exc:
        print(f'[run_full_cycle_sim] 정밀 도킹 모듈 로드 생략({_dk_exc}) -> 일반 도킹 사용')

    if not args.full_rtx:
        s = carb.settings.get_settings()
        for key, val in (
            ('/rtx/reflections/enabled', False),
            ('/rtx/indirectDiffuse/enabled', False),
            ('/rtx/ambientOcclusion/enabled', False),
            ('/rtx/translucency/enabled', False),
            ('/rtx/directLighting/sampledLighting/enabled', False),
            ('/rtx/shadows/denoiser/enabled', False),
            ('/rtx/post/dlss/execMode', 0),
        ):
            s.set(key, val)
        print('[run_full_cycle_sim] 경량 RTX 렌더링 활성화 (반사/간접광/AO/그림자디노이저 OFF + DLSS Performance, --full-rtx로 해제)')

    enable_ros2_bridge_extension()
    for _ in range(args.warmup_updates):
        app.update()

    ctx = omni.usd.get_context()
    ctx.open_stage(args.usd)
    while ctx.get_stage_loading_status()[2] > 0 or ctx.get_stage() is None:
        app.update()
    for _ in range(10):
        app.update()
    stage = ctx.get_stage()

    # 누락된 variants/final_mix 참조 자동 복구 (인메모리, 원본 USD 무수정):
    # final_test_v3.usd가 참조하는 ../variants/final_mix/*_pNNN.usd가 로컬에 아직 없을 때
    # 이미 존재하는 isaac_ws/world/variants/final_{c90,c80,c70,c60,c50,c40}/<base>.usd로 자동 매핑한다.
    # (추후 isaac_ws/world/variants/final_mix 폴더가 추가되면 원본 파일을 그대로 사용)
    import re as _re
    _variants_root = (WORLD_DIR / 'variants').resolve()
    _fallback_stage_pool = tuple(
        d for d in (
            'final_c90', 'final_c80', 'final_c70', 'final_c90',
            'final_c60', 'final_c80', 'final_c50', 'final_c70',
            'final_c40', 'final_c90',
        )
        if (_variants_root / d).is_dir()
    )
    if _fallback_stage_pool:
        _repaired = 0
        _world_root = stage.GetPrimAtPath('/World')
        if _world_root and _world_root.IsValid():
            for _prim in Usd.PrimRange(_world_root):
                if not _prim.HasAuthoredReferences():
                    continue
                _new_refs = None
                for _spec in _prim.GetPrimStack():
                    _items = _spec.referenceList.GetAddedOrExplicitItems()
                    if not _items:
                        continue
                    _layer_dir = Path(_spec.layer.realPath).parent if _spec.layer.realPath else usd_path.parent
                    _patched = []
                    _changed = False
                    for _ref in _items:
                        _ap = _ref.assetPath or ''
                        if 'variants/' in _ap and _ap.endswith(('.usd', '.usda', '.usdc')):
                            _resolved = (_layer_dir / _ap).resolve()
                            if not _resolved.is_file():
                                _fn = Path(_ap).name
                                _m = _re.search(r'_p(\d+)\.(usd[ac]?)$', _fn)
                                _idx = int(_m.group(1)) if _m else _repaired
                                _base_fn = _re.sub(r'_p\d+\.(usd[ac]?)$', r'.\1', _fn)
                                _stage_dir = _fallback_stage_pool[_idx % len(_fallback_stage_pool)]
                                _cand = _variants_root / _stage_dir / _base_fn
                                if _cand.is_file():
                                    _patched.append(Sdf.Reference(str(_cand), _ref.primPath))
                                    _changed = True
                                    continue
                        _patched.append(_ref)
                    if _changed:
                        _new_refs = _patched
                        break
                if _new_refs is not None:
                    _prim.GetReferences().SetReferences(_new_refs)
                    _repaired += 1
        if _repaired:
            for _ in range(5):
                app.update()
            print(
                f'[run_full_cycle_sim] 누락된 variants/final_mix 참조 {_repaired}개를 '
                f'isaac_ws/world/variants/final_c40~c90 혼합 에셋으로 인메모리 자동 복구 완료'
            )

    # In-memory GPU optimizations (원본 USD 무수정):
    # 1) 16개 온실 LED RectLight의 그림자 연산만 끄고(조명 밝기는 그대로 유지, Sun 그림자만 유지)
    if not args.full_rtx:
        gl_prim = stage.GetPrimAtPath('/World/GreenhouseLights')
        n_led_off = 0
        if gl_prim and gl_prim.IsValid():
            for lp in Usd.PrimRange(gl_prim):
                if 'Light' in lp.GetTypeName():
                    UsdLux.ShadowAPI.Apply(lp).CreateShadowEnableAttr().Set(False)
                    n_led_off += 1
        if n_led_off:
            print(f'[run_full_cycle_sim] 온실 LED 그림자 OFF 적용 ({n_led_off}개 RectLight, 조명 밝기 유지)')

    # 1-1) 시각 기준: 기본은 시뮬레이션 시간 (/clock 발행). --wall-time 이면 월드에 저장된 대로 실제 시계.
    sim_time_fn = None
    if not args.wall_time:
        try:
            switch_ros_graph_to_sim_time(stage)
            from isaacsim.core.nodes.bindings import _isaacsim_core_nodes
            sim_time_fn = _isaacsim_core_nodes.acquire_interface().get_sim_time_monotonic
            sim_time_fn()
            global _behavior_clock
            _behavior_clock = sim_time_fn
        except Exception as exc:
            raise SystemExit(
                f'[run_full_cycle_sim] 시뮬레이션 시간으로 전환하지 못했습니다: {exc!r}\n'
                '--wall-time 을 붙이고 ROS 쪽을 use_sim_time:=false 로 띄우면 v3 방식으로 실행됩니다.'
            )
        print('[run_full_cycle_sim] 시각 기준: 시뮬레이션 시간 (/clock 발행). ROS 는 use_sim_time:=true')
    else:
        print('[run_full_cycle_sim] 시각 기준: 실제 시계 (--wall-time). ROS 는 use_sim_time:=false')

    # 2) D455 RGB/Depth ROS2 발행 주기 제한 (frameSkipCount: 매 프레임 60Hz 대신 약 10~12Hz 발행)
    if args.cam_frame_skip > 0:
        n_cam_skip = 0
        for cnode_path in ('/World/ROS2_Bridge/PublishRGB', '/World/ROS2_Bridge/PublishDepth'):
            cp = stage.GetPrimAtPath(cnode_path)
            if cp and cp.IsValid() and cp.HasAttribute('inputs:frameSkipCount'):
                cp.GetAttribute('inputs:frameSkipCount').Set(int(args.cam_frame_skip))
                n_cam_skip += 1
        if n_cam_skip:
            print(
                f'[run_full_cycle_sim] D455 카메라 발행 주기 최적화: '
                f'frameSkipCount={args.cam_frame_skip} ({n_cam_skip}개 노드, --cam-frame-skip 0으로 해제)'
            )

    # Match harvest_test/run_harvest_unit_test.py PhysicsScene (120Hz TGS + CCD + Stabilization)
    phys_scene_prim = stage.GetPrimAtPath('/World/physicsScene')
    if phys_scene_prim.IsValid():
        ps = PhysxSchema.PhysxSceneAPI.Apply(phys_scene_prim)
        ps.CreateSolverTypeAttr().Set('TGS')
        ps.CreateEnableCCDAttr().Set(True)
        ps.CreateEnableStabilizationAttr().Set(True)
        ps.CreateTimeStepsPerSecondAttr().Set(120)
        print('[run_full_cycle_sim] PhysicsScene 적용: 120Hz TGS + CCD + Stabilization (harvest_test 동일)')

    # Apply exact M0609 joint drive stiffness/damping from munhyok/harvest_test/run_harvest_unit_test.py
    arm_stiffness = {
        'joint_1': 1e5, 'joint_2': 1e5, 'joint_3': 8e4,
        'joint_4': 4e4, 'joint_5': 2e4, 'joint_6': 1e4,
    }
    arm_damping = {
        'joint_1': 3e3, 'joint_2': 3e3, 'joint_3': 2.5e3,
        'joint_4': 1.2e3, 'joint_5': 6e2, 'joint_6': 3e2,
    }
    tuned_joints = 0
    for jname, k_val in arm_stiffness.items():
        jp = stage.GetPrimAtPath(f'/World/M0609/joints/{jname}')
        if jp.IsValid():
            if jp.HasAttribute('drive:angular:physics:stiffness'):
                jp.GetAttribute('drive:angular:physics:stiffness').Set(k_val)
            if jp.HasAttribute('drive:angular:physics:damping'):
                jp.GetAttribute('drive:angular:physics:damping').Set(arm_damping[jname])
            tuned_joints += 1
    if tuned_joints:
        print(f'[run_full_cycle_sim] M0609 관절 드라이브 강성/감쇠 적용 (harvest_test 동일, {tuned_joints}개 관절)')

    # Locate MiR250 articulation prim path (initialized lazily AFTER timeline.play() starts physics)
    art_prim_path: Optional[str] = next(
        (c for c in ('/World/MiR250', '/World/NovaCarter/chassis_link') if stage.GetPrimAtPath(c).IsValid()),
        None,
    )
    outrigger_art = None
    art_dof_names: list[str] = []
    outrigger_indices: list[int] = []
    m0609_base_prim = stage.GetPrimAtPath('/World/M0609/base_link')
    if m0609_base_prim.IsValid() and not stage.GetPrimAtPath('/World/M0609/base_link/m0609_base').IsValid():
        UsdGeom.Xform.Define(stage, '/World/M0609/base_link/m0609_base')
    cam_color_path = '/World/M0609/angle_bracket/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color'
    cam_opt_path = f'{cam_color_path}/camera_color_optical_frame'
    cam_opt_prim = stage.GetPrimAtPath(cam_opt_path)
    if not cam_opt_prim.IsValid() and stage.GetPrimAtPath(cam_color_path).IsValid():
        opt_xf = UsdGeom.Xform.Define(stage, cam_opt_path)
        opt_p = opt_xf.GetPrim()
        opt_p.CreateAttribute('xformOp:orient', Sdf.ValueTypeNames.Quatd, custom=False).Set(
            Gf.Quatd(0.0, 1.0, 0.0, 0.0)
        )
        opt_p.CreateAttribute('xformOpOrder', Sdf.ValueTypeNames.TokenArray, custom=False).Set(['xformOp:orient'])
        cam_opt_prim = opt_p
        print(f'[run_full_cycle_sim] 광학 프레임 자동 생성: {cam_opt_path}')

    # 영상 촬영용 커스텀 카메라 3대 자동 배치 (Viewport 상단 Perspective ▾ -> Cameras 에서 즉시 전환 가능)
    def _lookat_quat_wxyz(eye, target, up_hint):
        e = np.asarray(eye, dtype=np.float64)
        t_v = np.asarray(target, dtype=np.float64)
        u = np.asarray(up_hint, dtype=np.float64)
        fwd = t_v - e
        fwd /= max(1e-9, float(np.linalg.norm(fwd)))
        z_cam = -fwd  # USD 카메라는 로컬 -Z 방향을 바라봄
        x_cam = np.cross(fwd, u)
        x_cam /= max(1e-9, float(np.linalg.norm(x_cam)))
        y_cam = np.cross(z_cam, x_cam)
        R = np.column_stack([x_cam, y_cam, z_cam])
        tr = float(R[0, 0] + R[1, 1] + R[2, 2])
        if tr > 0.0:
            s = 2.0 * math.sqrt(tr + 1.0)
            qw = 0.25 * s
            qx = (R[2, 1] - R[1, 2]) / s
            qy = (R[0, 2] - R[2, 0]) / s
            qz = (R[1, 0] - R[0, 1]) / s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            qw = (R[2, 1] - R[1, 2]) / s
            qx = 0.25 * s
            qy = (R[0, 1] + R[1, 0]) / s
            qz = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            qw = (R[0, 2] - R[2, 0]) / s
            qx = (R[0, 1] + R[1, 0]) / s
            qy = 0.25 * s
            qz = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            qw = (R[1, 0] - R[0, 1]) / s
            qx = (R[0, 2] + R[2, 0]) / s
            qy = (R[1, 2] + R[2, 1]) / s
            qz = 0.25 * s
        return float(qw), float(qx), float(qy), float(qz)

    def _add_filming_camera(
        parent_path: str,
        cam_name: str,
        eye: tuple[float, float, float],
        target: tuple[float, float, float],
        up_hint: tuple[float, float, float],
        focal_mm: float = 20.0,
        near_clip: float = 0.05,
        far_clip: float = 100.0,
    ) -> Optional[str]:
        if not stage.GetPrimAtPath(parent_path).IsValid():
            return None
        cam_path = f'{parent_path}/{cam_name}'
        cam = UsdGeom.Camera.Define(stage, cam_path)
        cam.CreateFocalLengthAttr(float(focal_mm))
        cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateClippingRangeAttr(Gf.Vec2f(float(near_clip), float(far_clip)))
        p = cam.GetPrim()
        qw, qx, qy, qz = _lookat_quat_wxyz(eye, target, up_hint)
        p.CreateAttribute('xformOp:translate', Sdf.ValueTypeNames.Double3, custom=False).Set(
            Gf.Vec3d(float(eye[0]), float(eye[1]), float(eye[2]))
        )
        p.CreateAttribute('xformOp:orient', Sdf.ValueTypeNames.Quatd, custom=False).Set(
            Gf.Quatd(qw, Gf.Vec3d(qx, qy, qz))
        )
        p.CreateAttribute('xformOpOrder', Sdf.ValueTypeNames.TokenArray, custom=False).Set(
            ['xformOp:translate', 'xformOp:orient']
        )
        return cam_path

    j6_parent = (
        '/World/M0609/link_6'
        if stage.GetPrimAtPath('/World/M0609/link_6').IsValid()
        else '/World/M0609/angle_bracket'
    )
    filming_cams = [
        _add_filming_camera(
            '/World/M0609/base_link', 'Cam_Chase_Left',
            eye=(-1.65, 1.55, 1.08), target=(0.30, 0.10, 0.25), up_hint=(0.0, 0.0, 1.0),
            focal_mm=20.0, near_clip=0.05,
        ),
        _add_filming_camera(
            '/World/M0609/base_link', 'Cam_Chase_Right',
            eye=(-1.65, -1.55, 1.08), target=(0.30, -0.10, 0.25), up_hint=(0.0, 0.0, 1.0),
            focal_mm=20.0, near_clip=0.05,
        ),
        _add_filming_camera(
            '/World/M0609/base_link', 'Cam_Low_Left',
            eye=(-0.52, -0.44, -0.18), target=(0.10, 0.54, 0.30), up_hint=(0.0, 0.0, 1.0),
            focal_mm=18.0, near_clip=0.05,
        ),
        _add_filming_camera(
            '/World/M0609/base_link', 'Cam_Low_Right',
            eye=(-0.52, 0.44, -0.18), target=(0.10, -0.54, 0.30), up_hint=(0.0, 0.0, 1.0),
            focal_mm=18.0, near_clip=0.05,
        ),
        _add_filming_camera(
            '/World/M0609/base_link', 'Cam_Hero_Front',
            eye=(1.55, -0.48, 0.05), target=(0.35, 0.12, 0.24), up_hint=(0.0, 0.0, 1.0),
            focal_mm=18.0, near_clip=0.05,
        ),
        _add_filming_camera(
            '/World/M0609/base_link', 'Cam_EyeLevel_Left',
            eye=(-0.30, -0.48, 0.24), target=(0.05, 0.56, 0.30), up_hint=(0.0, 0.0, 1.0),
            focal_mm=24.0, near_clip=0.05,
        ),
        _add_filming_camera(
            '/World/M0609/base_link', 'Cam_EyeLevel_Right',
            eye=(-0.30, 0.48, 0.24), target=(0.05, -0.56, 0.30), up_hint=(0.0, 0.0, 1.0),
            focal_mm=24.0, near_clip=0.05,
        ),
        _add_filming_camera(
            j6_parent, 'Cam_Gripper_Diag',
            eye=(0.19, 0.11, 0.07), target=(0.0, -0.015, 0.255), up_hint=(0.0, 1.0, 0.0),
            focal_mm=22.0, near_clip=0.02, far_clip=50.0,
        ),
    ]
    created_cams = [c for c in filming_cams if c]
    if created_cams:
        print(f'[run_full_cycle_sim] 영상 촬영용 커스텀 카메라 {len(created_cams)}대 배치 완료: {created_cams}')

    # 웹 HMI 스트리밍용 카메라 2대: 하우스 전경(/World/OverviewCamera) + Y-컨베이어 탑뷰(/World/YStationTopCamera)
    ov_cam_path = _add_filming_camera(
        '/World', 'OverviewCamera',
        eye=(-3.2, -5.2, 4.6), target=(2.3, 0.2, 0.5), up_hint=(0.0, 0.0, 1.0),
        focal_mm=16.0, near_clip=0.1, far_clip=120.0,
    )
    ys_top_cam_path = _add_filming_camera(
        '/World', 'YStationTopCamera',
        eye=(-4.5, 0.29, 5.2), target=(-4.5, 0.29, 0.4), up_hint=(0.0, 1.0, 0.0),
        focal_mm=16.0, near_clip=0.1, far_clip=120.0,
    )
    ov_ann = None
    ys_top_ann = None
    last_ov_view = 'iso'
    last_hmi_cam_t = 0.0
    hmi_cam_pub_logged = {'ov': False, 'ys': False}
    hmi_cam_err_logged = False
    ov_cam_prim = stage.GetPrimAtPath(ov_cam_path) if ov_cam_path else None
    try:
        import omni.replicator.core as rep
        if ov_cam_path:
            ov_rp = rep.create.render_product(ov_cam_path, (854, 480))
            ov_ann = rep.AnnotatorRegistry.get_annotator('rgb')
            ov_ann.attach([ov_rp])
        if ys_top_cam_path:
            ys_rp = rep.create.render_product(ys_top_cam_path, (854, 480))
            ys_top_ann = rep.AnnotatorRegistry.get_annotator('rgb')
            ys_top_ann.attach([ys_rp])
        print('[run_full_cycle_sim] HMI 카메라 스트림 2대 활성화: /sim/overview/image_raw, /sim/ystation_top/image_raw')
    except Exception as exc:
        print(f'[run_full_cycle_sim] Replicator HMI 카메라 비활성: {exc}')
        ov_ann = None
        ys_top_ann = None

    xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())

    def _discover_stage_yinfo() -> Optional[dict]:
        """_info.json 없는 통합 USD(예: isaac_ws/world/integration/final_test.usd)에서 Y-스테이션·듀얼 로더·상자를 자동 탐색한다."""
        ys_prim = stage.GetPrimAtPath('/World/YStation')
        if not ys_prim or not ys_prim.IsValid():
            return None
        import mir_deck_conveyor as _md  # noqa: E402
        from y_station_layout import YStationConfig, YStationLayout  # noqa: E402

        xform_cache.Clear()
        ym = xform_cache.GetLocalToWorldTransform(ys_prim)
        yt = ym.ExtractTranslation()
        yyaw_deg = math.degrees(math.atan2(float(ym[0][1]), float(ym[0][0])))
        dock_pos = [float(yt[0]), float(yt[1]), float(yt[2])]
        base_docked = [float(v) for v in _md.base_pose_docked(dock_pos, yyaw_deg)]

        lay = YStationLayout(YStationConfig())

        def _slats_of(slats_scope_path: str) -> list[str]:
            sp = stage.GetPrimAtPath(slats_scope_path)
            if not sp or not sp.IsValid():
                return []
            return sorted(str(c.GetPath()) for c in sp.GetChildren())

        belts: dict = {}
        for bname in ('stem', 'a_out', 'b_feed', 'b_store', 'pivot'):
            bp = f'/World/YStation/Belts/{bname}'
            if not stage.GetPrimAtPath(bp).IsValid():
                continue
            b_len = float(lay.belts[bname].length) if bname in lay.belts else 0.6
            entry = {
                'prim': bp,
                'kind': 'pivot' if bname == 'pivot' else 'belt',
                'slats': _slats_of(f'/World/YStation/Visual/{bname}/Slats'),
                'slat_span': max(0.5, round(b_len - 0.1, 2)),
            }
            if bname == 'pivot':
                entry['visual'] = '/World/YStation/Visual/pivot'
                entry['rate_deg_s'] = float(lay.cfg.pivot_rate_deg_s)
            belts[bname] = entry

        crates_map: dict[str, str] = {}
        crates_prim = stage.GetPrimAtPath('/World/Crates')
        if crates_prim and crates_prim.IsValid():
            for cp in crates_prim.GetChildren():
                crates_map[cp.GetName()] = str(cp.GetPath())

        def _inspect_loader(root_path: str, role: str) -> Optional[dict]:
            if not stage.GetPrimAtPath(f'{root_path}/MiR250').IsValid():
                return None
            bl_path = f'{root_path}/MiR250/base_link'
            deck_path = f'{root_path}/Belts/deck'
            lock_path = f'{root_path}/Lock'
            crate_prim_path = ''
            crate_id = ''
            lp = stage.GetPrimAtPath(lock_path)
            if lp and lp.IsValid():
                rel = lp.GetRelationship('physics:body1')
                tgts = rel.GetTargets() if rel else []
                if tgts:
                    crate_prim_path = str(tgts[0])
                    crate_id = crate_prim_path.rsplit('/', 1)[-1]
            xform_cache.Clear()
            bl_prim = stage.GetPrimAtPath(bl_path)
            if bl_prim and bl_prim.IsValid():
                bm = xform_cache.GetLocalToWorldTransform(bl_prim)
                bt = bm.ExtractTranslation()
                byaw = math.atan2(float(bm[0][1]), float(bm[0][0]))
                src_pose = [float(bt[0]), float(bt[1]), float(byaw)]
            else:
                src_pose = list(base_docked)
            return {
                'role': role,
                'root': root_path,
                'mir_prim': f'{root_path}/MiR250',
                'base_link': bl_path,
                'lock': lock_path,
                'crate_id': crate_id,
                'crate_prim': crate_prim_path,
                'base_docked': list(base_docked),
                'src_base_pose': src_pose,
                'deck': {
                    'prim': deck_path,
                    'kind': 'belt',
                    'slats': _slats_of(f'{deck_path}/Visual/Slats'),
                    'slat_span': 0.8,
                    'sv_sign': float(_md.DECK_SV_SIGN),
                },
            }

        # final_test.usd: /World/Robot_Harvest (빈 상자 장착) -> front, /World/Robot -> back
        # longbed_mir250_integration.usda: /World/Robot -> front, /World/Robot_back -> back
        loaders_info: dict[str, dict] = {}
        if stage.GetPrimAtPath('/World/Robot_Harvest/MiR250').IsValid():
            f_info = _inspect_loader('/World/Robot_Harvest', 'front')
            b_info = _inspect_loader('/World/Robot', 'back')
            if f_info:
                loaders_info['front'] = f_info
            if b_info:
                loaders_info['back'] = b_info
        else:
            f_info = _inspect_loader('/World/Robot', 'front')
            b_info = _inspect_loader('/World/Robot_back', 'back')
            if f_info:
                loaders_info['front'] = f_info
            if b_info:
                loaders_info['back'] = b_info

        if 'front' in loaders_info:
            belts['deck'] = loaders_info['front']['deck']

        locked_cids = {v['crate_id'] for v in loaders_info.values() if v.get('crate_id')}
        # Branch B 빈 상자 큐: 로더에 잠긴 상자를 제외한 empty_* 상자를 피벗 거리순으로 정렬
        piv_p = stage.GetPrimAtPath('/World/YStation/Belts/pivot')
        piv_t = xform_cache.GetLocalToWorldTransform(piv_p).ExtractTranslation() if piv_p.IsValid() else yt
        b_cands = []
        for cid, cpath in crates_map.items():
            if cid in locked_cids or not cid.startswith('empty'):
                continue
            ct = xform_cache.GetLocalToWorldTransform(stage.GetPrimAtPath(cpath)).ExtractTranslation()
            b_cands.append((math.hypot(float(ct[0] - piv_t[0]), float(ct[1] - piv_t[1])), cid))
        b_cands.sort()
        b_queue = [cid for _, cid in b_cands]

        front_robot = loaders_info.get('front') or next(iter(loaders_info.values()), {})
        return {
            'station': {
                'root': '/World/YStation',
                'dock_pos': dock_pos,
                'dock_yaw_deg': yyaw_deg,
                'belts': belts,
            },
            'robot': front_robot,
            'loaders': loaders_info,
            'crates': crates_map,
            'b_queue': b_queue,
            'full_on_robot': front_robot.get('crate_id', 'full_0'),
            'layout': {'config': {}},
        }

    # Place dual loader robots (front: +0.98 m ahead, back: -0.98 m behind) in same-heading formation
    info_path = usd_path.with_name(usd_path.stem + '_info.json')
    yinfo_loaded: Optional[dict] = None
    loader_specs: dict[str, dict] = {}
    dock_xy = (-4.5, 1.6955)
    dock_yaw_rad = math.radians(-90.0)
    if info_path.is_file():
        try:
            yinfo_loaded = json.loads(info_path.read_text(encoding='utf-8'))
        except Exception as exc:
            print(f'[run_full_cycle_sim] _info.json 읽기 실패 ({exc}) -> 스테이지 자동 탐색 시도')
    if yinfo_loaded is None:
        try:
            yinfo_loaded = _discover_stage_yinfo()
            if yinfo_loaded is not None:
                print(
                    f'[run_full_cycle_sim] USD 스테이지 자동 탐색 완료: '
                    f'YStation dock={tuple(round(v, 2) for v in yinfo_loaded["station"]["dock_pos"])} '
                    f'yaw={yinfo_loaded["station"]["dock_yaw_deg"]:.0f}°, '
                    f'loaders={list(yinfo_loaded["loaders"].keys())}, b_queue={yinfo_loaded["b_queue"]}'
                )
        except Exception as exc:
            print(f'[run_full_cycle_sim] Y-스테이션 자동 탐색 건너뜀: {exc}')

    if yinfo_loaded is not None:
        try:
            yinfo = yinfo_loaded
            _bd = yinfo.get('robot', {}).get('base_docked')
            if _bd and len(_bd) >= 3:
                dock_xy = (float(_bd[0]), float(_bd[1]))
                dock_yaw_rad = float(_bd[2])
            else:
                _dp = yinfo.get('station', {}).get('dock_pos')
                if _dp and len(_dp) >= 2:
                    dock_xy = (float(_dp[0]), float(_dp[1]))
                dock_yaw_rad = math.radians(float(yinfo.get('station', {}).get('dock_yaw_deg', -90.0)))

            raw_loaders = yinfo.get('loaders')
            if not raw_loaders and 'robot' in yinfo:
                raw_loaders = {
                    'front': {
                        'role': 'front',
                        **yinfo['robot'],
                        'crate_prim': yinfo.get('crates', {}).get(yinfo.get('full_on_robot', 'full_0'), ''),
                    }
                }
            for lid, sign in (('front', +1.0), ('back', -1.0)):
                linfo = (raw_loaders or {}).get(lid)
                if not linfo:
                    continue
                lroot = linfo.get('root', '/World/Robot' if lid == 'front' else '/World/Robot_back')
                if not stage.GetPrimAtPath(lroot).IsValid():
                    continue
                loader_specs[lid] = {
                    'id': lid,
                    'sign': sign,
                    'root': lroot,
                    'mir_prim': linfo.get('mir_prim', f'{lroot}/MiR250'),
                    'base_link': linfo.get('base_link', f'{lroot}/MiR250/base_link'),
                    'crate_prim': linfo.get('crate_prim', ''),
                    'src_base_pose': linfo.get('src_base_pose', linfo.get('base_docked', [dock_xy[0], dock_xy[1], dock_yaw_rad])),
                }

            # Ensure both loader crates start visually EMPTY (if full_0 uses pre-filled model, swap in-memory to empty box)
            empty_box_usd = (WORLD_DIR / 'box' / 'harvest_box_empty.usd').resolve()
            if empty_box_usd.is_file():
                for lid, spec in loader_specs.items():
                    cpath = spec.get('crate_prim', '')
                    if not cpath:
                        continue
                    cprim = stage.GetPrimAtPath(cpath)
                    mprim = stage.GetPrimAtPath(f'{cpath}/Model')
                    if cprim.IsValid() and mprim.IsValid() and cpath.endswith('/full_0'):
                        mprim.GetReferences().SetReferences([Sdf.Reference(str(empty_box_usd))])
                        if cprim.HasAttribute('physics:mass'):
                            cprim.GetAttribute('physics:mass').Set(0.9)
                        for sub in Usd.PrimRange(mprim):
                            if sub.HasAPI(UsdPhysics.CollisionAPI):
                                UsdPhysics.CollisionAPI(sub).CreateCollisionEnabledAttr(False)
                        print(f'[run_full_cycle_sim] [{lid}] 초기 상자({cpath}) 빈 초록 상자로 인메모리 전환')

            if art_prim_path is not None and loader_specs:
                xform_cache.Clear()
                hm = xform_cache.GetLocalToWorldTransform(stage.GetPrimAtPath(art_prim_path))
                ht = hm.ExtractTranslation()
                hyaw = math.atan2(float(hm[0][1]), float(hm[0][0]))
                for lid, spec in loader_specs.items():
                    center_dist = spec['sign'] * LOADER_CENTER_DIST_M
                    lx = float(ht[0]) + center_dist * math.cos(hyaw)
                    ly = float(ht[1]) + center_dist * math.sin(hyaw)
                    lyaw_rad = hyaw
                    bx, by, byaw = spec['src_base_pose']
                    d_rad = lyaw_rad - float(byaw)
                    cd, sd = math.cos(d_rad), math.sin(d_rad)
                    for ppath in (spec['root'], spec['crate_prim']):
                        if not ppath:
                            continue
                        p = stage.GetPrimAtPath(ppath)
                        if not p.IsValid():
                            continue
                        t_old = p.GetAttribute('xformOp:translate').Get()
                        rx, ry = float(t_old[0]) - float(bx), float(t_old[1]) - float(by)
                        nx = lx + cd * rx - sd * ry
                        ny = ly + sd * rx + cd * ry
                        p.GetAttribute('xformOp:translate').Set(Gf.Vec3d(nx, ny, float(t_old[2])))
                        rz = p.GetAttribute('xformOp:rotateZ').Get()
                        if rz is not None:
                            p.GetAttribute('xformOp:rotateZ').Set(float(rz) + math.degrees(d_rad))
                    pos_label = '앞(+X)' if lid == 'front' else '뒤(-X)'
                    print(
                        f'[run_full_cycle_sim] 적재 로봇 [{lid}]({spec["root"]}) 배치 완료: '
                        f'({lx:.2f}, {ly:.2f}), yaw={math.degrees(lyaw_rad):.1f}deg (수확 로봇 {pos_label} 18 cm 편대)'
                    )
        except Exception as exc:
            print(f'[run_full_cycle_sim] 적재 로봇 배치 건너뜀: {exc}')

    plan = load_zone_plan(args.zones)
    by_id = {z.zone_id: z for z in plan.zones}
    cut_ids = list(by_id) if args.cut_zones == ['all'] else args.cut_zones
    missing = [z for z in cut_ids if z not in by_id]
    if missing:
        raise SystemExit(f'구역 없음: {missing} (가능: {list(by_id)} 또는 all)')
    plants = run_cut_sim.find_cut_plants(stage, [by_id[z] for z in cut_ids], args.reach)
    cutters = run_cut_sim.setup_cutters(stage, [r for r, _ in plants], args.cut_angle, args.stem_flexibility)
    # CRITICAL (matching harvest_test/run_harvest_unit_test.py L314-322 & isaac_y_station_demo.py L208-213):
    # Filter rigid blade-vs-strawberry collision so steel blades cut cleanly via dynamic_split
    # without kicking/catapulting the stem out of the sponge pads!
    if plants:
        cg_blades = UsdPhysics.CollisionGroup.Define(stage, '/World/CollisionGroups/Blades')
        cg_blades.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets([
            Sdf.Path('/World/M0609/left_triangle_blade'),
            Sdf.Path('/World/M0609/right_triangle_blade'),
        ])
        cg_plants = UsdPhysics.CollisionGroup.Define(stage, '/World/CollisionGroups/StrawberryPlants')
        cg_plants.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets(
            [Sdf.Path(r) for r, _ in plants]
        )
        cg_blades.CreateFilteredGroupsRel().SetTargets([Sdf.Path('/World/CollisionGroups/StrawberryPlants')])
        print(f'[run_full_cycle_sim] 칼날<->딸기 충돌 필터 적용 완료 ({len(plants)}개 식물, 튕김 원천 차단)')
    hold = not args.fruit_gravity_before_cut
    released = set()
    if hold:
        for c in cutters:
            run_cut_sim.set_fruit_gravity(stage, c, c._slots.keys(), enabled=False)
    print(f'[run_full_cycle_sim] 구역 {cut_ids}: 식물 {len(plants)}개, 딸기 {sum(len(c._slots) for c in cutters)}개')

    # Cache pure-visual plant subtrees (never hide prims with RigidBody/CollisionAPI -> avoids PhysX SimulationView invalidation!)
    xform_cache.Clear()
    cutter_root_set = {r for r, _ in plants}
    plant_visuals: list[tuple[object, float, float, str]] = []
    farm_prim = stage.GetPrimAtPath('/World/Farm')
    if farm_prim and farm_prim.IsValid():
        for row in farm_prim.GetChildren():
            pv2 = row.GetChild('PlantsV2')
            if not pv2 or not pv2.IsValid():
                continue
            for pl in pv2.GetChildren():
                sb = pl.GetChild('Strawberry')
                if not (sb and sb.IsValid()):
                    continue
                sb_path = str(sb.GetPath())
                # If this plant has PhysX rigid bodies (cutter attached), only toggle its physics-free Leaves/Crown visual child
                pt = xform_cache.GetLocalToWorldTransform(sb).ExtractTranslation()
                if sb_path in cutter_root_set:
                    vis_child = stage.GetPrimAtPath(f'{sb_path}/Plant/Leaves')
                    if vis_child and vis_child.IsValid():
                        plant_visuals.append((vis_child, float(pt[0]), float(pt[1]), str(vis_child.GetPath())))
                else:
                    plant_visuals.append((sb, float(pt[0]), float(pt[1]), sb_path))

    cutter_xy: list[tuple[object, float, float]] = []
    for c in cutters:
        cp = stage.GetPrimAtPath(c.plant_root)
        if cp and cp.IsValid():
            pt = xform_cache.GetLocalToWorldTransform(cp).ExtractTranslation()
            cutter_xy.append((c, float(pt[0]), float(pt[1])))
        else:
            cutter_xy.append((c, 0.0, 0.0))

    vis_state: dict[str, bool] = {}
    last_cull_t = 0.0
    arm_xy = (0.0, 0.0)
    if args.render_radius > 0 or args.phys_radius > 0:
        print(
            f'[run_full_cycle_sim] 로봇팔 반경 버블 최적화 ON: '
            f'렌더링 반경={args.render_radius:.1f}m ({len(plant_visuals)}개 식물 대상), '
            f'물리/절단 반경={args.phys_radius:.1f}m'
        )

    bridge = None if args.no_sim_state else FullCycleRosBridge(sim_time_fn)
    timeline = omni.timeline.get_timeline_interface()
    outrigger_deployed: Optional[bool] = None
    harvester_chassis_rb = None
    harvester_chassis_path: Optional[str] = next(
        (
            p for p in (
                '/World/MiR250/base_link',
                '/World/MiR250/chassis_link',
                '/World/MiR250/base_footprint',
                '/World/NovaCarter/chassis_link',
            )
            if stage.GetPrimAtPath(p).IsValid()
        ),
        None,
    )
    if not loader_specs:
        # Fallback if _info.json was missing
        for lid, root_p, sign in (('front', '/World/Robot', +1.0), ('back', '/World/Robot_back', -1.0)):
            if stage.GetPrimAtPath(f'{root_p}/MiR250').IsValid():
                loader_specs[lid] = {
                    'id': lid,
                    'sign': sign,
                    'root': root_p,
                    'mir_prim': f'{root_p}/MiR250',
                    'base_link': f'{root_p}/MiR250/base_link',
                }

    loader_top_cams = []
    for lid, tag in (('front', 'A'), ('back', 'B')):
        spec = loader_specs.get(lid)
        if not spec:
            continue
        cam_p = _add_filming_camera(
            spec['base_link'], f'Cam_Loader_{tag}_Top',
            eye=(0.0, 0.0, 2.80), target=(0.0, 0.0, 0.45), up_hint=(1.0, 0.0, 0.0),
            focal_mm=18.0, near_clip=0.05,
        )
        if cam_p:
            loader_top_cams.append(cam_p)
    if loader_top_cams:
        print(f'[run_full_cycle_sim] 적재로봇 탑뷰 카메라 {len(loader_top_cams)}대 배치 완료: {loader_top_cams}')

    # Y-스테이션 노란 대기 주차 구역(비충돌 시각 바닥 마킹):
    # 앞 적재 로봇이 상자를 교체하는 동안 뒤 적재 로봇이 정위치 주차 후 교대 출발하는 전용 베이
    try:
        wy_x, wy_y, wy_yaw = station_wait_bay_pose((dock_xy[0], dock_xy[1], dock_yaw_rad))
        wz_root = '/World/StationWaitZone'
        if stage.GetPrimAtPath(wz_root).IsValid():
            stage.RemovePrim(wz_root)
        wz_xf = UsdGeom.Xform.Define(stage, wz_root)
        wz_xf.AddTranslateOp().Set(Gf.Vec3d(wy_x, wy_y, 0.0))
        wz_xf.AddRotateZOp().Set(math.degrees(wy_yaw))

        def _make_zone_mat(mat_path: str, rgb: tuple[float, float, float], rough: float = 0.55):
            mat = UsdShade.Material.Define(stage, mat_path)
            sh = UsdShade.Shader.Define(stage, f'{mat_path}/Surface')
            sh.CreateIdAttr('UsdPreviewSurface')
            sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
            sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(float(rough))
            sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(0.0)
            mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput('surface', Sdf.ValueTypeNames.Token))
            return mat

        mat_yellow = _make_zone_mat(f'{wz_root}/Materials/YellowFloor', (0.98, 0.80, 0.06), 0.52)
        mat_yellow_in = _make_zone_mat(f'{wz_root}/Materials/YellowInner', (0.98, 0.86, 0.14), 0.58)
        mat_dark = _make_zone_mat(f'{wz_root}/Materials/DarkStripe', (0.14, 0.14, 0.14), 0.65)

        def _add_zone_strip(name: str, center, size, mat, rgb, yaw_deg: float = 0.0) -> None:
            cube = UsdGeom.Cube.Define(stage, f'{wz_root}/{name}')
            cube.CreateSizeAttr(1.0)
            cube.AddTranslateOp().Set(Gf.Vec3d(*map(float, center)))
            if abs(yaw_deg) > 1e-6:
                cube.AddRotateZOp().Set(float(yaw_deg))
            cube.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
            UsdShade.MaterialBindingAPI.Apply(cube.GetPrim()).Bind(mat)
            UsdGeom.Gprim(cube.GetPrim()).CreateDisplayColorAttr([Gf.Vec3f(*rgb)])

        # 외곽 노란 프레임 -> 어두운 테두리 -> 안쪽 노란 주차면 -> 전방(+X 로컬=스테이션 방향) 화살표 쉐브론
        _add_zone_strip('OuterYellow', (0.0, 0.0, 0.0020), (1.30, 0.98, 0.004), mat_yellow, (0.98, 0.80, 0.06))
        _add_zone_strip('BorderFrame', (0.0, 0.0, 0.0030), (1.16, 0.84, 0.004), mat_dark, (0.14, 0.14, 0.14))
        _add_zone_strip('InnerYellow', (0.0, 0.0, 0.0040), (1.06, 0.74, 0.004), mat_yellow_in, (0.98, 0.86, 0.14))
        _add_zone_strip('ArrowLeft', (0.34, 0.085, 0.0050), (0.24, 0.055, 0.004), mat_dark, (0.14, 0.14, 0.14), yaw_deg=-38.0)
        _add_zone_strip('ArrowRight', (0.34, -0.085, 0.0050), (0.24, 0.055, 0.004), mat_dark, (0.14, 0.14, 0.14), yaw_deg=+38.0)
        print(
            f'[run_full_cycle_sim] Y-스테이션 노란 대기 주차 구역 배치 완료: '
            f'{wz_root} @ ({wy_x:.2f}, {wy_y:.2f}), yaw={math.degrees(wy_yaw):.0f}° (1.30x0.98m, 비충돌)'
        )
    except Exception as _wz_exc:
        print(f'[run_full_cycle_sim] 노란 대기 주차 구역 생성 건너뜀: {_wz_exc}')

    loaders: dict[str, dict] = {
        lid: {
            'id': lid,
            'sign': float(spec['sign']),
            'mir_prim': spec['mir_prim'],
            'base_link': spec['base_link'],
            'art': None,
            'wheel_indices': [],
            'chassis_rb': None,
            'mode': 'FORMATION',   # FORMATION | TO_STATION | DOCKING | EXCHANGING | RETURNING
            'route': [],
            'wp_idx': 0,
            'rel_offset': None,
            'rel_yaw': None,
            'exch_timer': None,
            'exch_phys_active': False,
            'dock_ctrl': None,
            'hold_wheel_pos': None,
            'wp_settle_t': 0.0,
            'prev_v': 0.0,
            'prev_w': 0.0,
            'last_log_t': 0.0,
            'last_traffic_action': 'GO',
            'traffic_stall_t': 0.0,
            'backup_rescue_t': 0.0,
            'waiting_for_dock': False,
            'assigned_slot': lid,      # 현재 점유·복귀 중인 논리 편대 슬롯 ('front' | 'back' | None)
            'departed_slot': lid,      # 마지막으로 출발한 논리 슬롯
            'mission_start_t': None,
            'mission_old_crate': None,
            'mission_exit_dir': 1 if lid == 'front' else -1,
            'realign_active': False,
            'realign_until_t': 0.0,
            'realign_cooldown_t': 0.0,
            'pending_done_slot': None,
            'pending_done_since_t': 0.0,
            'last_dock_err': None,
            'last_db_state': None,
            'last_odom_pub_t': 0.0,
            'last_nav_log_t': 0.0,
        }
        for lid, spec in loader_specs.items()
    }
    slot_owner: dict[str, Optional[str]] = {lid: lid for lid in loaders}
    cut_fruit_rbs: dict[str, object] = {}

    def _clear_recycled_crate_fruits(recycled_id: str, cx: float, cy: float, cz: float) -> None:
        from pxr import PhysxSchema
        xform_cache.Clear()
        cleared = 0
        for fpath, frb in list(cut_fruit_rbs.items()):
            fpos = None
            if frb is not None:
                try:
                    fp_v, _ = frb.get_world_pose()
                    fpos = (float(fp_v[0]), float(fp_v[1]), float(fp_v[2]))
                except Exception:
                    frb = None
            fprim = stage.GetPrimAtPath(fpath)
            if fpos is None and fprim.IsValid():
                ft_v = xform_cache.GetLocalToWorldTransform(fprim).ExtractTranslation()
                fpos = (float(ft_v[0]), float(ft_v[1]), float(ft_v[2]))
            if fpos is None:
                cut_fruit_rbs.pop(fpath, None)
                continue
            if abs(fpos[0] - cx) <= 0.42 and abs(fpos[1] - cy) <= 0.42 and abs(fpos[2] - cz) <= 0.35:
                if fprim.IsValid():
                    try:
                        UsdGeom.Imageable(fprim).MakeInvisible()
                        PhysxSchema.PhysxRigidBodyAPI.Apply(fprim).CreateDisableGravityAttr(True)
                    except Exception:
                        pass
                if frb is not None:
                    try:
                        frb.set_linear_velocity(np.zeros(3))
                        frb.set_angular_velocity(np.zeros(3))
                        frb.set_world_pose(position=np.array([-50.0, -50.0, -20.0]))
                    except Exception:
                        pass
                cut_fruit_rbs.pop(fpath, None)
                cleared += 1
        if cleared > 0:
            print(f'[YStation][Recycle] 상자({recycled_id}) 내부 딸기 {cleared}개 비활성화·제거 완료')

    ys_driver: Optional[YStationConveyorDriver] = None
    if yinfo_loaded is not None and stage.GetPrimAtPath('/World/YStation').IsValid():
        try:
            ys_driver = YStationConveyorDriver(
                stage, yinfo_loaded, REPO_DIR,
                belt_speed=args.belt_speed,
                pivot_rate_deg_s=args.pivot_rate,
                on_crate_recycled=_clear_recycled_crate_fruits,
            )
            print(
                f'[run_full_cycle_sim] Y-스테이션 물리 컨베이어 드라이버 활성화 완료 '
                f'(belt={args.belt_speed:.2f}m/s, pivot={args.pivot_rate:.0f}°/s)'
            )
        except Exception as _ys_exc:
            print(f'[run_full_cycle_sim] Y-스테이션 물리 드라이버 비활성({_ys_exc}) -> 타이머 폴백')
    station_dock_owner: Optional[str] = None
    fallback_exch_timers: dict[str, Optional[float]] = {'front': None, 'back': None}
    prev_sim_t: Optional[float] = None
    tracked_cut_slots: set[str] = set()
    held_candidates: list[list] = []  # [[slot_path, SingleRigidPrim | None], ...] 최근 절단 최대 4개
    held_lost_sim_t: float = 0.0
    held_drop_logged = False
    left_pad_prim = stage.GetPrimAtPath('/World/M0609/left_grip_pad')
    right_pad_prim = stage.GetPrimAtPath('/World/M0609/right_grip_pad')
    if not (left_pad_prim.IsValid() and right_pad_prim.IsValid()):
        left_pad_prim = stage.GetPrimAtPath('/World/M0609/left_triangle_blade')
        right_pad_prim = stage.GetPrimAtPath('/World/M0609/right_triangle_blade')

    # 스펀지 패드 마찰 계수 상향 (static=4.0, dynamic=3.5, combine=max) + finger_joint 잠금 준비
    try:
        hf_mat_path = '/World/M0609/Looks/HighFrictionSpongePad'
        hf_mat = UsdShade.Material.Define(stage, hf_mat_path)
        hf_prim = hf_mat.GetPrim()
        hf_phys = UsdPhysics.MaterialAPI.Apply(hf_prim)
        hf_phys.CreateStaticFrictionAttr(4.0)
        hf_phys.CreateDynamicFrictionAttr(3.5)
        hf_phys.CreateRestitutionAttr(0.0)
        hf_schemas = list(hf_prim.GetMetadata('apiSchemas').prependedItems) if hf_prim.HasMetadata('apiSchemas') else []
        if 'PhysxMaterialAPI' not in hf_schemas:
            hf_prim.AddAppliedSchema('PhysxMaterialAPI')
        hf_prim.CreateAttribute('physxMaterial:frictionCombineMode', Sdf.ValueTypeNames.Token, False).Set('max')
        hf_prim.CreateAttribute('physxMaterial:restitutionCombineMode', Sdf.ValueTypeNames.Token, False).Set('min')
        _pad_size_12mm = Gf.Vec3f(0.0067, 0.012, 0.020)
        _pad_half_12mm = Gf.Vec3f(0.00335, 0.006, 0.010)
        for pad_root_path in ('/World/M0609/left_grip_pad', '/World/M0609/right_grip_pad'):
            for _sub in ('visuals', 'collisions'):
                _m0 = stage.GetPrimAtPath(f'{pad_root_path}/{_sub}/mesh_0')
                if _m0.IsValid() and _m0.HasAttribute('xformOp:scale'):
                    _m0.GetAttribute('xformOp:scale').Set(_pad_size_12mm)
                _bx = stage.GetPrimAtPath(f'{pad_root_path}/{_sub}/mesh_0/box')
                if _bx.IsValid() and _bx.HasAttribute('extent'):
                    _bx.GetAttribute('extent').Set([-_pad_half_12mm, _pad_half_12mm])
            for sub_rel in ('', '/collisions', '/collisions/mesh_0', '/collisions/mesh_0/box'):
                p_mat_tgt = stage.GetPrimAtPath(pad_root_path + sub_rel)
                if p_mat_tgt.IsValid():
                    UsdShade.MaterialBindingAPI.Apply(p_mat_tgt).Bind(
                        hf_mat, bindingStrength=UsdShade.Tokens.strongerThanDescendants, materialPurpose='physics'
                    )
        print('[run_full_cycle_sim] 스펀지 패드 고마찰(mu=4.0/3.5, combine=max) 적용 완료')
    except Exception as _hf_exc:
        print(f'[run_full_cycle_sim] 스펀지 패드 마찰 적용 건너뜀: {_hf_exc}')

    finger_joint_prim = None
    pad_joint_prims: list[tuple[object, Optional[float], Optional[float]]] = []
    m0609_root_prim = stage.GetPrimAtPath('/World/M0609')
    if m0609_root_prim.IsValid():
        for _p in Usd.PrimRange(m0609_root_prim):
            _pname = _p.GetName()
            if _pname == 'finger_joint' and _p.IsA(UsdPhysics.RevoluteJoint):
                finger_joint_prim = _p
            elif _pname in ('left_grip_pad_joint', 'right_grip_pad_joint') and _p.IsA(UsdPhysics.PrismaticJoint):
                _ps = (
                    float(_p.GetAttribute('drive:linear:physics:stiffness').Get())
                    if _p.HasAttribute('drive:linear:physics:stiffness') else None
                )
                _pd = (
                    float(_p.GetAttribute('drive:linear:physics:damping').Get())
                    if _p.HasAttribute('drive:linear:physics:damping') else None
                )
                pad_joint_prims.append((_p, _ps, _pd))
    # M0609 Articulation 솔버 반복 횟수 상향 (접촉 슬립/크리프 감소)
    if m0609_root_prim.IsValid():
        for _p in Usd.PrimRange(m0609_root_prim):
            if _p.HasAttribute('physxArticulation:solverPositionIterationCount'):
                cur_pi = int(_p.GetAttribute('physxArticulation:solverPositionIterationCount').Get() or 32)
                _p.GetAttribute('physxArticulation:solverPositionIterationCount').Set(max(cur_pi, 64))
            if _p.HasAttribute('physxArticulation:solverVelocityIterationCount'):
                cur_vi = int(_p.GetAttribute('physxArticulation:solverVelocityIterationCount').Get() or 1)
                _p.GetAttribute('physxArticulation:solverVelocityIterationCount').Set(max(cur_vi, 16))
    orig_finger_lower_deg = (
        float(finger_joint_prim.GetAttribute('physics:lowerLimit').Get())
        if (finger_joint_prim is not None and finger_joint_prim.HasAttribute('physics:lowerLimit'))
        else 0.0
    )
    orig_finger_stiff = (
        float(finger_joint_prim.GetAttribute('drive:angular:physics:stiffness').Get())
        if (finger_joint_prim is not None and finger_joint_prim.HasAttribute('drive:angular:physics:stiffness'))
        else None
    )
    orig_finger_max_force = (
        float(finger_joint_prim.GetAttribute('drive:angular:physics:maxForce').Get())
        if (finger_joint_prim is not None and finger_joint_prim.HasAttribute('drive:angular:physics:maxForce'))
        else None
    )
    finger_lock_armed = False
    finger_lock_active = False

    def _set_finger_lock(locked: bool, current_rad: Optional[float] = None) -> None:
        nonlocal finger_lock_active
        if finger_joint_prim is None or not finger_joint_prim.IsValid():
            return
        if locked:
            if not finger_lock_active:
                if orig_finger_stiff is not None:
                    finger_joint_prim.GetAttribute('drive:angular:physics:stiffness').Set(
                        max(orig_finger_stiff * 5.0, 5000.0)
                    )
                if orig_finger_max_force is not None and orig_finger_max_force > 0.0:
                    finger_joint_prim.GetAttribute('drive:angular:physics:maxForce').Set(
                        max(orig_finger_max_force * 3.0, 200.0)
                    )
                for _pp, _ps, _pd in pad_joint_prims:
                    # 6g 경량 패드에 과도한 강성/감쇠를 주면 고주파 채터링이 발생하므로 원래 튜닝값 유지
                    pass
                finger_lock_active = True
            if current_rad is not None and finger_joint_prim.HasAttribute('physics:lowerLimit'):
                cur_deg = math.degrees(float(current_rad)) - 0.5
                cur_lim = float(finger_joint_prim.GetAttribute('physics:lowerLimit').Get())
                target_lim = max(orig_finger_lower_deg, cur_lim, cur_deg)
                if target_lim > cur_lim + 0.05:
                    finger_joint_prim.GetAttribute('physics:lowerLimit').Set(target_lim)
        elif finger_lock_active:
            if finger_joint_prim.HasAttribute('physics:lowerLimit'):
                finger_joint_prim.GetAttribute('physics:lowerLimit').Set(orig_finger_lower_deg)
            if orig_finger_stiff is not None:
                finger_joint_prim.GetAttribute('drive:angular:physics:stiffness').Set(orig_finger_stiff)
            if orig_finger_max_force is not None:
                finger_joint_prim.GetAttribute('drive:angular:physics:maxForce').Set(orig_finger_max_force)
            for _pp, _ps, _pd in pad_joint_prims:
                if _ps is not None:
                    _pp.GetAttribute('drive:linear:physics:stiffness').Set(_ps)
                if _pd is not None:
                    _pp.GetAttribute('drive:linear:physics:damping').Set(_pd)
            finger_lock_active = False

    def _invalidate_physics_handles() -> None:
        nonlocal outrigger_art, outrigger_deployed, harvester_chassis_rb
        outrigger_art = None
        outrigger_deployed = None
        harvester_chassis_rb = None
        for entry in held_candidates:
            entry[1] = None
        for st in loaders.values():
            st['art'] = None
            st['chassis_rb'] = None
        if ys_driver is not None:
            ys_driver.invalidate_handles()

    def _on_stop(_event):
        nonlocal station_dock_owner, prev_sim_t, held_lost_sim_t, held_drop_logged, finger_lock_armed
        _invalidate_physics_handles()
        finger_lock_armed = False
        _set_finger_lock(False)
        station_dock_owner = None
        prev_sim_t = None
        held_candidates.clear()
        held_lost_sim_t = 0.0
        held_drop_logged = False
        tracked_cut_slots.clear()
        if ys_driver is not None:
            try:
                ys_driver.reset()
            except Exception:
                pass
        for lid_r, st in loaders.items():
            st['mode'] = 'FORMATION'
            st['route'] = []
            st['wp_idx'] = 0
            st['rel_offset'] = None
            st['rel_yaw'] = None
            st['exch_timer'] = None
            st['exch_phys_active'] = False
            st['dock_ctrl'] = None
            st['hold_wheel_pos'] = None
            st['wp_settle_t'] = 0.0
            st['prev_v'] = 0.0
            st['prev_w'] = 0.0
            st['last_traffic_action'] = 'GO'
            st['traffic_stall_t'] = 0.0
            st['backup_rescue_t'] = 0.0
            st['waiting_for_dock'] = False
            st['assigned_slot'] = lid_r
            st['departed_slot'] = lid_r
        for s_key in list(slot_owner.keys()):
            slot_owner[s_key] = s_key
        for lid in fallback_exch_timers:
            fallback_exch_timers[lid] = None
        if bridge is not None:
            bridge.front_goal = None
            for lid in bridge.exchange_requests:
                bridge.exchange_requests[lid] = False
        for c in cutters:
            c.reset()
            if hold:
                run_cut_sim.set_fruit_gravity(stage, c, c._slots.keys(), enabled=False)
        released.clear()

    stop_sub = timeline.get_timeline_event_stream().create_subscription_to_pop_by_type(  # noqa: F841
        int(omni.timeline.TimelineEventType.STOP), _on_stop)

    if not args.no_play:
        timeline.play()
    print('[run_full_cycle_sim] 실행 중. ROS 터미널에서 full_cycle_mir250.launch.py 를 실행하세요.')

    while app.is_running():
        app.update()
        if bridge is not None:
            bridge.update(timeline)
        if not timeline.is_playing():
            continue

        # 0. Lazy-init Articulations once physics simulation view is live
        if outrigger_art is None and art_prim_path is not None:
            try:
                art = Articulation(art_prim_path)
                art.initialize()
                art_dof_names = list(art.dof_names)
                outrigger_indices = [art_dof_names.index(j) for j in OUTRIGGER_JOINTS if j in art_dof_names]
                outrigger_art = art
                if harvester_chassis_path is not None:
                    harvester_chassis_rb = SingleRigidPrim(harvester_chassis_path)
                    harvester_chassis_rb.initialize()
                print(
                    f'[run_full_cycle_sim] 수확 로봇 Articulation 연동 완료: {art_prim_path} '
                    f'(dofs={len(art_dof_names)}, outrigger_indices={outrigger_indices})'
                )
            except Exception:
                pass

        for lid, lst in loaders.items():
            if lst['art'] is None and stage.GetPrimAtPath(lst['mir_prim']).IsValid():
                try:
                    lart = Articulation(lst['mir_prim'])
                    lart.initialize()
                    ldofs = list(lart.dof_names)
                    l_idx = next((ldofs.index(n) for n in ldofs if 'left_wheel' in n), None)
                    r_idx = next((ldofs.index(n) for n in ldofs if 'right_wheel' in n), None)
                    if l_idx is not None and r_idx is not None:
                        lst['art'] = lart
                        lst['wheel_indices'] = [l_idx, r_idx]
                        if stage.GetPrimAtPath(lst['base_link']).IsValid():
                            lrb = SingleRigidPrim(lst['base_link'])
                            lrb.initialize()
                            lst['chassis_rb'] = lrb
                        print(
                            f'[run_full_cycle_sim] 적재 로봇 [{lid}] 자율주행 바퀴 연동 완료: {lst["mir_prim"]} '
                            f'(wheels=[{ldofs[l_idx]}, {ldofs[r_idx]}], chassis={lst["base_link"]})'
                        )
                except Exception:
                    pass

        current_finger_rad: Optional[float] = None
        # 1. Physical outrigger auto deploy/retract + /joint_states + camera TF
        if outrigger_art is not None and bridge is not None:
            try:
                if len(outrigger_indices) == len(OUTRIGGER_JOINTS):
                    want = bridge.is_stationary
                    if want != outrigger_deployed:
                        target = OUTRIGGER_EXTEND_M if want else OUTRIGGER_RETRACT_M
                        outrigger_art.set_joint_position_targets(
                            np.full((1, len(outrigger_indices)), target, dtype=np.float32),
                            joint_indices=outrigger_indices,
                        )
                        outrigger_deployed = want
                        print(f'[run_full_cycle_sim] 아웃리거 {"전개(고정)" if want else "수납(주행)"}: {target:+.3f}m')
                _cur_jpos = outrigger_art.get_joint_positions()
                if _cur_jpos is not None and 'finger_joint' in art_dof_names:
                    _f_idx = art_dof_names.index('finger_joint')
                    current_finger_rad = float(_cur_jpos.reshape(-1)[_f_idx])
                bridge.publish_joint_states(
                    art_dof_names, _cur_jpos, outrigger_art.get_joint_velocities()
                )
            except Exception:
                _invalidate_physics_handles()
                continue

        if bridge is not None and m0609_base_prim.IsValid() and cam_opt_prim.IsValid():
            xform_cache.Clear()
            m_base = xform_cache.GetLocalToWorldTransform(m0609_base_prim)
            m_cam = xform_cache.GetLocalToWorldTransform(cam_opt_prim)
            bt = m_base.ExtractTranslation()
            arm_xy = (float(bt[0]), float(bt[1]))
            bridge.publish_camera_tf(m_cam * m_base.GetInverse())
        elif m0609_base_prim.IsValid():
            xform_cache.Clear()
            bt = xform_cache.GetLocalToWorldTransform(m0609_base_prim).ExtractTranslation()
            arm_xy = (float(bt[0]), float(bt[1]))

        # 1.2 하우스 전경 + Y-컨베이어 탑뷰 카메라 발행 (~15 Hz)
        now_hmi_cam_t = time.monotonic()
        if bridge is not None and (now_hmi_cam_t - last_hmi_cam_t) >= 0.066:
            last_hmi_cam_t = now_hmi_cam_t
            if ov_cam_prim is not None and ov_cam_prim.IsValid() and (bridge.overview_view != last_ov_view or bridge.overview_view == 'follow'):
                if bridge.overview_view == 'top':
                    eye_v, tgt_v, up_v = (2.1, 0.0, 9.8), (2.1, 0.0, 0.0), (0.0, 1.0, 0.0)
                elif bridge.overview_view == 'follow':
                    fx, fy = arm_xy
                    eye_v = (fx - 2.3, fy - 2.3, 2.3)
                    tgt_v = (fx + 0.5, fy, 0.5)
                    up_v = (0.0, 0.0, 1.0)
                else:
                    eye_v, tgt_v, up_v = (-3.2, -5.2, 4.6), (2.3, 0.2, 0.5), (0.0, 0.0, 1.0)
                qw_o, qx_o, qy_o, qz_o = _lookat_quat_wxyz(eye_v, tgt_v, up_v)
                ov_cam_prim.GetAttribute('xformOp:translate').Set(Gf.Vec3d(*eye_v))
                ov_cam_prim.GetAttribute('xformOp:orient').Set(Gf.Quatd(qw_o, Gf.Vec3d(qx_o, qy_o, qz_o)))
                last_ov_view = bridge.overview_view
            if ov_ann is not None:
                try:
                    ov_d = ov_ann.get_data()
                    if isinstance(ov_d, dict):
                        ov_d = ov_d.get('data')
                    if ov_d is not None and getattr(ov_d, 'ndim', 0) == 3 and ov_d.size > 0:
                        bridge.publish_overview_image(ov_d)
                        if not hmi_cam_pub_logged['ov']:
                            hmi_cam_pub_logged['ov'] = True
                            print(f'[run_full_cycle_sim] /sim/overview/image_raw 첫 프레임 발행 ({ov_d.shape})')
                except Exception as exc:
                    if not hmi_cam_err_logged:
                        hmi_cam_err_logged = True
                        print(f'[run_full_cycle_sim] overview 카메라 발행 오류: {exc}')
            if ys_top_ann is not None:
                try:
                    ys_d = ys_top_ann.get_data()
                    if isinstance(ys_d, dict):
                        ys_d = ys_d.get('data')
                    if ys_d is not None and getattr(ys_d, 'ndim', 0) == 3 and ys_d.size > 0:
                        bridge.publish_ystation_top_image(ys_d)
                        if not hmi_cam_pub_logged['ys']:
                            hmi_cam_pub_logged['ys'] = True
                            print(f'[run_full_cycle_sim] /sim/ystation_top/image_raw 첫 프레임 발행 ({ys_d.shape})')
                except Exception as exc:
                    if not hmi_cam_err_logged:
                        hmi_cam_err_logged = True
                        print(f'[run_full_cycle_sim] ystation_top 카메라 발행 오류: {exc}')

        # 1.5 Arm-centered radius render culling (every 0.25 s; keeps beds/LiDAR intact)
        now_mono = time.monotonic()
        if args.render_radius > 0 and (now_mono - last_cull_t) >= 0.25:
            last_cull_t = now_mono
            ax, ay = arm_xy
            r2 = args.render_radius * args.render_radius
            cut_roots = {c.plant_root for c in cutters if c._cut_slots}
            for sb_prim, px, py, pstr in plant_visuals:
                want_vis = ((px - ax) ** 2 + (py - ay) ** 2 <= r2) or (pstr in cut_roots)
                if vis_state.get(pstr) is not want_vis:
                    img = UsdGeom.Imageable(sb_prim)
                    if want_vis:
                        img.MakeVisible()
                    else:
                        img.MakeInvisible()
                    vis_state[pstr] = want_vis

        # 2. Cutting & gravity release on V-groove capture (only within phys_radius of arm)
        t = timeline.get_current_time()
        sim_dt = 1.0 / 60.0 if prev_sim_t is None else max(1e-4, min(0.05, float(t - prev_sim_t)))
        prev_sim_t = float(t)
        if ys_driver is not None:
            ys_driver.step_idle(sim_dt)
        ax, ay = arm_xy
        pr2 = args.phys_radius * args.phys_radius if args.phys_radius > 0 else float('inf')
        for c, px, py in cutter_xy:
            if (px - ax) ** 2 + (py - ay) ** 2 > pr2 and not c._cut_slots:
                continue
            can_cut_now = True if bridge is None else (
                bool(bridge.cut_armed) and not (bridge._cut_armed_seen and bridge.cut_fired_this_arm)
            )
            try:
                ev = c.step(t, cut_armed=can_cut_now)
            except TypeError:
                ev = c.step(t)
            if ev is not None:
                if bridge is not None and bridge._cut_armed_seen:
                    bridge.cut_fired_this_arm = True
                print(f'[CUT t={ev.sim_time:.2f}s] q={ev.finger_rad:.3f}rad | {ev.detail}')
                if bridge is not None:
                    bridge.publish_cut_event(ev.sim_time, ev.finger_rad, ev.detail)
            newly_all = [p for p in c._cut_slots if p not in tracked_cut_slots]
            if newly_all:
                tracked_cut_slots.update(newly_all)
                held_lost_sim_t = 0.0
                held_drop_logged = False
                finger_lock_armed = True
                for np_path in newly_all:
                    rb_new = None
                    try:
                        if stage.GetPrimAtPath(np_path).IsValid():
                            rb_b = SingleRigidPrim(np_path)
                            rb_b.initialize()
                            rb_new = rb_b
                    except Exception:
                        rb_new = None
                    held_candidates.append([np_path, rb_new])
                    cut_fruit_rbs[np_path] = rb_new
                if len(held_candidates) > 4:
                    del held_candidates[:-4]
            if hold:
                newly = [p for p in c._cut_slots if p not in released]
                if newly:
                    run_cut_sim.set_fruit_gravity(stage, c, newly, enabled=True)
                    released.update(newly)

        # 2.5 실시간 절단 딸기 파지 유지 / 이송 중 탈락 감지 (/sim/berry_holding)
        # 최근 잘린 딸기 중 그리퍼 패드 중점에 가장 가까운 딸기가 0.18 m 이내면 파지 중,
        # 채터링 1~2프레임 튐 오판을 막기 위해 시뮬 시간 0.35 s 연속 이탈 시에만 False 발행.
        if bridge is not None:
            is_holding_berry = False
            if held_candidates and left_pad_prim.IsValid() and right_pad_prim.IsValid():
                xform_cache.Clear()
                pl = xform_cache.GetLocalToWorldTransform(left_pad_prim).ExtractTranslation()
                pr = xform_cache.GetLocalToWorldTransform(right_pad_prim).ExtractTranslation()
                mid = (
                    0.5 * (float(pl[0]) + float(pr[0])),
                    0.5 * (float(pl[1]) + float(pr[1])),
                    0.5 * (float(pl[2]) + float(pr[2])),
                )
                min_d = float('inf')
                nearest_path = ''
                for entry in held_candidates:
                    c_path, c_rb = entry[0], entry[1]
                    b_pos = None
                    if c_rb is not None:
                        try:
                            bp_v, _ = c_rb.get_world_pose()
                            b_pos = (float(bp_v[0]), float(bp_v[1]), float(bp_v[2]))
                        except Exception:
                            entry[1] = None
                    if b_pos is None:
                        bp_prim = stage.GetPrimAtPath(c_path)
                        if bp_prim.IsValid():
                            bt_v = xform_cache.GetLocalToWorldTransform(bp_prim).ExtractTranslation()
                            b_pos = (float(bt_v[0]), float(bt_v[1]), float(bt_v[2]))
                    if b_pos is not None:
                        d_cur = math.sqrt(
                            (b_pos[0] - mid[0]) ** 2
                            + (b_pos[1] - mid[1]) ** 2
                            + (b_pos[2] - mid[2]) ** 2
                        )
                        if d_cur < min_d:
                            min_d = d_cur
                            nearest_path = c_path
                if min_d <= 0.18:
                    held_lost_sim_t = 0.0
                    held_drop_logged = False
                    is_holding_berry = True
                else:
                    held_lost_sim_t += sim_dt
                    is_holding_berry = held_lost_sim_t < 0.35
                    if (not is_holding_berry) and (not held_drop_logged):
                        held_drop_logged = True
                        print(
                            f'[SimHold] 절단 딸기 탈락 확정 ({nearest_path.rsplit("/", 1)[-1]}): '
                            f'최단 거리={min_d * 100.0:.1f} cm (> 18 cm, {held_lost_sim_t:.2f}s 지속)'
                        )
            bridge.publish_berry_holding(is_holding_berry)
            # 절단 후 그리퍼 열림 방지 잠금(라쳇) / 열림 명령 시 즉시 해제
            if bridge.gripper_target is not None and bridge.gripper_target < 0.85:
                finger_lock_armed = False
                _set_finger_lock(False)
            elif finger_lock_armed and (
                is_holding_berry or (current_finger_rad is not None and current_finger_rad >= 0.95)
            ):
                _set_finger_lock(True, current_finger_rad)

        # 3. Dual Loader robots (front / back) autonomous wheel driving & Y-station shuttle
        if outrigger_art is not None and any(st['art'] is not None for st in loaders.values()):
            try:
                if harvester_chassis_rb is not None:
                    hp_vec, hq_vec = harvester_chassis_rb.get_world_pose()
                    hx, hy, hyaw = float(hp_vec[0]), float(hp_vec[1]), _quat_wxyz_yaw(hq_vec)
                else:
                    hp, hq = outrigger_art.get_world_poses()
                    hx, hy, hyaw = float(hp[0][0]), float(hp[0][1]), _quat_wxyz_yaw(hq[0])
            except Exception:
                _invalidate_physics_handles()
                continue

            ch, sh = math.cos(hyaw), math.sin(hyaw)
            phys_invalidated = False

            # 사전 패스: 모든 적재 로봇의 현재 월드 포즈를 한 번에 읽어 상호 교통 관제/동적 우회에 사용
            loader_poses: dict[str, tuple[float, float, float]] = {}
            for lid_p, lst_p in loaders.items():
                if lst_p['art'] is None:
                    continue
                try:
                    if lst_p['chassis_rb'] is not None:
                        lp_vec, lq_vec = lst_p['chassis_rb'].get_world_pose()
                        loader_poses[lid_p] = (
                            float(lp_vec[0]), float(lp_vec[1]), _quat_wxyz_yaw(lq_vec)
                        )
                    else:
                        lp, lq = lst_p['art'].get_world_poses()
                        loader_poses[lid_p] = (
                            float(lp[0][0]), float(lp[0][1]), _quat_wxyz_yaw(lq[0])
                        )
                except Exception:
                    phys_invalidated = True
                    break
            if phys_invalidated:
                _invalidate_physics_handles()
                continue

            def _active_wp_label(st_dict: dict) -> str:
                r = st_dict['route']
                wi = st_dict['wp_idx']
                if r and 0 <= wi < len(r):
                    return str(r[wi].label)
                return ''

            def _active_unassigned_slot(st_dict: dict, fallback_id: str) -> Optional[str]:
                """교환 중(DOCKING/EXCHANGING) 상태 발행용 논리 슬롯을 반환한다.

                동적 슬롯 재배정으로 원래 출발 슬롯(departed_slot)을 이미 다른 로봇이 선점·복귀했다면
                해당 슬롯을 다시 EXCHANGING으로 덮어쓰지 않고, 현재 비어 있는 슬롯을 반환한다.
                """
                dep = st_dict.get('departed_slot') or fallback_id
                if slot_owner.get(dep) is None:
                    return dep
                for cand, owner in slot_owner.items():
                    if owner is None:
                        return cand
                return None

            # 도킹 락 안전장치: 락 보유 로봇이 이미 복귀 완료했거나 도킹 지점에서 3.5 m 이상 이탈했으면 즉시 해제
            if station_dock_owner is not None and station_dock_owner in loaders:
                ow_st = loaders[station_dock_owner]
                if ow_st['mode'] == 'FORMATION' or (
                    ow_st['mode'] == 'RETURNING'
                    and station_dock_owner in loader_poses
                    and math.hypot(
                        loader_poses[station_dock_owner][0] - dock_xy[0],
                        loader_poses[station_dock_owner][1] - dock_xy[1],
                    ) > 3.50
                ):
                    print(
                        f'[Traffic] [{station_dock_owner}] 스테이션 이탈 거리/복귀 확인 -> '
                        f'Y-스테이션 도킹 락 자동 해제'
                    )
                    station_dock_owner = None

            for lid, lst in loaders.items():
                if lst['art'] is None or lid not in loader_poses:
                    continue
                lx, ly, lyaw = loader_poses[lid]

                # 상대 적재 로봇이 통로 주행 중이면 동적 우회 통로 선택에 반영
                other_active_xy = next(
                    (
                        (loader_poses[oid][0], loader_poses[oid][1])
                        for oid, ost in loaders.items()
                        if oid != lid and oid in loader_poses and ost['mode'] in ('TO_STATION', 'RETURNING')
                    ),
                    None,
                )

                if lst['rel_offset'] is None:
                    # Snap formation offset cleanly to centerline (y=0, yaw snapped to nearest 90 deg)
                    # so 1~2 deg initial physics settle never bakes permanent skew into formation tracking
                    dx0, dy0 = lx - hx, ly - hy
                    rx_meas = ch * dx0 + sh * dy0
                    rx_sign = 1.0 if rx_meas >= 0.0 else -1.0
                    lst['rel_offset'] = (rx_sign * LOADER_CENTER_DIST_M, 0.0)
                    raw_dyaw = _wrap_angle(lyaw - hyaw)
                    lst['rel_yaw'] = round(raw_dyaw / (math.pi / 2.0)) * (math.pi / 2.0)
                    print(
                        f'[run_full_cycle_sim] [{lid}] 대형 오프셋 정렬 보정: '
                        f'H=({hx:.2f},{hy:.2f},{math.degrees(hyaw):.1f}°) '
                        f'L=({lx:.2f},{ly:.2f},{math.degrees(lyaw):.1f}°) '
                        f'rel=({lst["rel_offset"][0]:+.2f},{lst["rel_offset"][1]:+.2f}), '
                        f'rel_yaw={math.degrees(lst["rel_yaw"]):+.0f}°'
                    )

                rx_off, ry_off = lst['rel_offset']
                if -0.2 <= hx <= 5.2 and abs(math.sin(hyaw)) < 0.35:
                    # 통로 안에서는 수확기가 살짝 틀어져도 적재 카트는 통로 정면(0°/180°)과 중심선(y)을 유지
                    aisle_yaw = 0.0 if math.cos(hyaw) >= 0.0 else math.pi
                    form_x = hx + math.cos(aisle_yaw) * rx_off
                    form_y = nearest_aisle_y(hy)
                    form_yaw = _wrap_angle(aisle_yaw + float(lst['rel_yaw']))
                else:
                    form_x = hx + ch * rx_off - sh * ry_off
                    form_y = hy + sh * rx_off + ch * ry_off
                    form_yaw = _wrap_angle(hyaw + float(lst['rel_yaw']))

                cur_slot = lst['assigned_slot']
                if (
                    bridge is not None
                    and cur_slot is not None
                    and bridge.exchange_requests.get(cur_slot)
                    and lst['mode'] == 'FORMATION'
                ):
                    bridge.exchange_requests[cur_slot] = False
                    slot_owner[cur_slot] = None
                    lst['assigned_slot'] = None
                    lst['departed_slot'] = cur_slot
                    lst['mode'] = 'TO_STATION'
                    lst['route'] = build_loader_to_station_route(
                        (lx, ly), (hx, hy), (dock_xy[0], dock_xy[1], dock_yaw_rad),
                        other_loader_xy=other_active_xy,
                    )
                    lst['wp_idx'] = 0
                    lst['exch_timer'] = None
                    lst['waiting_for_dock'] = False
                    lst['mission_start_t'] = time.monotonic()
                    lst['mission_exit_dir'] = 1 if lx >= hx else -1
                    lst['mission_old_crate'] = (
                        ys_driver._loader_crate.get(lid) if ys_driver is not None else f'crate_{lid}_init'
                    )
                    lst['last_dock_err'] = None
                    bridge.publish_exchange_status(cur_slot, 'DEPARTING')
                    wp_str = ' -> '.join(f'{w.label}({w.x:.1f},{w.y:.1f})' for w in lst['route'])
                    route_kind = '+X 동측 우회 루프' if lx >= hx else '-X 서측 직행'
                    print(
                        f'[run_full_cycle_sim] 적재 로봇 [{lid}](슬롯:{cur_slot}): '
                        f'상자 FULL -> {route_kind} 출발: {wp_str}'
                    )

                mode = lst['mode']
                # 실제 차체 속도/각속도 (팀원 DriveLeg/TurnInPlace와 동일한 완전 정지 판정용)
                lin_spd_now, ang_spd_now = 0.0, 0.0
                if lst['chassis_rb'] is not None:
                    try:
                        lv_now = lst['chassis_rb'].get_linear_velocity()
                        av_now = lst['chassis_rb'].get_angular_velocity()
                        lin_spd_now = float(math.hypot(float(lv_now[0]), float(lv_now[1])))
                        ang_spd_now = float(abs(float(av_now[2])))
                    except Exception:
                        lin_spd_now, ang_spd_now = 0.0, 0.0

                if mode == 'FORMATION':
                    if (
                        lst['assigned_slot'] == 'front'
                        and bridge is not None
                        and bridge.front_goal is not None
                        and math.hypot(form_x - bridge.front_goal[0], form_y - bridge.front_goal[1]) > 0.25
                    ):
                        gx, gy, gyaw = bridge.front_goal
                    else:
                        gx, gy, gyaw = form_x, form_y, form_yaw
                    cg, sg = math.cos(gyaw), math.sin(gyaw)
                    dx_f, dy_f = gx - lx, gy - ly
                    ex_f = cg * dx_f + sg * dy_f
                    ey_f = -sg * dx_f + cg * dy_f
                    now_realign = behavior_now()
                    away_sign = 1.0 if rx_off >= 0.0 else -1.0
                    arm_placing_busy = (
                        is_holding_berry
                        or (bridge is not None and (now_realign - bridge.last_place_cmd_t) < 5.0)
                    )
                    if not arm_placing_busy and left_pad_prim.IsValid() and right_pad_prim.IsValid():
                        try:
                            pl_p = xform_cache.GetLocalToWorldTransform(left_pad_prim).ExtractTranslation()
                            pr_p = xform_cache.GetLocalToWorldTransform(right_pad_prim).ExtractTranslation()
                            gx_pad = 0.5 * (float(pl_p[0]) + float(pr_p[0]))
                            gy_pad = 0.5 * (float(pl_p[1]) + float(pr_p[1]))
                            if math.hypot(gx_pad - lx, gy_pad - ly) < 0.70:
                                arm_placing_busy = True
                        except Exception:
                            pass

                    if lst['realign_active']:
                        if (
                            arm_placing_busy
                            or now_realign > lst['realign_until_t']
                            or math.hypot(dx_f, dy_f) > 1.05
                        ):
                            lst['realign_active'] = False
                            lst['realign_cooldown_t'] = now_realign + 5.0
                        else:
                            rx = gx + away_sign * 0.75 * ch
                            ry = gy + away_sign * 0.75 * sh
                            v_cmd, w_cmd, backed_ok = _diff_drive_to_pose(
                                lx, ly, lyaw, rx, ry, gyaw,
                                pos_tol=0.06, yaw_tol=0.025, max_v=0.30, max_w=0.55,
                            )
                            if backed_ok:
                                lst['realign_active'] = False
                                lst['realign_cooldown_t'] = now_realign + 6.0
                    if not lst['realign_active']:
                        e_yaw_f_now = abs(_wrap_angle(gyaw - lyaw))
                        if (
                            (arm_placing_busy and abs(ex_f) <= 0.12 and abs(ey_f) <= 0.18)
                            or (abs(ex_f) <= 0.08 and abs(ey_f) <= 0.12 and e_yaw_f_now <= 0.04)
                        ):
                            v_cmd, w_cmd = 0.0, 0.0
                        else:
                            v_cmd, w_cmd, _ = _diff_drive_to_pose(
                                lx, ly, lyaw, gx, gy, gyaw,
                                pos_tol=0.03, yaw_tol=0.015,
                                max_v=(0.30 if abs(ey_f) > 0.04 else 0.50), max_w=0.60,
                            )
                        if (
                            not arm_placing_busy
                            and abs(ex_f) <= 0.15
                            and abs(ey_f) > 0.18
                            and lin_spd_now < 0.03
                            and now_realign >= lst['realign_cooldown_t']
                        ):
                            lst['realign_active'] = True
                            lst['realign_until_t'] = now_realign + 6.0
                            print(
                                f'[Formation] [{lid}] 정렬 이탈 감지(ey={ey_f:+.3f}m) -> '
                                f'수확기 반대편으로 0.75m 이격 후 재정렬 시작'
                            )
                    if lst.get('pending_done_slot') is not None and not lst['realign_active']:
                        e_yaw_f = abs(_wrap_angle(gyaw - lyaw))
                        settled_ok = (
                            abs(ex_f) <= 0.15
                            and abs(ey_f) <= 0.15
                            and e_yaw_f <= 0.10
                            and lin_spd_now < 0.06
                        )
                        timed_out = (
                            (now_realign - float(lst.get('pending_done_since_t') or now_realign)) >= 4.0
                            and math.hypot(dx_f, dy_f) <= 0.35
                        )
                        if settled_ok or timed_out:
                            done_slot = lst.pop('pending_done_slot')
                            lst['pending_done_slot'] = None
                            if bridge is not None:
                                if done_slot == 'front':
                                    bridge.front_goal = None
                                bridge.publish_exchange_status(done_slot, 'DONE')
                                bridge.exchange_requests[done_slot] = False
                            reason = '정위치 정차·정렬 완료' if settled_ok else '정위치 대기 타임아웃(4s) 폴백'
                            print(
                                f'[run_full_cycle_sim] [{lid}] 슬롯({done_slot}) {reason} -> DONE 발행'
                            )
                elif mode == 'TO_STATION':
                    cur_wp = lst['route'][lst['wp_idx']]
                    station_busy = station_dock_owner not in (None, lid)
                    # Y-스테이션이 비어 있으면 노란 대기 주차 구역을 거치지 않고 바로 컨베이어 벨트(도킹)로 직행
                    if cur_wp.label == 'west_to_wait' and not station_busy:
                        station_dock_owner = lid
                        lst['route'] = (
                            list(lst['route'][:lst['wp_idx']])
                            + direct_station_segment_from_inbound(
                                (dock_xy[0], dock_xy[1], dock_yaw_rad)
                            )
                        )
                        cur_wp = lst['route'][lst['wp_idx']]
                        print(
                            f'[Traffic] [{lid}] Y-스테이션 비어 있음 -> 노란 대기 구역 생략, '
                            f'컨베이어 벨트 직행 ({cur_wp.x:.2f}, {cur_wp.y:.2f})'
                        )
                    # 앞 로봇이 Y-스테이션에서 상자 교체·이탈 중이면 노란 대기 구역(station_wait)에 정위치 주차 대기,
                    # 앞 로봇이 새 상자로 바꾸고 탈출 차선을 통과해 락이 풀리면 즉시 출발해 교체 진입한다.
                    if cur_wp.label == 'station_wait' and station_busy:
                        park_wp = make_station_wait_park_waypoint(cur_wp)
                        v_cmd, w_cmd, parked_ok = follow_waypoint_cmd(
                            lx, ly, lyaw, park_wp, max_v=0.28, max_w=0.55
                        )
                        arrived = False
                        if parked_ok:
                            v_cmd, w_cmd = 0.0, 0.0
                            if not lst['waiting_for_dock']:
                                lst['waiting_for_dock'] = True
                                print(
                                    f'[Traffic] [{lid}] 앞 로봇({station_dock_owner}) 상자 교환 중 -> '
                                    f'노란 대기 주차 구역({cur_wp.x:.2f}, {cur_wp.y:.2f}) 정위치 주차·대기'
                                )
                    elif cur_wp.label in STATION_LOCK_WAIT_LABELS and station_busy:
                        v_cmd, w_cmd, arrived = 0.0, 0.0, False
                        if not lst['waiting_for_dock']:
                            lst['waiting_for_dock'] = True
                            print(
                                f'[Traffic] [{lid}] Y-스테이션 점유 중({station_dock_owner}) -> '
                                f'노란 대기 주차 구역에서 안전 대기'
                            )
                    else:
                        if cur_wp.label == 'station_wait' and lst['waiting_for_dock']:
                            # 앞 로봇 이탈로 락 해제 -> 노란 구역에서 즉시 출발해 dock_approach로 진입
                            station_dock_owner = lid
                            lst['waiting_for_dock'] = False
                            v_cmd, w_cmd, arrived = 0.0, 0.0, True
                            print(
                                f'[Traffic] [{lid}] 앞 로봇 교체·이탈 완료 -> '
                                f'노란 대기 주차 구역 출발, Y-스테이션 도킹 락 획득'
                            )
                        else:
                            if cur_wp.label in STATION_LOCK_WAIT_LABELS:
                                if station_dock_owner != lid:
                                    print(f'[Traffic] [{lid}] Y-스테이션 도킹 락 획득 -> {cur_wp.label} 진입')
                                station_dock_owner = lid
                                lst['waiting_for_dock'] = False
                            wp_v = 0.25 if cur_wp.label in ('dock_approach', 'dock_final') else 0.50
                            wp_w = 0.55 if cur_wp.label in ('dock_approach', 'dock_final') else 0.60
                            v_cmd, w_cmd, arrived = follow_waypoint_cmd(
                                lx, ly, lyaw, cur_wp, max_v=wp_v, max_w=wp_w
                            )
                    # align_yaw / dock_approach 지점은 팀원 DriveLeg처럼 실제 속도가 0에 수렴(0.20 s)한 뒤 전환
                    if arrived and (cur_wp.align_yaw or cur_wp.label == 'dock_approach'):
                        v_cmd, w_cmd = 0.0, 0.0
                        if lin_spd_now < 0.015 and ang_spd_now < 0.03:
                            lst['wp_settle_t'] += sim_dt
                        else:
                            lst['wp_settle_t'] = 0.0
                        if lst['wp_settle_t'] < 0.20:
                            arrived = False
                    elif not arrived:
                        lst['wp_settle_t'] = 0.0
                    if arrived:
                        lst['wp_settle_t'] = 0.0
                        print(
                            f'[run_full_cycle_sim] [{lid}] 경유 완료 ({lst["wp_idx"] + 1}/{len(lst["route"])}): '
                            f'{cur_wp.label} ({cur_wp.x:.2f}, {cur_wp.y:.2f})'
                        )
                        lst['wp_idx'] += 1
                        # dock_approach 완전 정지 확인 후 정밀 도킹 제어기로 진입
                        if (
                            cur_wp.label == 'dock_approach'
                            and docking_mod is not None
                            and ys_driver is not None
                        ):
                            dcfg = docking_mod.DockConfig(
                                tol_xy=0.004,
                                tol_yaw=math.radians(0.5),
                                v_max=0.18,
                                v_creep=0.010,
                                k_v=1.5,
                                k_lat=3.0,
                                k_head=3.0,
                                slope_max=0.35,
                                w_max=0.45,
                                align_dist=0.25,
                                stop_ahead=0.002,
                                stop_speed=0.008,
                                settle_s=0.25,
                                max_retries=3,
                            )
                            dc = docking_mod.DockingController(dcfg)
                            dc.start()
                            lst['dock_ctrl'] = dc
                            lst['hold_wheel_pos'] = None
                            lst['mode'] = 'DOCKING'
                            if bridge is not None:
                                st_slot = _active_unassigned_slot(lst, lid)
                                if st_slot is not None:
                                    bridge.publish_exchange_status(st_slot, 'DOCKING')
                            print(f'[run_full_cycle_sim] [{lid}] Y-스테이션 1회 직진 도킹 시작 (±6 mm, ±0.8°, 0.30 m/s)')
                        elif lst['wp_idx'] >= len(lst['route']):
                            lst['mode'] = 'EXCHANGING'
                            lst['exch_timer'] = behavior_now()
                            if ys_driver is not None:
                                started, _why = ys_driver.start_exchange(lid)
                                lst['exch_phys_active'] = started
                            else:
                                lst['exch_phys_active'] = False
                            if bridge is not None:
                                st_slot = _active_unassigned_slot(lst, lid)
                                if st_slot is not None:
                                    bridge.publish_exchange_status(st_slot, 'EXCHANGING')
                            print(f'[run_full_cycle_sim] [{lid}] Y-스테이션 도킹 완료 -> 상자 교환 중')
                elif mode == 'DOCKING':
                    dc = lst['dock_ctrl']
                    if dc is None or docking_mod is None or ys_driver is None:
                        lst['mode'] = 'EXCHANGING'
                        lst['exch_timer'] = behavior_now()
                        lst['exch_phys_active'] = False
                        v_cmd, w_cmd = 0.0, 0.0
                    else:
                        err_dock = docking_mod.dock_error(
                            (lx, ly, lyaw), ys_driver.dock_pos, ys_driver.dock_yaw_deg
                        )
                        lin_spd = 0.0
                        if lst['chassis_rb'] is not None:
                            try:
                                lv = lst['chassis_rb'].get_linear_velocity()
                                lin_spd = float(math.hypot(float(lv[0]), float(lv[1])))
                            except Exception:
                                lin_spd = 0.0
                        v_cmd, w_cmd = dc.step(err_dock, lin_spd, sim_dt)
                        if dc.done:
                            v_cmd, w_cmd = 0.0, 0.0
                            lst['dock_ctrl'] = None
                            lst['mode'] = 'EXCHANGING'
                            lst['exch_timer'] = behavior_now()
                            lst['last_dock_err'] = (
                                float(err_dock[0]), float(err_dock[1]), float(err_dock[2])
                            )
                            try:
                                q_now = lst['art'].get_joint_positions(joint_indices=lst['wheel_indices'])
                                lst['hold_wheel_pos'] = (float(q_now[0][0]), float(q_now[0][1]))
                            except Exception:
                                lst['hold_wheel_pos'] = None
                            print(
                                f'[run_full_cycle_sim] [{lid}] 정밀 도킹 {"성공" if dc.docked else "완료(근사)"} '
                                f'오차=({1e3 * err_dock[0]:+.1f}mm, {1e3 * err_dock[1]:+.1f}mm, {math.degrees(err_dock[2]):+.2f}°)'
                            )
                            started, _why = ys_driver.start_exchange(lid)
                            lst['exch_phys_active'] = started
                            if bridge is not None:
                                st_slot = _active_unassigned_slot(lst, lid)
                                if st_slot is not None:
                                    bridge.publish_exchange_status(st_slot, 'EXCHANGING')
                elif mode == 'EXCHANGING':
                    v_cmd, w_cmd = 0.0, 0.0
                    exch_done = False
                    if lst['exch_phys_active'] and ys_driver is not None:
                        exch_done, _ok, _summary = ys_driver.step_exchange(sim_dt)
                    elif lst['exch_timer'] is not None and (behavior_now() - lst['exch_timer']) >= 2.5:
                        exch_done = True
                    if exch_done:
                        lst['exch_phys_active'] = False
                        lst['hold_wheel_pos'] = None
                        # 동적 슬롯 배정: 비어 있는 슬롯 중 Y-스테이션에서 최단(서측 직행) 슬롯을 우선 선점
                        chosen_slot = (
                            pick_nearest_free_slot(
                                (hx, hy, hyaw),
                                slot_owner,
                                (dock_xy[0], dock_xy[1], dock_yaw_rad),
                                preferred_slot=lst['departed_slot'],
                                center_dist_m=LOADER_CENTER_DIST_M,
                            )
                            or lst['departed_slot']
                            or lid
                        )
                        slot_owner[chosen_slot] = lid
                        lst['assigned_slot'] = chosen_slot
                        # 동적 슬롯 재배정 시, 원래 chosen_slot에서 출발해 아직 교환 중인 다른 로더의
                        # departed_slot도 남은 빈 슬롯으로 동기화해 상태 토픽 충돌을 차단한다.
                        if lst['departed_slot'] != chosen_slot:
                            rem_slot = next((s for s, o in slot_owner.items() if o is None), None)
                            if rem_slot is not None:
                                for oid, ost in loaders.items():
                                    if oid != lid and ost['assigned_slot'] is None and ost['departed_slot'] == chosen_slot:
                                        ost['departed_slot'] = rem_slot
                        lst['rel_offset'] = (SLOT_SIGN.get(chosen_slot, 1.0) * LOADER_CENTER_DIST_M, 0.0)
                        form_x, form_y, form_yaw = slot_formation_pose(
                            (hx, hy, hyaw), chosen_slot,
                            center_dist_m=LOADER_CENTER_DIST_M,
                            rel_yaw=float(lst['rel_yaw'] or 0.0),
                        )
                        lst['mode'] = 'RETURNING'
                        lst['route'] = build_loader_return_route(
                            (hx, hy), (form_x, form_y, form_yaw), (dock_xy[0], dock_xy[1], dock_yaw_rad),
                            other_loader_xy=other_active_xy,
                        )
                        lst['wp_idx'] = 0
                        if bridge is not None:
                            bridge.publish_exchange_status(chosen_slot, 'RETURNING')
                            new_crate_id = (
                                ys_driver._loader_crate.get(lid)
                                if ys_driver is not None
                                else f'crate_{lid}_{int(time.time())}'
                            )
                            old_crate_id = lst.get('mission_old_crate') or f'crate_{lid}_prev'
                            if new_crate_id == old_crate_id:
                                new_crate_id = f'{old_crate_id}_new_{int(time.time()) % 10000}'
                            dock_err = lst.get('last_dock_err') or (None, None, None)
                            dur_s = (
                                max(0.0, time.monotonic() - float(lst['mission_start_t']))
                                if lst.get('mission_start_t') is not None
                                else 0.0
                            )
                            bridge.publish_exchange_event({
                                'event': 'EXCHANGE_RESULT',
                                'robot_id': f'loader_{lid}',
                                'departed_slot': lst['departed_slot'],
                                'assigned_slot': chosen_slot,
                                'formation_position': 'FRONT' if chosen_slot == 'front' else 'REAR',
                                'exit_direction': int(lst.get('mission_exit_dir', 1)),
                                'crate_id': str(old_crate_id),
                                'new_crate_id': str(new_crate_id),
                                'station_id': 'y_station_01',
                                'success': True,
                                'status': 'SUCCESS',
                                'retry_count': 0,
                                'duration_sec': round(dur_s, 3),
                                'travel_distance_m': 12.0 if int(lst.get('mission_exit_dir', 1)) > 0 else 6.0,
                                'docking_error_x_m': round(dock_err[0], 5) if dock_err[0] is not None else None,
                                'docking_error_y_m': round(dock_err[1], 5) if dock_err[1] is not None else None,
                                'docking_error_yaw_rad': round(dock_err[2], 5) if dock_err[2] is not None else None,
                                'final_transfer_phase': 'EMPTY_LOCKED',
                                'stamp_ns': time.time_ns(),
                            })
                        wp_str = ' -> '.join(f'{w.label}({w.x:.1f},{w.y:.1f})' for w in lst['route'])
                        swap_note = (
                            f' [동적 슬롯 재배정: {lst["departed_slot"]}->{chosen_slot}]'
                            if lst['departed_slot'] != chosen_slot else ''
                        )
                        print(
                            f'[run_full_cycle_sim] [{lid}] 새 상자 적재 완료 -> '
                            f'슬롯({chosen_slot}) 복귀{swap_note}: {wp_str}'
                        )
                else:  # RETURNING
                    if lst['wp_idx'] == len(lst['route']) - 1:
                        last_wp = lst['route'][-1]
                        cur_wp = type(last_wp)(
                            form_x, form_y, form_yaw,
                            align_yaw=True, pos_tol=0.05, yaw_tol=0.07, label=last_wp.label,
                        )
                    else:
                        cur_wp = lst['route'][lst['wp_idx']]
                    wp_v = 0.35 if cur_wp.label in ('undock_back', 'formation_slot') else 0.50
                    wp_w = 0.60
                    v_cmd, w_cmd, arrived = follow_waypoint_cmd(
                        lx, ly, lyaw, cur_wp, max_v=wp_v, max_w=wp_w
                    )
                    if arrived and (cur_wp.align_yaw or cur_wp.label in ('undock_back', 'formation_slot')):
                        v_cmd, w_cmd = 0.0, 0.0
                        if lin_spd_now < 0.015 and ang_spd_now < 0.03:
                            lst['wp_settle_t'] += sim_dt
                        else:
                            lst['wp_settle_t'] = 0.0
                        if lst['wp_settle_t'] < 0.20:
                            arrived = False
                    elif not arrived:
                        lst['wp_settle_t'] = 0.0
                    if arrived:
                        lst['wp_settle_t'] = 0.0
                        print(
                            f'[run_full_cycle_sim] [{lid}] 복귀 경유 ({lst["wp_idx"] + 1}/{len(lst["route"])}): '
                            f'{cur_wp.label} ({cur_wp.x:.2f}, {cur_wp.y:.2f})'
                        )
                        if cur_wp.label in STATION_LOCK_RELEASE_LABELS and station_dock_owner == lid:
                            station_dock_owner = None
                            print(
                                f'[Traffic] [{lid}] Y-스테이션 남측 탈출 차선({cur_wp.label}) 통과 -> 도킹 락 해제'
                            )
                        lst['wp_idx'] += 1
                        if lst['wp_idx'] >= len(lst['route']):
                            done_slot = lst['assigned_slot'] or lst['departed_slot'] or lid
                            lst['mode'] = 'FORMATION'
                            lst['route'] = []
                            lst['wp_idx'] = 0
                            lst['pending_done_slot'] = done_slot
                            lst['pending_done_since_t'] = behavior_now()
                            if station_dock_owner == lid:
                                station_dock_owner = None
                            print(
                                f'[run_full_cycle_sim] [{lid}] 슬롯({done_slot}) 복귀 경로 도착 -> 정위치 정렬 확인 후 DONE 대기'
                            )

                if bridge is not None:
                    db_state_map = {
                        'FORMATION': 'FOLLOW',
                        'TO_STATION': 'WAIT_STATION' if lst['waiting_for_dock'] else 'GO_STATION',
                        'DOCKING': 'DOCK',
                        'EXCHANGING': 'TRANSFER',
                        'RETURNING': 'RETURN',
                    }
                    db_st = db_state_map.get(lst['mode'], 'FOLLOW')
                    if db_st != lst['last_db_state']:
                        lst['last_db_state'] = db_st
                        cur_crate = (
                            ys_driver._loader_crate.get(lid) if ys_driver is not None else f'crate_{lid}_init'
                        )
                        bridge.publish_exchange_event({
                            'event': 'ROBOT_STATUS',
                            'robot_id': f'loader_{lid}',
                            'robot_type': 'MiR250_LOADER',
                            'assigned_slot': lst['assigned_slot'],
                            'formation_position': (
                                'FRONT' if lst['assigned_slot'] == 'front'
                                else ('REAR' if lst['assigned_slot'] == 'back' else None)
                            ),
                            'state': db_st,
                            'pose': {'x': round(lx, 4), 'y': round(ly, 4), 'yaw': round(lyaw, 4)},
                            'stopped': bool(lin_spd_now < 0.02 and ang_spd_now < 0.03),
                            'motion_locked': bool(lst['mode'] in ('DOCKING', 'EXCHANGING')),
                            'arm_clear': True,
                            'healthy': True,
                            'comm_ok': True,
                            'active_crate_id': str(cur_crate) if cur_crate else None,
                            'stamp_ns': time.time_ns(),
                        })
                    now_nav_mono = time.monotonic()
                    if (now_nav_mono - float(lst['last_odom_pub_t'])) >= 0.05:
                        lst['last_odom_pub_t'] = now_nav_mono
                        bridge.publish_loader_odom(lid, lx, ly, lyaw, lin_spd_now, ang_spd_now)
                    if (now_nav_mono - float(lst['last_nav_log_t'])) >= 1.0:
                        lst['last_nav_log_t'] = now_nav_mono
                        nav_lbl = 'LOADER_WAIT_STATION' if (lst['mode'] == 'TO_STATION' and lst['waiting_for_dock']) else f'LOADER_{lst["mode"]}'
                        bridge.publish_exchange_event({
                            'event': 'LOADER_NAV',
                            'robot_id': f'loader_{lid}',
                            'x': round(lx, 4),
                            'y': round(ly, 4),
                            'yaw': round(lyaw, 4),
                            'linear_vel': round(lin_spd_now, 4),
                            'nav_state_code': nav_lbl,
                            'stamp_ns': time.time_ns(),
                        })

                # 실시간 다중 로봇 교통 관제(우선순위 양보/감속/비상정지)
                other_snapshots = [
                    (oid, loaders[oid]['mode'], _active_wp_label(loaders[oid]), loader_poses[oid])
                    for oid in loader_poses
                    if oid != lid
                ]
                td = apply_loader_traffic_control(
                    lid, lst['mode'], _active_wp_label(lst),
                    (lx, ly, lyaw), v_cmd, w_cmd,
                    other_snapshots,
                    harvester_pose=(hx, hy, hyaw),
                    station_dock_owner=station_dock_owner,
                )
                v_cmd, w_cmd = td.v_cmd, td.w_cmd
                # 상호 정지(데드락) 자동 탈출: 두 대가 1.2s 이상 동시에 막히면 하위 우선순위 차량이 1.4s 후진 양보
                if lst['backup_rescue_t'] > 0.0:
                    v_cmd, w_cmd = -0.24, 0.0
                    lst['backup_rescue_t'] = max(0.0, lst['backup_rescue_t'] - sim_dt)
                    lst['traffic_stall_t'] = 0.0
                elif td.action in ('YIELD_STOP', 'EMERGENCY_STOP') and td.blocker_id in loaders:
                    lst['traffic_stall_t'] += sim_dt
                    other_st = loaders[td.blocker_id]
                    if (
                        lst['traffic_stall_t'] >= 1.2
                        and other_st['last_traffic_action'] in ('YIELD_STOP', 'EMERGENCY_STOP')
                        and other_st['traffic_stall_t'] >= 1.0
                    ):
                        my_p = traffic_priority(lid, lst['mode'], _active_wp_label(lst), station_dock_owner)
                        ot_p = traffic_priority(
                            td.blocker_id, other_st['mode'], _active_wp_label(other_st), station_dock_owner
                        )
                        if my_p < ot_p:
                            lst['backup_rescue_t'] = 1.4
                            lst['traffic_stall_t'] = 0.0
                            v_cmd, w_cmd = -0.24, 0.0
                            print(
                                f'[Traffic] [{lid}] 교차 상호 정지 감지(상대={td.blocker_id}) -> '
                                '1.4s 자동 후진 양보로 통로 개방'
                            )
                else:
                    lst['traffic_stall_t'] = 0.0
                if td.action != lst['last_traffic_action']:
                    if td.action == 'GO':
                        print(f'[Traffic] [{lid}/{lst["mode"]}] 전방 해제 -> 주행 재개')
                    else:
                        print(
                            f'[Traffic] [{lid}/{lst["mode"]}] {td.action} '
                            f'(상대={td.blocker_id}, 거리={td.min_dist_m:.2f}m)'
                        )
                    lst['last_traffic_action'] = td.action

                # 팀원 DriveLeg/TurnInPlace 방식 가감속 제한:
                # 가속은 부드럽게(0.5 m/s², 1.2 rad/s²) 올려 캐스터·상자 흔들림을 막고, 감속/정지는 즉시 반응해 오버슈트 차단
                if lst['mode'] in ('EXCHANGING', 'DOCKING'):
                    v_out, w_out = v_cmd, w_cmd
                else:
                    braking_v = abs(v_cmd) <= abs(lst['prev_v']) or (v_cmd * lst['prev_v'] < 0.0)
                    if braking_v:
                        v_out = v_cmd
                    else:
                        max_dv = 0.50 * sim_dt
                        v_out = lst['prev_v'] + max(-max_dv, min(max_dv, v_cmd - lst['prev_v']))
                    braking_w = abs(w_cmd) <= abs(lst['prev_w']) or (w_cmd * lst['prev_w'] < 0.0)
                    if braking_w:
                        w_out = w_cmd
                    else:
                        max_dw = 1.20 * sim_dt
                        w_out = lst['prev_w'] + max(-max_dw, min(max_dw, w_cmd - lst['prev_w']))
                lst['prev_v'], lst['prev_w'] = v_out, w_out

                wl = (v_out - w_out * LOADER_WHEEL_BASE_M * 0.5) / LOADER_WHEEL_RADIUS_M
                wr = (v_out + w_out * LOADER_WHEEL_BASE_M * 0.5) / LOADER_WHEEL_RADIUS_M
                # 교환 중에는 도킹 직후 바퀴 각도를 P-브레이크로 고정해 교환 동안 차체 밀림 차단
                if lst['mode'] == 'EXCHANGING' and lst['hold_wheel_pos'] is not None:
                    try:
                        q_cur = lst['art'].get_joint_positions(joint_indices=lst['wheel_indices'])
                        q0_l, q0_r = lst['hold_wheel_pos']
                        wl = max(-1.5, min(1.5, -10.0 * (float(q_cur[0][0]) - q0_l)))
                        wr = max(-1.5, min(1.5, -10.0 * (float(q_cur[0][1]) - q0_r)))
                    except Exception:
                        wl, wr = 0.0, 0.0
                try:
                    lst['art'].set_joint_velocity_targets(
                        np.array([[wl, wr]], dtype=np.float32),
                        joint_indices=lst['wheel_indices'],
                    )
                except Exception:
                    phys_invalidated = True
                    break

                if (abs(v_cmd) > 0.02 or abs(w_cmd) > 0.05) and (now_mono - lst['last_log_t']) >= 1.5:
                    lst['last_log_t'] = now_mono
                    if lst['mode'] in ('TO_STATION', 'RETURNING') and lst['route'] and lst['wp_idx'] < len(lst['route']):
                        log_gx, log_gy = lst['route'][lst['wp_idx']].x, lst['route'][lst['wp_idx']].y
                        log_tag = f'{lid}/{lst["mode"]}:{lst["route"][lst["wp_idx"]].label}'
                    else:
                        log_gx, log_gy = form_x, form_y
                        log_tag = f'{lid}/{lst["mode"]}'
                    print(
                        f'[Loader {log_tag}] H=({hx:.2f},{hy:.2f},{math.degrees(hyaw):.0f}°) '
                        f'L=({lx:.2f},{ly:.2f},{math.degrees(lyaw):.0f}°) '
                        f'goal=({log_gx:.2f},{log_gy:.2f}) v={v_cmd:+.2f} w={w_cmd:+.2f}'
                    )
            if phys_invalidated:
                _invalidate_physics_handles()
                continue

        # Fallback timer when a requested loader has no physical articulation in the stage
        if bridge is not None:
            for lid in ('front', 'back'):
                has_art = lid in loaders and loaders[lid]['art'] is not None
                if (not has_art) and bridge.exchange_requests.get(lid):
                    if fallback_exch_timers[lid] is None:
                        fallback_exch_timers[lid] = behavior_now()
                        bridge.publish_exchange_status(lid, 'DEPARTING')
                    elif behavior_now() - fallback_exch_timers[lid] >= 3.0:
                        bridge.publish_exchange_status(lid, 'DONE')
                        bridge.exchange_requests[lid] = False
                        fallback_exch_timers[lid] = None

    if bridge is not None:
        bridge.close()
    app.close()


if __name__ == '__main__':
    main()
