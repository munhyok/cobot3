"""MiR250 + 아웃리거 + 4베드 클러스터 딸기 + 적재 로봇(Y-스테이션 교환) 풀 사이클 Isaac Sim 실행기.

기능:
  1. `world/longbed_mir250_integration.usda` 로드 (30프레임 warmup으로 OmniGraph 크래시 방지)
  2. `PlantVariantCutter` (`dynamic_split` + V-홈 포획 절단 + 절단 전 중력 OFF)
  3. MiR250 물리 아웃리거 4개(`outrigger_FL/FR/RL/RR_joint`) 자동 전개(정지 시 -0.004 m) / 수납(주행 시 +0.055 m)
  4. `/sim/state` (Play/Pause/Stop) 발행 및 `/sim/exchange_cmd` <-> `/sim/exchange_status` 적재 로봇 교환 브리지

실행 (ROS 미소스 터미널):
    cd /home/ubuntu/cobot3
    env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
      ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
      ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
      LD_LIBRARY_PATH=/home/ubuntu/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib \
      ~/isaacsim/python.sh ros_ws/src/integration/integration_v2/tools/run_full_cycle_sim.py --cut-zones all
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
    if abs(ex_body) <= pos_tol and abs(ey_body) <= 0.12:
        if abs(e_yaw) <= yaw_tol:
            return 0.0, 0.0, True
        w_cap = min(max_w, 0.85)
        w_mag = min(w_cap, max(0.18, 2.0 * abs(e_yaw)))
        return 0.0, (w_mag if e_yaw >= 0.0 else -w_mag), False

    # If still laterally far while longitudinally close, nudge slightly so diff-drive can correct y
    if abs(ex_body) <= pos_tol and abs(ey_body) > 0.12:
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
    p.add_argument('--usd', default=str(REPO_DIR / 'world' / 'integration' / 'final_test.usd'))
    p.add_argument('--zones', default=str(PKG_DIR / 'config' / 'zones_mir250_4bed.yaml'))
    p.add_argument('--cut-zones', nargs='+', default=['aisle1_z1', 'aisle1_z2'],
                   help='절단 물리를 적용할 구역 목록 (전체는 all)')
    p.add_argument('--reach', type=float, default=1.05, help='m0609_base 도달 반경 (m)')
    p.add_argument('--cut-angle', type=float, default=1.130)
    p.add_argument('--stem-flexibility', default='medium', choices=['medium', 'soft'])
    p.add_argument('--warmup-updates', type=int, default=30)
    p.add_argument('--headless', action='store_true')
    p.add_argument('--no-play', action='store_true')
    p.add_argument('--no-sim-state', action='store_true')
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
    return p.parse_args(argv)


class FullCycleRosBridge:
    """`/sim/state` 발행 + `/cmd_vel` 감시(아웃리거 자동 전개/수납) + `/sim/exchange_cmd` 브리지."""

    def __init__(self) -> None:
        self._ok = False
        self._last_state = None
        self._last_t = 0.0
        self._last_moving_t: Optional[float] = None
        self.exchange_requests: dict[str, bool] = {'front': False, 'back': False}
        self.front_goal: Optional[tuple[float, float, float]] = None
        self._cut_seq = 0
        try:
            import rclpy
            from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import JointState
            from std_msgs.msg import Bool, String
            from tf2_msgs.msg import TFMessage
        except ImportError as exc:
            print(f'[run_full_cycle_sim] ROS 브리지 비활성 (rclpy 없음: {exc})')
            return
        if not rclpy.ok():
            rclpy.init()
        self._rclpy = rclpy
        self._Bool = Bool
        self._String = String
        self._JointState = JointState
        self._TFMessage = TFMessage
        self._TransformStamped = TransformStamped
        self._node = rclpy.create_node('isaac_full_cycle_bridge')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state_pub = self._node.create_publisher(String, '/sim/state', latched)
        self._exch_pub = self._node.create_publisher(String, '/sim/exchange_status', 10)
        self._cut_pub = self._node.create_publisher(String, '/sim/cut_event', 10)
        self._cut_en_pub = self._node.create_publisher(Bool, '/sim/cut_feedback_enabled', latched)
        self._cut_en_pub.publish(Bool(data=True))
        self._joint_pub = self._node.create_publisher(JointState, '/joint_states', 10)
        self._tf_pub = self._node.create_publisher(TFMessage, '/tf', 10)
        self._node.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self._node.create_subscription(String, '/sim/exchange_cmd', self._on_exchange_cmd, 10)
        self._node.create_subscription(PoseStamped, '/loader/formation_goal', self._on_loader_goal, latched)
        self._node.create_subscription(PoseStamped, '/loader/front/formation_goal', self._on_loader_goal, latched)
        self._ok = True
        print('[run_full_cycle_sim] ROS 브리지 시작 (/sim/state, /sim/cut_event, /joint_states, /tf, /loader/front/formation_goal, /cmd_vel->아웃리거, /sim/exchange_cmd)')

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
        msg.header.stamp = self._node.get_clock().now().to_msg()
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
        tf = self._TransformStamped()
        tf.header.stamp = self._node.get_clock().now().to_msg()
        tf.header.frame_id = 'm0609_base'
        tf.child_frame_id = 'camera_color_optical_frame'
        tf.transform.translation.x = float(t[0])
        tf.transform.translation.y = float(t[1])
        tf.transform.translation.z = float(t[2])
        tf.transform.rotation.x = float(im[0])
        tf.transform.rotation.y = float(im[1])
        tf.transform.rotation.z = float(im[2])
        tf.transform.rotation.w = float(q.GetReal())
        self._tf_pub.publish(self._TFMessage(transforms=[tf]))

    def _on_cmd_vel(self, msg) -> None:
        if abs(msg.linear.x) > 0.01 or abs(msg.linear.y) > 0.01 or abs(msg.angular.z) > 0.01:
            self._last_moving_t = time.monotonic()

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
        return (time.monotonic() - self._last_moving_t) >= OUTRIGGER_STOP_DELAY_S

    def publish_exchange_status(self, loader_id: str, status: str) -> None:
        if self._ok:
            self._exch_pub.publish(self._String(data=f'{loader_id}:{status}'))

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
            '  ~/isaacsim/python.sh ros_ws/src/integration/integration_v2/tools/build_mir250_world.py'
        )
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless})

    import carb.settings
    import numpy as np
    import omni.timeline
    import omni.usd
    from isaacsim.core.prims import Articulation, SingleRigidPrim
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

    from integration_v2.loader_route_planner import (
        build_loader_return_route,
        build_loader_to_station_route,
        follow_waypoint_cmd,
    )
    from integration_v2.y_station_conveyor_driver import YStationConveyorDriver
    from integration_v2.zone_config import load_zone_plan
    from ros2_bridge_setup import enable_ros2_bridge_extension

    # Optional precision docking controller from world/y_station/docking.py
    docking_mod = None
    _ys_dir = str((REPO_DIR / 'world' / 'y_station').resolve())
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
    xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())

    def _discover_stage_yinfo() -> Optional[dict]:
        """_info.json 없는 통합 USD(예: world/integration/final_test.usd)에서 Y-스테이션·듀얼 로더·상자를 자동 탐색한다."""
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
            empty_box_usd = (REPO_DIR / 'world' / 'box' / 'harvest_box_empty.usd').resolve()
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

    bridge = None if args.no_sim_state else FullCycleRosBridge()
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
        }
        for lid, spec in loader_specs.items()
    }
    ys_driver: Optional[YStationConveyorDriver] = None
    if yinfo_loaded is not None and stage.GetPrimAtPath('/World/YStation').IsValid():
        try:
            ys_driver = YStationConveyorDriver(stage, yinfo_loaded, REPO_DIR)
            print('[run_full_cycle_sim] Y-스테이션 물리 컨베이어 드라이버 활성화 완료 (실제 벨트·피벗·잠금 구동)')
        except Exception as _ys_exc:
            print(f'[run_full_cycle_sim] Y-스테이션 물리 드라이버 비활성({_ys_exc}) -> 타이머 폴백')
    station_dock_owner: Optional[str] = None
    fallback_exch_timers: dict[str, Optional[float]] = {'front': None, 'back': None}
    prev_sim_t: Optional[float] = None

    def _invalidate_physics_handles() -> None:
        nonlocal outrigger_art, outrigger_deployed, harvester_chassis_rb
        outrigger_art = None
        outrigger_deployed = None
        harvester_chassis_rb = None
        for st in loaders.values():
            st['art'] = None
            st['chassis_rb'] = None
        if ys_driver is not None:
            ys_driver.invalidate_handles()

    def _on_stop(_event):
        nonlocal station_dock_owner, prev_sim_t
        _invalidate_physics_handles()
        station_dock_owner = None
        prev_sim_t = None
        if ys_driver is not None:
            try:
                ys_driver.reset()
            except Exception:
                pass
        for st in loaders.values():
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
                bridge.publish_joint_states(
                    art_dof_names, outrigger_art.get_joint_positions(), outrigger_art.get_joint_velocities()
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
            ev = c.step(t)
            if ev is not None:
                print(f'[CUT t={ev.sim_time:.2f}s] q={ev.finger_rad:.3f}rad | {ev.detail}')
                if bridge is not None:
                    bridge.publish_cut_event(ev.sim_time, ev.finger_rad, ev.detail)
            if hold:
                newly = [p for p in c._cut_slots if p not in released]
                if newly:
                    run_cut_sim.set_fruit_gravity(stage, c, newly, enabled=True)
                    released.update(newly)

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
            for lid, lst in loaders.items():
                if lst['art'] is None:
                    continue
                try:
                    if lst['chassis_rb'] is not None:
                        lp_vec, lq_vec = lst['chassis_rb'].get_world_pose()
                        lx, ly, lyaw = float(lp_vec[0]), float(lp_vec[1]), _quat_wxyz_yaw(lq_vec)
                    else:
                        lp, lq = lst['art'].get_world_poses()
                        lx, ly, lyaw = float(lp[0][0]), float(lp[0][1]), _quat_wxyz_yaw(lq[0])
                except Exception:
                    phys_invalidated = True
                    break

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
                form_x = hx + ch * rx_off - sh * ry_off
                form_y = hy + sh * rx_off + ch * ry_off
                form_yaw = _wrap_angle(hyaw + float(lst['rel_yaw']))

                if bridge is not None and bridge.exchange_requests.get(lid) and lst['mode'] == 'FORMATION':
                    lst['mode'] = 'TO_STATION'
                    lst['route'] = build_loader_to_station_route(
                        (lx, ly), (hx, hy), (dock_xy[0], dock_xy[1], dock_yaw_rad)
                    )
                    lst['wp_idx'] = 0
                    lst['exch_timer'] = None
                    bridge.publish_exchange_status(lid, 'DEPARTING')
                    wp_str = ' -> '.join(f'{w.label}({w.x:.1f},{w.y:.1f})' for w in lst['route'])
                    route_kind = '+X 동측 우회 루프' if lx >= hx else '-X 서측 직행'
                    print(f'[run_full_cycle_sim] 적재 로봇 [{lid}]: 상자 FULL -> {route_kind} 출발: {wp_str}')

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
                        lid == 'front'
                        and bridge is not None
                        and bridge.front_goal is not None
                        and math.hypot(form_x - bridge.front_goal[0], form_y - bridge.front_goal[1]) > 0.25
                    ):
                        gx, gy, gyaw = bridge.front_goal
                    else:
                        gx, gy, gyaw = form_x, form_y, form_yaw
                    v_cmd, w_cmd, _ = _diff_drive_to_pose(
                        lx, ly, lyaw, gx, gy, gyaw,
                        pos_tol=0.03, yaw_tol=0.020, max_v=0.50, max_w=0.60,
                    )
                elif mode == 'TO_STATION':
                    cur_wp = lst['route'][lst['wp_idx']]
                    # Single-dock arbitration: wait safely before entering dock_approach if other loader owns dock
                    if cur_wp.label in ('dock_approach', 'dock_final') and station_dock_owner not in (None, lid):
                        v_cmd, w_cmd, arrived = 0.0, 0.0, False
                    else:
                        if cur_wp.label in ('dock_approach', 'dock_final'):
                            station_dock_owner = lid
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
                                tol_xy=0.006,
                                tol_yaw=math.radians(0.8),
                                v_max=0.30,
                                v_creep=0.010,
                                k_v=1.8,
                                k_lat=3.5,
                                k_head=3.5,
                                slope_max=0.40,
                                w_max=0.75,
                                align_dist=0.25,
                                stop_ahead=0.001,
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
                                bridge.publish_exchange_status(lid, 'DOCKING')
                            print(f'[run_full_cycle_sim] [{lid}] Y-스테이션 1회 직진 도킹 시작 (±6 mm, ±0.8°, 0.30 m/s)')
                        elif lst['wp_idx'] >= len(lst['route']):
                            lst['mode'] = 'EXCHANGING'
                            lst['exch_timer'] = time.monotonic()
                            if ys_driver is not None:
                                started, _why = ys_driver.start_exchange(lid)
                                lst['exch_phys_active'] = started
                            else:
                                lst['exch_phys_active'] = False
                            if bridge is not None:
                                bridge.publish_exchange_status(lid, 'EXCHANGING')
                            print(f'[run_full_cycle_sim] [{lid}] Y-스테이션 도킹 완료 -> 상자 교환 중')
                elif mode == 'DOCKING':
                    dc = lst['dock_ctrl']
                    if dc is None or docking_mod is None or ys_driver is None:
                        lst['mode'] = 'EXCHANGING'
                        lst['exch_timer'] = time.monotonic()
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
                            lst['exch_timer'] = time.monotonic()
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
                                bridge.publish_exchange_status(lid, 'EXCHANGING')
                elif mode == 'EXCHANGING':
                    v_cmd, w_cmd = 0.0, 0.0
                    exch_done = False
                    if lst['exch_phys_active'] and ys_driver is not None:
                        exch_done, _ok, _summary = ys_driver.step_exchange(sim_dt)
                    elif lst['exch_timer'] is not None and (time.monotonic() - lst['exch_timer']) >= 2.5:
                        exch_done = True
                    if exch_done:
                        lst['exch_phys_active'] = False
                        lst['hold_wheel_pos'] = None
                        lst['mode'] = 'RETURNING'
                        lst['route'] = build_loader_return_route(
                            (hx, hy), (form_x, form_y, form_yaw), (dock_xy[0], dock_xy[1], dock_yaw_rad)
                        )
                        lst['wp_idx'] = 0
                        if bridge is not None:
                            bridge.publish_exchange_status(lid, 'RETURNING')
                        wp_str = ' -> '.join(f'{w.label}({w.x:.1f},{w.y:.1f})' for w in lst['route'])
                        print(f'[run_full_cycle_sim] [{lid}] 새 상자 적재 완료 -> 편대 복귀: {wp_str}')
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
                        if cur_wp.label in ('undock_back', 'west_clear_station') and station_dock_owner == lid:
                            station_dock_owner = None
                        lst['wp_idx'] += 1
                        if lst['wp_idx'] >= len(lst['route']):
                            lst['mode'] = 'FORMATION'
                            lst['route'] = []
                            lst['wp_idx'] = 0
                            if station_dock_owner == lid:
                                station_dock_owner = None
                            if bridge is not None:
                                if lid == 'front':
                                    bridge.front_goal = None
                                bridge.publish_exchange_status(lid, 'DONE')
                                bridge.exchange_requests[lid] = False
                            print(f'[run_full_cycle_sim] [{lid}] 편대 복귀 완료 -> 교대 적재 대기')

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
                        fallback_exch_timers[lid] = time.monotonic()
                        bridge.publish_exchange_status(lid, 'DEPARTING')
                    elif time.monotonic() - fallback_exch_timers[lid] >= 3.0:
                        bridge.publish_exchange_status(lid, 'DONE')
                        bridge.exchange_requests[lid] = False
                        fallback_exch_timers[lid] = None

    if bridge is not None:
        bridge.close()
    app.close()


if __name__ == '__main__':
    main()
