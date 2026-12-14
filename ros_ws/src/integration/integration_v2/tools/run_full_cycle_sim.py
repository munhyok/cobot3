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
LOADER_WHEEL_BASE_M = 0.40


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
    pos_tol: float = 0.035,
    yaw_tol: float = 0.05,
    max_v: float = 0.35,
    max_w: float = 0.85,
) -> tuple[float, float, bool]:
    """Compute differential-drive (v, w) to reach (goal_x, goal_y, goal_yaw) smoothly (supports reverse)."""
    dx, dy = goal_x - cur_x, goal_y - cur_y
    dist = math.hypot(dx, dy)
    e_yaw = _wrap_angle(goal_yaw - cur_yaw)
    if dist <= pos_tol and abs(e_yaw) <= yaw_tol:
        return 0.0, 0.0, True

    c, s = math.cos(cur_yaw), math.sin(cur_yaw)
    ex_body = c * dx + s * dy
    ey_body = -s * dx + c * dy

    if dist <= pos_tol:
        v = 0.0
        w = max(-max_w, min(max_w, 1.8 * e_yaw))
        return v, w, False

    v = max(-max_v, min(max_v, 1.1 * ex_body))
    dir_sign = 1.0 if ex_body >= -0.02 else -1.0
    w = max(-max_w, min(max_w, 1.6 * e_yaw + 1.4 * ey_body * dir_sign))
    return v, w, False


def parse_args(argv=None):
    p = argparse.ArgumentParser(description='MiR250 / 1m_ystation 아웃리거 + 클러스터 딸기 + 적재 교환 풀 사이클 시뮬레이터')
    p.add_argument('--preset', choices=['mir250', '1m_ystation'], default='mir250',
                   help='실행 월드 프리셋: mir250(4베드 1.30m) 또는 1m_ystation(0.88m 좁은 통로 + Y-스테이션)')
    p.add_argument('--usd', default=None)
    p.add_argument('--zones', default=None)
    p.add_argument('--cut-zones', nargs='+', default=None,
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
                   help='기본 경량 RTX 설정 대신 풀 RTX(반사/간접광/AO) 사용')
    args = p.parse_args(argv)
    if args.preset == '1m_ystation':
        args.usd = args.usd or str(REPO_DIR / 'world' / '1m_test_v2_ystation_integration.usda')
        args.zones = args.zones or str(PKG_DIR / 'config' / 'zones_1m_ystation.yaml')
        args.cut_zones = args.cut_zones or ['aisle0_z1', 'aisle0_z2']
    else:
        args.usd = args.usd or str(REPO_DIR / 'world' / 'longbed_mir250_integration.usda')
        args.zones = args.zones or str(PKG_DIR / 'config' / 'zones_mir250_4bed.yaml')
        args.cut_zones = args.cut_zones or ['aisle1_z1', 'aisle1_z2']
    return args


class FullCycleRosBridge:
    """`/sim/state` 발행 + `/cmd_vel` 감시(아웃리거 자동 전개/수납) + `/sim/exchange_cmd` 브리지."""

    def __init__(self) -> None:
        self._ok = False
        self._last_state = None
        self._last_t = 0.0
        self._last_moving_t: Optional[float] = None
        self.exchange_requested = False
        self.loader_goal: Optional[tuple[float, float, float]] = None
        try:
            import rclpy
            from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import JointState
            from std_msgs.msg import String
            from tf2_msgs.msg import TFMessage
        except ImportError as exc:
            print(f'[run_full_cycle_sim] ROS 브리지 비활성 (rclpy 없음: {exc})')
            return
        if not rclpy.ok():
            rclpy.init()
        self._rclpy = rclpy
        self._String = String
        self._JointState = JointState
        self._TFMessage = TFMessage
        self._TransformStamped = TransformStamped
        self._node = rclpy.create_node('isaac_full_cycle_bridge')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._state_pub = self._node.create_publisher(String, '/sim/state', latched)
        self._exch_pub = self._node.create_publisher(String, '/sim/exchange_status', 10)
        self._joint_pub = self._node.create_publisher(JointState, '/joint_states', 10)
        self._tf_pub = self._node.create_publisher(TFMessage, '/tf', 10)
        self._node.create_subscription(Twist, '/cmd_vel', self._on_cmd_vel, 10)
        self._node.create_subscription(String, '/sim/exchange_cmd', self._on_exchange_cmd, 10)
        self._node.create_subscription(PoseStamped, '/loader/formation_goal', self._on_loader_goal, latched)
        self._ok = True
        print('[run_full_cycle_sim] ROS 브리지 시작 (/sim/state, /joint_states, /tf, /loader/formation_goal, /cmd_vel->아웃리거, /sim/exchange_cmd)')

    def _on_loader_goal(self, msg) -> None:
        p = msg.pose.position
        o = msg.pose.orientation
        yaw = math.atan2(2.0 * (o.w * o.z + o.x * o.y), 1.0 - 2.0 * (o.y * o.y + o.z * o.z))
        self.loader_goal = (float(p.x), float(p.y), float(yaw))
        print(
            f'[run_full_cycle_sim] 적재 로봇 선행 목표 수신: '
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
        if msg.data.strip().upper() == 'START_EXCHANGE':
            self.exchange_requested = True

    @property
    def is_stationary(self) -> bool:
        if self._last_moving_t is None:
            return True
        return (time.monotonic() - self._last_moving_t) >= OUTRIGGER_STOP_DELAY_S

    def publish_exchange_status(self, status: str) -> None:
        if self._ok:
            self._exch_pub.publish(self._String(data=status))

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
    from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

    from integration_v2.zone_config import load_zone_plan
    from ros2_bridge_setup import enable_ros2_bridge_extension

    if not args.full_rtx:
        s = carb.settings.get_settings()
        for key, val in (
            ('/rtx/reflections/enabled', False),
            ('/rtx/indirectDiffuse/enabled', False),
            ('/rtx/ambientOcclusion/enabled', False),
            ('/rtx/translucency/enabled', False),
            ('/rtx/directLighting/sampledLighting/enabled', False),
        ):
            s.set(key, val)
        print('[run_full_cycle_sim] 경량 RTX 렌더링 활성화 (반사/간접광/AO OFF, --full-rtx로 해제 가능)')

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
    cam_opt_prim = stage.GetPrimAtPath(
        '/World/M0609/angle_bracket/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color/camera_color_optical_frame'
    )
    xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())

    # Place loader robot (/World/Robot + crate) facing the harvesting MiR250 at ~8 cm bumper gap
    info_path = usd_path.with_name(usd_path.stem + '_info.json')
    if info_path.is_file() and art_prim_path is not None:
        try:
            yinfo = json.loads(info_path.read_text(encoding='utf-8'))
            robot_root = yinfo.get('robot', {}).get('root', '/World/Robot')
            if stage.GetPrimAtPath(robot_root).IsValid():
                xform_cache.Clear()
                hm = xform_cache.GetLocalToWorldTransform(stage.GetPrimAtPath(art_prim_path))
                ht = hm.ExtractTranslation()
                hyaw = math.atan2(float(hm[0][1]), float(hm[0][0]))
                # Nova Carter (1m_ystation, front=0.14m) uses 0.78m spacing; MiR250 (front=0.40m) uses 0.98m spacing
                center_dist = 0.78 if args.preset == '1m_ystation' else LOADER_CENTER_DIST_M
                lx = float(ht[0]) + center_dist * math.cos(hyaw)
                ly = float(ht[1]) + center_dist * math.sin(hyaw)
                lyaw_rad = hyaw
                bx, by, byaw = yinfo['robot']['base_docked']
                d_rad = lyaw_rad - float(byaw)
                cd, sd = math.cos(d_rad), math.sin(d_rad)
                for ppath in (yinfo['robot']['root'], yinfo['crates'][yinfo['full_on_robot']]):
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
                print(
                    f'[run_full_cycle_sim] 적재 로봇(/World/Robot + 상자) 배치 완료: '
                    f'({lx:.2f}, {ly:.2f}), yaw={math.degrees(lyaw_rad):.1f}deg (수확 로봇 앞 18 cm 정방향 편대)'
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

    # Cache plant world (x, y) for arm-centered radius culling (render + physics bubble)
    xform_cache.Clear()
    plant_visuals: list[tuple[object, float, float, str]] = []
    farm_prim = stage.GetPrimAtPath('/World/Farm')
    if farm_prim and farm_prim.IsValid():
        for row in farm_prim.GetChildren():
            pv2 = row.GetChild('PlantsV2')
            if not pv2 or not pv2.IsValid():
                continue
            for pl in pv2.GetChildren():
                sb = pl.GetChild('Strawberry')
                if sb and sb.IsValid():
                    pt = xform_cache.GetLocalToWorldTransform(sb).ExtractTranslation()
                    plant_visuals.append((sb, float(pt[0]), float(pt[1]), str(sb.GetPath())))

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
    loader_art = None
    loader_wheel_indices: list[int] = []
    harvester_chassis_rb = None
    loader_chassis_rb = None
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
    loader_mir_prim_path = '/World/Robot/MiR250'
    loader_base_path = '/World/Robot/MiR250/base_link'
    dock_xy = (-4.8, 1.92)
    dock_yaw_rad = math.radians(-90.0)
    if info_path.is_file():
        try:
            _yi = json.loads(info_path.read_text(encoding='utf-8'))
            loader_mir_prim_path = _yi.get('robot', {}).get('mir_prim', loader_mir_prim_path)
            _bp = _yi.get('robot', {}).get('base_link')
            if _bp and stage.GetPrimAtPath(_bp).IsValid():
                loader_base_path = _bp
            _dp = _yi.get('station', {}).get('dock_pos')
            if _dp and len(_dp) >= 2:
                dock_xy = (float(_dp[0]), float(_dp[1]))
            dock_yaw_rad = math.radians(float(_yi.get('station', {}).get('dock_yaw_deg', -90.0)))
        except Exception:
            pass
    loader_mode = 'FORMATION'   # FORMATION | TO_STATION | EXCHANGING | RETURNING
    loader_rel_offset: Optional[tuple[float, float]] = None
    loader_rel_yaw: Optional[float] = None
    last_loader_log_t = 0.0
    exch_timer: Optional[float] = None

    def _on_stop(_event):
        nonlocal outrigger_art, outrigger_deployed, loader_art, loader_mode, exch_timer
        nonlocal loader_rel_offset, loader_rel_yaw, harvester_chassis_rb, loader_chassis_rb
        outrigger_art = None
        outrigger_deployed = None
        loader_art = None
        harvester_chassis_rb = None
        loader_chassis_rb = None
        loader_mode = 'FORMATION'
        loader_rel_offset = None
        loader_rel_yaw = None
        exch_timer = None
        if bridge is not None:
            bridge.loader_goal = None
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
                print(
                    f'[run_full_cycle_sim] 수확 로봇 Articulation 연동 완료: {art_prim_path} '
                    f'(dofs={len(art_dof_names)}, outrigger_indices={outrigger_indices})'
                )
            except Exception:
                pass

        if loader_art is None and stage.GetPrimAtPath(loader_mir_prim_path).IsValid():
            try:
                lart = Articulation(loader_mir_prim_path)
                lart.initialize()
                ldofs = list(lart.dof_names)
                l_idx = next((ldofs.index(n) for n in ldofs if 'left_wheel' in n), None)
                r_idx = next((ldofs.index(n) for n in ldofs if 'right_wheel' in n), None)
                if l_idx is not None and r_idx is not None:
                    loader_art = lart
                    loader_wheel_indices = [l_idx, r_idx]
                    if harvester_chassis_path is not None:
                        harvester_chassis_rb = SingleRigidPrim(harvester_chassis_path)
                        harvester_chassis_rb.initialize()
                    if stage.GetPrimAtPath(loader_base_path).IsValid():
                        loader_chassis_rb = SingleRigidPrim(loader_base_path)
                        loader_chassis_rb.initialize()
                    print(
                        f'[run_full_cycle_sim] 적재 로봇 자율주행 바퀴 연동 완료: {loader_mir_prim_path} '
                        f'(wheels=[{ldofs[l_idx]}, {ldofs[r_idx]}], '
                        f'H_chassis={harvester_chassis_path}, L_chassis={loader_base_path})'
                    )
            except Exception:
                pass

        # 1. Physical outrigger auto deploy/retract + /joint_states + camera TF
        if outrigger_art is not None and bridge is not None:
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
            if args.preset != '1m_ystation':
                bridge.publish_joint_states(
                    art_dof_names, outrigger_art.get_joint_positions(), outrigger_art.get_joint_velocities()
                )

        if bridge is not None and m0609_base_prim.IsValid() and cam_opt_prim.IsValid():
            xform_cache.Clear()
            m_base = xform_cache.GetLocalToWorldTransform(m0609_base_prim)
            m_cam = xform_cache.GetLocalToWorldTransform(cam_opt_prim)
            bt = m_base.ExtractTranslation()
            arm_xy = (float(bt[0]), float(bt[1]))
            if args.preset != '1m_ystation':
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
        ax, ay = arm_xy
        pr2 = args.phys_radius * args.phys_radius if args.phys_radius > 0 else float('inf')
        for c, px, py in cutter_xy:
            if (px - ax) ** 2 + (py - ay) ** 2 > pr2 and not c._cut_slots:
                continue
            ev = c.step(t)
            if ev is not None:
                print(f'[CUT t={ev.sim_time:.2f}s] q={ev.finger_rad:.3f}rad | {ev.detail}')
            if hold:
                newly = [p for p in c._cut_slots if p not in released]
                if newly:
                    run_cut_sim.set_fruit_gravity(stage, c, newly, enabled=True)
                    released.update(newly)

        # 3. Loader robot autonomous wheel driving (formation following + Y-station exchange shuttle)
        if loader_art is not None and outrigger_art is not None:
            if harvester_chassis_rb is not None:
                hp_vec, hq_vec = harvester_chassis_rb.get_world_pose()
                hx, hy, hyaw = float(hp_vec[0]), float(hp_vec[1]), _quat_wxyz_yaw(hq_vec)
            else:
                hp, hq = outrigger_art.get_world_poses()
                hx, hy, hyaw = float(hp[0][0]), float(hp[0][1]), _quat_wxyz_yaw(hq[0])
            if loader_chassis_rb is not None:
                lp_vec, lq_vec = loader_chassis_rb.get_world_pose()
                lx, ly, lyaw = float(lp_vec[0]), float(lp_vec[1]), _quat_wxyz_yaw(lq_vec)
            else:
                lp, lq = loader_art.get_world_poses()
                lx, ly, lyaw = float(lp[0][0]), float(lp[0][1]), _quat_wxyz_yaw(lq[0])

            # Auto-calibrate harvester->loader formation offset from actual startup poses
            # (immune to any 90/180 deg root-link mesh yaw offset on /World/MiR250)
            if loader_rel_offset is None:
                ch0, sh0 = math.cos(hyaw), math.sin(hyaw)
                dx0, dy0 = lx - hx, ly - hy
                loader_rel_offset = (ch0 * dx0 + sh0 * dy0, -sh0 * dx0 + ch0 * dy0)
                loader_rel_yaw = _wrap_angle(lyaw - hyaw)
                print(
                    f'[run_full_cycle_sim] 대형 오프셋 자동 보정: '
                    f'H=({hx:.2f},{hy:.2f},{math.degrees(hyaw):.1f}°) '
                    f'L=({lx:.2f},{ly:.2f},{math.degrees(lyaw):.1f}°) '
                    f'rel=({loader_rel_offset[0]:+.2f},{loader_rel_offset[1]:+.2f})'
                )

            ch, sh = math.cos(hyaw), math.sin(hyaw)
            rx_off, ry_off = loader_rel_offset
            form_x = hx + ch * rx_off - sh * ry_off
            form_y = hy + sh * rx_off + ch * ry_off
            form_yaw = _wrap_angle(hyaw + float(loader_rel_yaw))

            if bridge is not None and bridge.exchange_requested and loader_mode == 'FORMATION':
                loader_mode = 'TO_STATION'
                exch_timer = None
                bridge.publish_exchange_status('DEPARTING')
                print('[run_full_cycle_sim] 적재 로봇: 상자 FULL -> Y-스테이션으로 자율주행 출발')

            if loader_mode == 'FORMATION':
                # 선행 목표(/loader/formation_goal)가 있으면 그쪽으로 먼저 출발! 없으면 수확 로봇 앞 편대 유지
                if bridge is not None and bridge.loader_goal is not None:
                    gx, gy, gyaw = bridge.loader_goal
                else:
                    gx, gy, gyaw = form_x, form_y, form_yaw
                v_cmd, w_cmd, _ = _diff_drive_to_pose(
                    lx, ly, lyaw, gx, gy, gyaw,
                    pos_tol=0.03, yaw_tol=0.05, max_v=0.55, max_w=1.0,
                )
            elif loader_mode == 'TO_STATION':
                v_cmd, w_cmd, arrived = _diff_drive_to_pose(
                    lx, ly, lyaw, dock_xy[0], dock_xy[1], dock_yaw_rad,
                    pos_tol=0.08, yaw_tol=0.10, max_v=0.45,
                )
                if arrived:
                    loader_mode = 'EXCHANGING'
                    exch_timer = time.monotonic()
                    if bridge is not None:
                        bridge.publish_exchange_status('EXCHANGING')
                    print('[run_full_cycle_sim] 적재 로봇: Y-스테이션 도착 -> 상자 교환 중')
            elif loader_mode == 'EXCHANGING':
                v_cmd, w_cmd = 0.0, 0.0
                if exch_timer is not None and (time.monotonic() - exch_timer) >= 2.5:
                    loader_mode = 'RETURNING'
                    if bridge is not None:
                        bridge.publish_exchange_status('RETURNING')
                    print('[run_full_cycle_sim] 적재 로봇: 새 상자 적재 완료 -> 수확 로봇 앞으로 복귀 주행')
            else:  # RETURNING
                v_cmd, w_cmd, arrived = _diff_drive_to_pose(
                    lx, ly, lyaw, form_x, form_y, form_yaw,
                    pos_tol=0.05, yaw_tol=0.08, max_v=0.55,
                )
                if arrived:
                    loader_mode = 'FORMATION'
                    if bridge is not None:
                        bridge.publish_exchange_status('DONE')
                        bridge.exchange_requested = False
                    print('[run_full_cycle_sim] 적재 로봇: 대면 대형 복귀 완료 -> 수확 재개')

            wl = (v_cmd - w_cmd * LOADER_WHEEL_BASE_M * 0.5) / LOADER_WHEEL_RADIUS_M
            wr = (v_cmd + w_cmd * LOADER_WHEEL_BASE_M * 0.5) / LOADER_WHEEL_RADIUS_M
            loader_art.set_joint_velocity_targets(
                np.array([[wl, wr]], dtype=np.float32),
                joint_indices=loader_wheel_indices,
            )
            if (abs(v_cmd) > 0.02 or abs(w_cmd) > 0.05) and (now_mono - last_loader_log_t) >= 1.5:
                last_loader_log_t = now_mono
                print(
                    f'[Loader {loader_mode}] H=({hx:.2f},{hy:.2f},{math.degrees(hyaw):.0f}°) '
                    f'L=({lx:.2f},{ly:.2f},{math.degrees(lyaw):.0f}°) '
                    f'goal=({form_x:.2f},{form_y:.2f}) v={v_cmd:+.2f} w={w_cmd:+.2f}'
                )
        elif bridge is not None and bridge.exchange_requested:
            if exch_timer is None:
                exch_timer = time.monotonic()
                bridge.publish_exchange_status('DEPARTING')
            elif time.monotonic() - exch_timer >= 3.0:
                bridge.publish_exchange_status('DONE')
                bridge.exchange_requested = False
                exch_timer = None

    if bridge is not None:
        bridge.close()
    app.close()


if __name__ == '__main__':
    main()
