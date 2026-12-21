"""1m_test_integration_v2.usda를 열고 문혁 절단 로직(PlantVariantCutter, dynamic_split)을 붙여 실행한다.

GUI에서 USD를 열고 Play만 하면 절단 로직이 돌지 않으므로 이 스크립트로 Isaac Sim을 띄운다.
- 그리퍼: 레이어(zones_v2.yaml usd.gripper_usd)에서 prismatic_nipper로 교체되어 있음
- 절단 물리: --cut-zones 구역 정지 위치에서 팔이 닿는 딸기가 있는 식물에만 적용 (기본 aisle0_z1)
- 물리 설정은 세션 레이어에만 써서 USD 파일은 바뀌지 않음 (Ctrl+S 해도 저장 안 됨)
- Stop(■)을 누르면 잘린 딸기·줄기를 원래대로 되돌리고, Play(▶)로 다시 실행

v2: 딸기 늘어짐 수정
  원인: 절단 물리(PlantVariantCutter)는 딸기를 약한 D6 회전 드라이브(0.00025 N·m/deg)로 매달고
  줄기(Stalk) 메시 아래쪽을 딸기 이동량만큼 끌어 당겨 휘게 한다. Play 직후 비스듬히 달린 딸기가
  중력으로 아래로 처지면 그 이동량만큼 과육 위 줄기 메시가 늘어나 보인다 (절단 물리가 붙은 식물만).
  수정: 잘리기 전 딸기에는 중력을 끈다 (드라이브 목표 = 원래 자세라 그대로 멈춰 있고,
  니퍼에 밀리면 여전히 부드럽게 휜다). 잘리는 순간 그 딸기만 중력을 켜서 떨어지게 한다.
  --fruit-gravity-before-cut 을 주면 예전처럼 처음부터 중력을 켠다.
  Play 후 --sag-report-s 초에 딸기 처짐(줄기 연결점 이동량) 최대값을 출력한다.

v2: Play / Pause / Stop 을 ROS 에 알림 (isaac_ws/isaacpjt/M0609/basic L5 메인 루프 패턴)
  타임라인 상태를 /sim/state (std_msgs/String, latched: playing | paused | stopped) 로 낸다.
  바뀔 때 바로, 그리고 1초마다 다시 낸다. zone_patrol·harvest_coordinator_v2 가 이것을 보고
  Pause 면 그 자리에서 대기, Stop 이면 하던 일을 취소하고 다음 Play 때 처음부터 다시 한다.
  Isaac 쪽: Stop 이면 잘린 딸기·줄기를 원위치(기존), Play 중일 때만 절단 판정.
  --no-sim-state 를 주면 발행하지 않는다.

실행 (ROS를 source하지 않은 Isaac 터미널):
    isaac_ros
    isaac_python ~/Desktop/cobot3/ros_ws/src/integration/integration_v4/tools/run_cut_sim.py
"""

import argparse
import math
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve()
PKG_DIR = HERE.parents[1]
REPO_DIR = HERE.parents[5]
WORLD_DIR = REPO_DIR / 'isaac_ws' / 'world'  # v4: 월드는 isaac_ws/world 의 것을 쓴다
MUNHYOK_TEST_DIR = REPO_DIR / 'ros_ws' / 'src' / 'munhyok' / 'harvest_test'
BASE_Z = 0.5543            # map 바닥 -> m0609_base 높이 (tf_broadcaster와 동일)
ROBOT_ROOT = '/World/M0609'

for p in (str(MUNHYOK_TEST_DIR), str(PKG_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description='구역 수확 월드 + 문혁 절단 로직 실행')
    p.add_argument('--usd', default=str(WORLD_DIR / '1m_test_integration_v2.usda'))
    p.add_argument('--zones', default=str(PKG_DIR / 'config' / 'zones_v2.yaml'))
    p.add_argument('--cut-zones', nargs='+', default=['aisle0_z1'],
                   help='절단 물리를 적용할 구역 (이 구역 정지 위치에서 닿는 딸기가 있는 식물)')
    p.add_argument('--reach', type=float, default=0.9, help='m0609_base에서 닿는 거리 (m)')
    p.add_argument('--cut-angle', type=float, default=1.130, help='절단 판정 finger_joint 각도 (rad)')
    p.add_argument('--stem-flexibility', default='medium', choices=['medium', 'soft'])
    p.add_argument('--headless', action='store_true')
    p.add_argument('--no-play', action='store_true', help='자동 Play 하지 않음')
    p.add_argument('--no-sim-state', action='store_true',
                   help='/sim/state (Play/Pause/Stop) 발행 안 함')
    p.add_argument('--warmup-updates', type=int, default=30,
                   help='스테이지를 열기 전 앱 update 횟수 (시작 크래시 방지)')
    p.add_argument('--fruit-gravity-before-cut', action='store_true',
                   help='잘리기 전 딸기에도 중력 적용 (v1 동작, 줄기 늘어짐 생김)')
    p.add_argument('--sag-report-s', type=float, default=3.0,
                   help='Play 후 이 시간(s)에 딸기 처짐 최대값 출력 (0이면 안 함)')
    return p.parse_args(argv)


def find_cut_plants(stage, zones, reach_m: float):
    """구역 정지 위치에서 팔이 닿는 딸기(Fruit_*)가 하나라도 있는 식물 루트 목록.

    반환: [(plant_root, 닿는 딸기 수)], 식물 루트 = .../PlantsV2/Plant_xxxxx/Strawberry
    """
    from pxr import Usd, UsdGeom

    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    bases = [(z.stop_x, z.stop_y, BASE_Z, z.yaw_rad, z.sides) for z in zones]
    farm = stage.GetPrimAtPath('/World/Farm')
    if not farm or not farm.IsValid():
        print('[run_cut_sim] 경고: /World/Farm 프림을 찾을 수 없습니다. build_mir250_world.py로 USD를 먼저 생성했는지 확인하세요.')
        return []
    found = []
    for row in farm.GetChildren():
        plants = row.GetChild('PlantsV2')
        if not plants:
            continue
        for plant in plants.GetChildren():
            root = plant.GetChild('Strawberry')
            variant = stage.GetPrimAtPath(f'{root.GetPath()}/Plant/Variant') if root else None
            if not variant:
                continue
            n = 0
            for prim in Usd.PrimRange(variant):
                if not prim.GetName().startswith('Fruit_'):
                    continue
                t = bbox.ComputeWorldBound(prim).ComputeCentroid()   # 딸기 몸통 중심
                for bx, by, bz, yaw, sides in bases:
                    dx, dy, dz = t[0] - bx, t[1] - by, t[2] - bz
                    lateral = -math.sin(yaw) * dx + math.cos(yaw) * dy   # base 기준 +y = 왼쪽
                    side = 'left' if lateral > 0 else 'right'
                    if side in sides and math.sqrt(dx * dx + dy * dy + dz * dz) <= reach_m:
                        n += 1
                        break
            if n:
                found.append((str(root.GetPath()), n))
    return found


def setup_cutters(stage, plant_roots, cut_angle: float, flexibility: str):
    """세션 레이어에 절단 물리를 만들고 식물마다 PlantVariantCutter를 돌려준다."""
    from pxr import Usd

    from cutting_modes import PlantVariantCutter

    stage.SetEditTarget(Usd.EditTarget(stage.GetSessionLayer()))
    return [PlantVariantCutter(stage, ROBOT_ROOT, plant_root=root, cut_angle_rad=cut_angle,
                               stem_flexibility=flexibility)
            for root in plant_roots]


def set_fruit_gravity(stage, cutter, slot_paths, enabled: bool) -> None:
    """딸기 강체의 중력 켜기/끄기 (PhysxRigidBodyAPI disableGravity)."""
    from pxr import PhysxSchema

    for slot_path in slot_paths:
        prim = stage.GetPrimAtPath(slot_path)
        if prim.IsValid():
            api = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
            api.CreateDisableGravityAttr().Set(not enabled)


def max_sag_mm(stage, cutters) -> tuple:
    """잘리지 않은 딸기의 줄기 연결점 이동량 최대값 (mm)과 그 딸기 이름."""
    import numpy as np
    from pxr import Gf, Usd, UsdGeom

    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    worst, name = 0.0, ''
    for c in cutters:
        for slot_path, info in c._slots.items():
            if slot_path in c._cut_slots:
                continue
            prim = stage.GetPrimAtPath(slot_path)
            if not prim.IsValid():
                continue
            cur = cache.GetLocalToWorldTransform(prim).Transform(
                Gf.Vec3d(0.0, 0.0, info['pivot_local_z']))
            d = float(np.linalg.norm(np.array(cur, dtype=float) - info['pivot_world_init'])) * 1000.0
            if d > worst:
                worst, name = d, info['name']
    return worst, name


SIM_STATE_TOPIC = '/sim/state'
SIM_STATE_PERIOD_S = 1.0


class SimStatePublisher:
    """Isaac 타임라인 상태를 /sim/state 로 낸다 (바뀔 때 + 1초마다). rclpy 가 없으면 아무것도 안 함."""

    def __init__(self) -> None:
        self._pub = None
        self._last = None
        self._last_t = 0.0
        try:
            import rclpy
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String
        except ImportError as exc:
            print(f'[run_cut_sim] /sim/state 발행 불가 (rclpy 없음: {exc})')
            return
        if not rclpy.ok():
            rclpy.init()
        self._rclpy = rclpy
        self._String = String
        self._node = rclpy.create_node('isaac_sim_state')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self._node.create_publisher(String, SIM_STATE_TOPIC, qos)
        print(f'[run_cut_sim] {SIM_STATE_TOPIC} 발행 시작 (playing | paused | stopped)')

    def update(self, timeline) -> None:
        if self._pub is None:
            return
        if timeline.is_playing():
            state = 'playing'
        elif timeline.is_stopped():
            state = 'stopped'
        else:
            state = 'paused'
        now = time.monotonic()
        if state != self._last or now - self._last_t >= SIM_STATE_PERIOD_S:
            if state != self._last:
                print(f'[run_cut_sim] 타임라인 {state}')
            self._pub.publish(self._String(data=state))
            self._last, self._last_t = state, now

    def close(self) -> None:
        if self._pub is None:
            return
        self._node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()


def main() -> None:
    args = parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless})

    import omni.timeline
    import omni.usd

    from ros2_bridge_setup import enable_ros2_bridge_extension
    from integration_v4.zone_config import load_zone_plan

    if not enable_ros2_bridge_extension():
        print('[run_cut_sim] ROS2 브리지 확장 활성화 실패: isaac_ros 실행 여부 확인')
    # 앱·렌더러가 다 뜨기 전에 스테이지를 열면, 여는 중 첫 update에서 OmniGraph(image.core)가
    # 간헐적으로 크래시한다 (2026-12-14 재현: 준비 없이 6/7 크래시, 준비 후 0/7).
    for _ in range(args.warmup_updates):
        app.update()
    ctx = omni.usd.get_context()
    ctx.open_stage(args.usd)
    while ctx.get_stage_loading_status()[2] > 0 or ctx.get_stage() is None:
        app.update()
    for _ in range(10):
        app.update()
    stage = ctx.get_stage()

    plan = load_zone_plan(args.zones)
    by_id = {z.zone_id: z for z in plan.zones}
    cut_zone_ids = list(by_id) if args.cut_zones == ['all'] else args.cut_zones
    missing = [z for z in cut_zone_ids if z not in by_id]
    if missing:
        raise SystemExit(f'구역 없음: {missing} (가능: {list(by_id)} 또는 all)')
    plants = find_cut_plants(stage, [by_id[z] for z in cut_zone_ids], args.reach)
    cutters = setup_cutters(stage, [r for r, _ in plants], args.cut_angle, args.stem_flexibility)
    slots = sum(len(c._slots) for c in cutters)
    print(f'[run_cut_sim] 구역 {cut_zone_ids}: 식물 {len(plants)}개, 절단 대상 딸기 {slots}개')
    for root, n in plants:
        print(f'    {root} (닿는 딸기 {n}개)')

    hold = not args.fruit_gravity_before_cut
    released = set()      # 중력을 다시 켠(잘린) 딸기
    if hold:
        for c in cutters:
            set_fruit_gravity(stage, c, c._slots.keys(), enabled=False)
        print('[run_cut_sim] 잘리기 전 딸기 중력 끔 (줄기 늘어짐 방지), 잘리면 켬')

    timeline = omni.timeline.get_timeline_interface()

    # 타임라인 시간은 끝 시간에서 처음으로 돌아가므로(loop) 처짐 보고는 실제 재생 시간으로 잰다
    sag = {'reported': args.sag_report_s <= 0.0, 'play_start': None}

    def _on_stop(_event):
        for c in cutters:
            c.reset()
            if hold:
                set_fruit_gravity(stage, c, c._slots.keys(), enabled=False)
        released.clear()
        sag['reported'] = args.sag_report_s <= 0.0
        sag['play_start'] = None
        print('[run_cut_sim] Stop -> 잘린 딸기·줄기 원위치')

    stop_sub = timeline.get_timeline_event_stream().create_subscription_to_pop_by_type(  # noqa: F841
        int(omni.timeline.TimelineEventType.STOP), _on_stop)

    sim_state = None if args.no_sim_state else SimStatePublisher()
    if not args.no_play:
        timeline.play()
    print('[run_cut_sim] 실행 중. ROS 터미널에서 zone_harvest_v2.launch.py 를 실행하세요.')
    while app.is_running():
        app.update()
        if sim_state is not None:
            sim_state.update(timeline)
        # L5: Play 중일 때만 절단 판정 (Pause·Stop 중에는 물리도 이 코드도 멈춤)
        if not timeline.is_playing():
            continue
        if sag['play_start'] is None:
            sag['play_start'] = time.monotonic()
        t = timeline.get_current_time()
        for c in cutters:
            ev = c.step(t)
            if ev is not None:
                print(f'[CUT t={ev.sim_time:.2f}s] q={ev.finger_rad:.3f} rad | {ev.detail}')
            if hold:
                newly = [p for p in c._cut_slots if p not in released]
                if newly:
                    set_fruit_gravity(stage, c, newly, enabled=True)
                    released.update(newly)
        if not sag['reported'] and time.monotonic() - sag['play_start'] >= args.sag_report_s:
            sag['reported'] = True
            mm, name = max_sag_mm(stage, cutters)
            print(f'[run_cut_sim] Play {args.sag_report_s:.0f}s 후 딸기 처짐 최대 {mm:.1f} mm ({name})')
    if sim_state is not None:
        sim_state.close()
    app.close()


if __name__ == '__main__':
    main()
