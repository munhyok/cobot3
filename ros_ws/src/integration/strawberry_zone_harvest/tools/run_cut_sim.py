"""1m_test_v2_zones.usda를 열고 문혁 절단 로직(PlantVariantCutter, dynamic_split)을 붙여 실행한다.

GUI에서 USD를 열고 Play만 하면 절단 로직이 돌지 않으므로 이 스크립트로 Isaac Sim을 띄운다.
- 그리퍼: 레이어(zones_v2.yaml usd.gripper_usd)에서 prismatic_nipper로 교체되어 있음
- 절단 물리: --cut-zones 구역 정지 위치에서 팔이 닿는 딸기가 있는 식물에만 적용 (기본 aisle0_z1)
- 물리 설정은 세션 레이어에만 써서 USD 파일은 바뀌지 않음 (Ctrl+S 해도 저장 안 됨)
- Stop(■)을 누르면 잘린 딸기·줄기를 원래대로 되돌리고, Play(▶)로 다시 실행

실행 (ROS를 source하지 않은 Isaac 터미널):
    isaac_ros
    isaac_python ~/Desktop/cobot3/ros_ws/src/integration/strawberry_zone_harvest/tools/run_cut_sim.py
"""

import argparse
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve()
PKG_DIR = HERE.parents[1]
REPO_DIR = HERE.parents[5]
MUNHYOK_TEST_DIR = REPO_DIR / 'ros_ws' / 'src' / 'munhyok' / 'harvest_test'
BASE_Z = 0.5543            # map 바닥 -> m0609_base 높이 (tf_broadcaster와 동일)
ROBOT_ROOT = '/World/M0609'

for p in (str(MUNHYOK_TEST_DIR), str(PKG_DIR)):
    if p not in sys.path:
        sys.path.insert(0, p)


def parse_args(argv=None):
    p = argparse.ArgumentParser(description='구역 수확 월드 + 문혁 절단 로직 실행')
    p.add_argument('--usd', default=str(REPO_DIR / 'world' / '1m_test_v2_zones.usda'))
    p.add_argument('--zones', default=str(PKG_DIR / 'config' / 'zones_v2.yaml'))
    p.add_argument('--cut-zones', nargs='+', default=['aisle0_z1'],
                   help='절단 물리를 적용할 구역 (이 구역 정지 위치에서 닿는 딸기가 있는 식물)')
    p.add_argument('--reach', type=float, default=0.9, help='m0609_base에서 닿는 거리 (m)')
    p.add_argument('--cut-angle', type=float, default=1.130, help='절단 판정 finger_joint 각도 (rad)')
    p.add_argument('--stem-flexibility', default='medium', choices=['medium', 'soft'])
    p.add_argument('--headless', action='store_true')
    p.add_argument('--no-play', action='store_true', help='자동 Play 하지 않음')
    return p.parse_args(argv)


def find_cut_plants(stage, zones, reach_m: float):
    """구역 정지 위치에서 팔이 닿는 딸기(Fruit_*)가 하나라도 있는 식물 루트 목록.

    반환: [(plant_root, 닿는 딸기 수)], 식물 루트 = .../PlantsV2/Plant_xxxxx/Strawberry
    """
    from pxr import Usd, UsdGeom

    bbox = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
    bases = [(z.stop_x, z.stop_y, BASE_Z, z.yaw_rad, z.sides) for z in zones]
    farm = stage.GetPrimAtPath('/World/Farm')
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


def main() -> None:
    args = parse_args()

    from isaacsim import SimulationApp
    app = SimulationApp({'headless': args.headless})

    import omni.timeline
    import omni.usd

    from ros2_bridge_setup import enable_ros2_bridge_extension
    from strawberry_zone_harvest.zone_config import load_zone_plan

    if not enable_ros2_bridge_extension():
        print('[run_cut_sim] ROS2 브리지 확장 활성화 실패: isaac_ros 실행 여부 확인')
    ctx = omni.usd.get_context()
    ctx.open_stage(args.usd)
    while ctx.get_stage_loading_status()[2] > 0 or ctx.get_stage() is None:
        app.update()
    for _ in range(10):
        app.update()
    stage = ctx.get_stage()

    plan = load_zone_plan(args.zones)
    by_id = {z.zone_id: z for z in plan.zones}
    missing = [z for z in args.cut_zones if z not in by_id]
    if missing:
        raise SystemExit(f'구역 없음: {missing} (가능: {list(by_id)})')
    plants = find_cut_plants(stage, [by_id[z] for z in args.cut_zones], args.reach)
    cutters = setup_cutters(stage, [r for r, _ in plants], args.cut_angle, args.stem_flexibility)
    slots = sum(len(c._slots) for c in cutters)
    print(f'[run_cut_sim] 구역 {args.cut_zones}: 식물 {len(plants)}개, 절단 대상 딸기 {slots}개')
    for root, n in plants:
        print(f'    {root} (닿는 딸기 {n}개)')

    timeline = omni.timeline.get_timeline_interface()

    def _on_stop(_event):
        for c in cutters:
            c.reset()
        print('[run_cut_sim] Stop -> 잘린 딸기·줄기 원위치')

    stop_sub = timeline.get_timeline_event_stream().create_subscription_to_pop_by_type(  # noqa: F841
        int(omni.timeline.TimelineEventType.STOP), _on_stop)

    if not args.no_play:
        timeline.play()
    print('[run_cut_sim] 실행 중. ROS 터미널에서 zone_harvest_v2.launch.py 를 실행하세요.')
    while app.is_running():
        app.update()
        if not timeline.is_playing():
            continue
        t = timeline.get_current_time()
        for c in cutters:
            ev = c.step(t)
            if ev is not None:
                print(f'[CUT t={ev.sim_time:.2f}s] q={ev.finger_rad:.3f} rad | {ev.detail}')
    app.close()


if __name__ == '__main__':
    main()
