"""Isaac Sim standalone 데모: 로봇 없이 '가상 그리퍼(proxy)'로 수확 흐름 전체를 검증한다.

목적 (2주 일정의 1주차 마일스톤)
    로봇 암·인식이 붙기 전에 씬/물리/절단/상자 적재/교환 흐름이 맞는지 먼저 확인한다.
    이후 proxy 이동 부분만 실제 로봇 TCP 제어(RMPflow, Lula IK, MoveIt2)로 바꾸면 된다.

흐름
    GT(json)에서 수확 대상 선택 → 카트를 통로로 이동 → 접근 → [cut] 과실 고정 + CutJoint 해제
    → 후퇴 → 카트 위 상자 슬롯으로 이동 → 내려놓기 → [release] 물리 복귀, 착지 속도로 낙하 높이 추정
    → 상자 가득 차면 교환대로 이동

실행
    ~/isaacsim/python.sh build_scene.py --out out/strawberry_farm.usd
    ~/isaacsim/python.sh isaac_harvest_demo.py --usd out/strawberry_farm.usd --max 10

주의: 이 스크립트는 Isaac Sim 이 없는 환경에서 작성되어 Isaac Sim 안에서는 아직 실행해 보지 않았다.
      Isaac Sim 4.5 / 5.x 의 isaacsim.* 모듈 이름을 쓰고, 4.2 이하(omni.isaac.*)로 자동 대체한다.
"""

import _paths  # noqa: F401  (world / machine / common 폴더를 import 경로에 추가)
import argparse
import json
import os
import sys
from scene_paths import DEFAULT_HOUSE, load_scene_inputs

HERE = os.path.dirname(os.path.abspath(__file__))

ap = argparse.ArgumentParser()
ap.add_argument("--usd", default=str(DEFAULT_HOUSE))
ap.add_argument("--gt", default=None, help="기본값: <usd>_gt.json")
ap.add_argument("--max", type=int, default=10, help="수확할 최대 개수")
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()
try:
    house_path, gt_path, _ = load_scene_inputs(args.usd, args.gt)
    args.usd = str(house_path)
except (OSError, ValueError) as error:
    ap.error(str(error))

try:
    from isaacsim import SimulationApp  # Isaac Sim 4.5+
except ImportError:  # 4.2 이하
    from omni.isaac.kit import SimulationApp

app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

try:
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleRigidPrim
except ImportError:
    from omni.isaac.core import World
    from omni.isaac.core.prims import RigidPrim as SingleRigidPrim

sys.path.insert(0, HERE)
from harvest_utils import CrateSlots, DamageMonitor, harvest_waypoints  # noqa: E402


def add_class_label(prim, label: str):
    """Replicator/합성데이터용 semantic label. 버전별 API 차이를 흡수."""
    try:
        from isaacsim.core.utils.semantics import add_labels  # 5.x

        add_labels(prim, labels=[label], instance_name="class")
        return
    except ImportError:
        pass
    try:
        from isaacsim.core.utils.semantics import add_update_semantics  # 4.5
    except ImportError:
        from omni.isaac.core.utils.semantics import add_update_semantics  # 4.2-
    add_update_semantics(prim, label)


# ---------------------------------------------------------------------------
# 씬 로드
# ---------------------------------------------------------------------------
with open(gt_path, encoding="utf-8") as f:
    GT = json.load(f)

omni.usd.get_context().open_stage(args.usd)
for _ in range(20):
    app.update()
stage = omni.usd.get_context().get_stage()

world = World(stage_units_in_meters=1.0, physics_prim_path="/World/physicsScene", physics_dt=1 / 120, rendering_dt=1 / 60)
DT = world.get_physics_dt()

for b in GT["berries"]:
    add_class_label(stage.GetPrimAtPath(b["fruit_prim"] + "/Body"), f"strawberry_{b['stage']}")

# 가상 그리퍼: 물리 없는 시각용 손가락 2개 (+Z 가 접근 방향, Y 가 닫힘 방향)
proxy = UsdGeom.Xform.Define(stage, "/World/GripperProxy")
proxy_t = proxy.AddTranslateOp()
proxy_r = proxy.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
for name, y in (("FingerL", 0.012), ("FingerR", -0.012)):
    c = UsdGeom.Cube.Define(stage, f"/World/GripperProxy/{name}")
    c.CreateSizeAttr(1.0)
    c.AddTranslateOp().Set(Gf.Vec3d(0, y, -0.03))
    c.AddScaleOp().Set(Gf.Vec3f(0.01, 0.006, 0.06))
    c.CreateDisplayColorAttr([Gf.Vec3f(0.2, 0.4, 0.9)])

world.reset()
for _ in range(int(2.0 / DT)):  # 매달린 딸기가 흔들리다 멈출 때까지
    world.step(render=True)

cart = SingleRigidPrim("/World/Cart")
station = GT["station"]
slots = CrateSlots(tuple(station["crate_size"]))
monitor = DamageMonitor()


def set_proxy(p, q):
    proxy_t.Set(Gf.Vec3d(*map(float, p)))
    proxy_r.Set(Gf.Quatd(float(q[0]), Gf.Vec3d(*map(float, q[1:]))))


def move_cart_to(x, y, speed=0.3):
    p0, q0 = cart.get_world_pose()
    p1 = np.array([x, y, p0[2]])
    n = max(1, int(np.linalg.norm(p1 - p0) / speed / DT))
    for i in range(1, n + 1):
        cart.set_world_pose(position=p0 + (p1 - p0) * i / n, orientation=q0)
        world.step(render=True)


def aisle_for(row, side):
    for a in GT["aisles"]:
        if [row, side] in a["serves"]:
            return a
    raise RuntimeError(f"row {row} side {side} 를 담당하는 통로 없음")


def harvest_one(b) -> bool:
    fruit = SingleRigidPrim(b["fruit_prim"])
    fruit_prim = stage.GetPrimAtPath(b["fruit_prim"])

    # 1) 카트를 대상 옆으로 (상자가 대상보다 0.3 m 앞에 오도록)
    a = aisle_for(b["row"], b["side"])
    move_cart_to(b["cut_point"][0] - 0.3, a["start"][1])

    # 2) 현재 절단점 = Fruit 강체 원점 (빌드 시 그렇게 배치함). 매달려 흔들린 뒤의 실제 위치를 쓴다
    cut_p, fruit_q = fruit.get_world_pose()
    cart_p, _ = cart.get_world_pose()
    slot_world = cart_p + np.array(station["cart_crate_floor_local"]) + slots.next_slot()
    wps = harvest_waypoints(cut_p, b["approach_dir"], slot_world)

    tcp = wps[0].pos - np.asarray(b["approach_dir"]) * 0.10
    set_proxy(tcp, wps[0].quat)
    holding = False
    for wp in wps:
        speed = max(wp.max_speed, 0.02)
        n = max(1, int(np.linalg.norm(wp.pos - tcp) / speed / DT))
        for i in range(1, n + 1):
            p = tcp + (wp.pos - tcp) * i / n
            set_proxy(p, wp.quat)
            if holding:  # 과실은 집게 아래에 매달린 자세(fruit_q)를 유지한 채 따라온다
                fruit.set_world_pose(position=p, orientation=fruit_q)
            world.step(render=True)
        tcp = wp.pos

        if wp.action == "cut":
            # 집게가 과경 끝(Stub)을 물고 → 절단. 과실을 키네마틱으로 고정한 뒤 관절을 끊는다
            fruit_prim.GetAttribute("physics:kinematicEnabled").Set(True)
            stage.GetPrimAtPath(b["cut_joint"]).GetAttribute("physics:jointEnabled").Set(False)
            holding = True
        elif wp.action == "release":
            fruit_prim.GetAttribute("physics:kinematicEnabled").Set(False)
            holding = False
            vmax = 0.0
            for _ in range(int(0.5 / DT)):
                world.step(render=True)
                v = fruit.get_linear_velocity()
                vmax = max(vmax, float(-v[2]))
            monitor.update_drop(b["id"], vmax**2 / (2 * 9.81))  # 착지 직전 속도 → 등가 낙하 높이
    return True


targets = [b for b in GT["berries"] if b["harvestable"] and b["physics"]]
targets.sort(key=lambda b: (b["row"], -b["side"], b["cut_point"][0]))  # 통로별로 x 순서대로
print(f"[demo] 수확 대상 {len(targets)}개 중 {min(args.max, len(targets))}개 수확 시작")

for b in targets[: args.max]:
    if slots.full:
        print("[demo] 상자 가득 참 → 교환대로 이동")
        move_cart_to(station["station_x"] + 0.7, GT["aisles"][len(GT["aisles"]) // 2]["start"][1])
        # TODO: 2주차 — 교환대에서 상자 교체(고정 암 또는 카트 리프트). 지금은 카운터만 초기화
        slots.reset()
    harvest_one(b)
    print(f"[demo] berry {b['id']} 수확 (row {b['row']}, 착색 {b['color_ratio']:.2f}) 낙하 {monitor.records[b['id']]['drop']*100:.1f} cm")

print("[demo] 결과:", monitor.summary())
while app.is_running() and not args.headless:
    world.step(render=True)
app.close()
