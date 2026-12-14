"""Isaac Sim standalone: Y자 교환대(피벗 벨트)에서 상자 교환 1회 이상을 실제로 굴려 본다 (ROS 없음).

    ~/isaacsim/python.sh isaac_y_station_demo.py --build                 # 씬을 (다시) 만들고 실행
    ~/isaacsim/python.sh isaac_y_station_demo.py --mode surface          # 벨트 표면 속도(물리)로 이송
    ~/isaacsim/python.sh isaac_y_station_demo.py --mode scripted         # 상자를 직접 옮김 (항상 동작, 흐름 확인용)
    ~/isaacsim/python.sh isaac_y_station_demo.py --cycles 2 --headless

모드
    surface  : 벨트(키네마틱 강체)의 PhysX 표면 속도(선속도)로 상자를 굴리고, 피벗 벨트는 강체를 직접 돌린다.
               실제 마찰·벽 접촉이 들어간다. 상자 위치는 물리에서 읽어 ExchangeController 에 넣는다 = 실제 센서 자리.
    scripted : 상자를 키네마틱으로 바꾸고 BeltFieldSim 이 계산한 위치를 그대로 넣는다.
               표면 속도가 설치 버전에서 안 먹을 때 형상·순서만 눈으로 확인하는 용도.

순서는 docs/flowchart 4.4 의 LE16 그대로다: TransferCoordinator(상위 조정기)가 ControlConveyor 의
UNLOAD_FULL 을 보내고, 찬 상자 수신 확인(FULL_RECEIVED) 뒤에 LOAD_EMPTY 를 보낸다.
두 모드 모두 벨트 가로줄이 벨트 속도로 흘러 벨트가 도는 것이 보인다. --headless 는 화면을 그리지 않고 물리만 돌린다.
"""

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.stdout.reconfigure(line_buffering=True)  # app.close() 가 프로세스를 바로 끝내도 출력이 남게
ap = argparse.ArgumentParser()
ap.add_argument("--usd", default=os.path.join(HERE, "out", "y_station.usd"))
ap.add_argument("--mode", choices=["surface", "scripted"], default="surface")
ap.add_argument("--cycles", type=int, default=1, help="교환 횟수 (2회째부터는 로봇 위 빈 상자를 '찬 상자'로 보고 다시 교환)")
ap.add_argument("--headless", action="store_true")
ap.add_argument("--build", action="store_true", help="씬(USD)을 다시 만든 뒤 실행. 씬이 없으면 자동으로 만든다")
args = ap.parse_args()
args.usd = os.path.abspath(args.usd)  # 상대경로로 열면 Isaac 이 하위 레이어·참조의 상대경로를 엉뚱한 곳에서 찾는다
info_path = os.path.splitext(args.usd)[0] + "_info.json"

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleRigidPrim  # noqa: E402
from pxr import Gf  # noqa: E402

sys.path.insert(0, HERE)
if args.build or not (os.path.exists(args.usd) and os.path.exists(info_path)):
    # pxr 는 Isaac Sim 앱이 켜진 뒤에만 import 할 수 있어서 여기서 만든다 (usd-core 가 있으면 y_station_usd.py 단독 실행도 된다)
    from y_station_usd import main as build_usd  # noqa: E402

    build_usd(["--out", args.usd])
from y_station_layout import YStationConfig, YStationLayout  # noqa: E402
from y_station_sim import BeltFieldSim, ExchangeController, TransferCoordinator, control_dt  # noqa: E402
from y_station_usd import SV_ENABLED, SV_VELOCITY  # noqa: E402

with open(info_path, encoding="utf-8") as f:
    INFO = json.load(f)
cfg = YStationConfig(**{k: (tuple(v) if isinstance(v, list) else v) for k, v in INFO["layout"]["config"].items()})
L = YStationLayout(cfg)

omni.usd.get_context().open_stage(args.usd)
for _ in range(20):
    app.update()
stage = omni.usd.get_context().get_stage()
# 렌더 주기를 물리 주기와 같게 둔다. 1/60 으로 두면 world.step(render=True) 한 번에 물리가 2칸 돌아
# GUI 에서만 시간이 절반으로 찍히고, 피벗(키네마틱)을 2칸에 한 번만 옮기게 되어 상자가 미끄러진다 (가지 A yaw −26.5°, 12-13 실측)
PHYS_DT = 1 / 120
RENDER_EVERY = 2  # 화면은 물리 2칸에 한 번 그린다 (60 Hz)
world = World(stage_units_in_meters=1.0, physics_prim_path="/World/physicsScene", physics_dt=PHYS_DT, rendering_dt=PHYS_DT)
world.reset()
# world.step 한 번에 나아가는 시간. 위 설정에서는 GUI·headless 모두 물리 한 칸이다
DT = control_dt(world.get_physics_dt(), world.get_rendering_dt(), render=not args.headless)

# ----- 교환대 좌표계 ↔ 월드 -----
dock = np.array(INFO["station"]["dock_pos"])
yaw0 = np.deg2rad(INFO["station"]["dock_yaw_deg"])
R = np.array([[np.cos(yaw0), -np.sin(yaw0)], [np.sin(yaw0), np.cos(yaw0)]])
crates = {cid: SingleRigidPrim(path) for cid, path in INFO["crates"].items()}
Z_CRATE = dock[2] + cfg.lane_z + 0.002


def read_poses() -> dict:
    """물리에서 상자 자세를 읽어 교환대 좌표계 (x, y, yaw_deg) 로. 실제 시스템에서는 센서/카메라 자리."""
    out = {}
    for cid, prim in crates.items():
        p, q = prim.get_world_pose()  # q = (w, x, y, z)
        xy = R.T @ (np.asarray(p[:2]) - dock[:2])
        yaw = np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)) - yaw0
        out[cid] = (float(xy[0]), float(xy[1]), float(np.rad2deg((yaw + np.pi) % (2 * np.pi) - np.pi)))
    return out


def set_belts(cmd_belts: dict):
    """벨트 명령(로컬 +X 방향 속도) → 각 벨트 강체의 로컬 표면 속도."""
    for name, b in BELTS.items():
        v = float(cmd_belts.get(name, 0.0))
        if _belt_v.get(name) == v:
            continue
        _belt_v[name] = v
        prim = stage.GetPrimAtPath(b["prim"])
        prim.GetAttribute(SV_ENABLED).Set(v != 0.0)
        prim.GetAttribute(SV_VELOCITY).Set(Gf.Vec3f(v, 0.0, 0.0))


def set_pivot(yaw_deg: float):
    """피벗 벨트 강체(키네마틱)와 겉모습을 같은 각도로. 키네마틱 강체는 자세를 바꾸면 그 위 상자를 끌고 돈다."""
    for path in (PIVOT["prim"], PIVOT["visual"]):
        stage.GetPrimAtPath(path).GetAttribute("xformOp:rotateZ").Set(float(yaw_deg))


# ----- 벨트가 도는 모습 (시각용): 가로줄을 벨트 속도만큼 흘린다 -----
BELTS = INFO["station"]["belts"]
PIVOT = BELTS["pivot"]
_belt_v = {}
_slat_x0 = {}
_slat_off = {}
for _name, _b in BELTS.items():
    for _p in _b["slats"]:
        _slat_x0[_p] = stage.GetPrimAtPath(_p).GetAttribute("xformOp:translate").Get()
    _slat_off[_name] = 0.0


def animate_belts(cmd_belts: dict, dt: float):
    for name, v in cmd_belts.items():
        if not v:
            continue
        b = BELTS[name]
        _slat_off[name] += float(v) * dt
        span = b["slat_span"]
        for p in b["slats"]:
            x0 = _slat_x0[p]
            x = (x0[0] + _slat_off[name] + span / 2) % span - span / 2
            stage.GetPrimAtPath(p).GetAttribute("xformOp:translate").Set(Gf.Vec3d(x, x0[1], x0[2]))


_lock_state = [None]


def set_lock(crate_id):
    """잠금 관절 (덱 벨트 ↔ 상자). crate_id = None 이면 해제."""
    if _lock_state[0] == crate_id:
        return
    _lock_state[0] = crate_id
    lock = stage.GetPrimAtPath(INFO["robot"]["lock"])
    if crate_id is not None:
        lock.GetRelationship("physics:body1").SetTargets([INFO["crates"][crate_id]])
    lock.GetAttribute("physics:jointEnabled").Set(crate_id is not None)


def place_scripted(sim: BeltFieldSim):
    for cid, st in sim.crates.items():
        w = dock[:2] + R @ st[:2]
        h = (yaw0 + st[2]) / 2
        q = np.array([np.cos(h), 0.0, 0.0, np.sin(h)])
        crates[cid].set_world_pose(position=np.array([w[0], w[1], Z_CRATE]), orientation=q)


# ----- 준비 -----
RENDER = not args.headless
_tick = [0]


def step_world():
    """물리 한 칸. GUI 에서는 RENDER_EVERY 칸마다 화면을 그린다."""
    _tick[0] += 1
    world.step(render=RENDER and _tick[0] % RENDER_EVERY == 0)


for _ in range(int(1.0 / DT)):  # 상자가 벨트 위에 내려앉을 때까지
    step_world()

full_id = INFO["full_on_robot"]
ctrl = ExchangeController(L, on_robot=full_id, b_queue=list(INFO["b_queue"]))
_lock_state[0] = full_id  # USD 의 잠금 관절은 처음에 찬 상자에 걸려 있다
sim = None
if args.mode == "scripted":
    for path in INFO["crates"].values():
        stage.GetPrimAtPath(path).GetAttribute("physics:kinematicEnabled").Set(True)
    set_lock(None)
    sim = BeltFieldSim(L, {cid: np.array([p[0], p[1], np.deg2rad(p[2])]) for cid, p in read_poses().items()})

pivot_yaw = 0.0  # 피벗 실제 각도 [deg]. 실제 장치에서는 엔코더 값
exit_code = 0
for cycle in range(args.cycles):
    coord = TransferCoordinator(ctrl, f"demo_{cycle}")
    if not coord.start(full_id):
        print(f"[y_station] 교환 {cycle + 1} 시작 불가: {coord.error}")
        exit_code = 1
        break
    t, last = 0.0, None
    while app.is_running() and not coord.done and t < 120.0:
        poses = sim.poses() if sim else read_poses()
        cmd = ctrl.step(poses, DT, sim.pivot_yaw_deg if sim else pivot_yaw)
        coord.update()
        if cmd.step != last:
            where = poses.get(ctrl._crate or "", (0.0, 0.0, 0.0))
            print(f"[y_station] t={t:6.2f}s  {cmd.status.transfer_phase:14s} {cmd.step.value:14s}"
                  f" 피벗 {pivot_yaw:+6.1f}°  상자 x {where[0]:+.3f} y {where[1]:+.3f} yaw {where[2]:+6.1f}°")
            last = cmd.step
        if sim:
            sim.step(cmd.belts, DT, cmd.pivot_yaw_deg, locked_id=cmd.lock_id)
            pivot_yaw = sim.pivot_yaw_deg
            place_scripted(sim)
        else:
            rate = PIVOT["rate_deg_s"] * DT
            pivot_yaw += float(np.clip(cmd.pivot_yaw_deg - pivot_yaw, -rate, rate))
            set_belts(cmd.belts)
            set_lock(cmd.lock_id)
        set_pivot(pivot_yaw)
        animate_belts(cmd.belts, DT)
        step_world()
        t += DT
    set_belts({})
    poses = sim.poses() if sim else read_poses()
    p = poses.get(ctrl.on_robot or "", None)
    if coord.ok and p is not None:
        a = poses[ctrl.a_stored[-1]]
        print(f"[y_station] 교환 {cycle + 1} 완료 {t:.1f}s — 로봇 위 상자 오차: x {1e3 * (p[0] - L.rest_x):+.1f} mm, y {1e3 * p[1]:+.1f} mm,"
              f" yaw {p[2]:+.2f}° / 가지 A 상자 yaw {a[2]:+.2f}° (목표 {L.branch_yaw_deg('A'):+.1f}°)")
    else:
        print(f"[y_station] 교환 {cycle + 1} 실패: {coord.error or 'TIMEOUT'} (phase {ctrl.phase.value}, 멈춘 단계 {ctrl._fault[2].value if ctrl._fault else '-'})")
        for cid, q in poses.items():
            print(f"    {cid}: x {q[0]:+.3f} y {q[1]:+.3f} yaw {q[2]:+.1f}°")
        exit_code = 1
        break
    full_id = ctrl.on_robot  # 다음 회차: 방금 받은 상자를 채워 온 것으로 본다

while app.is_running() and not args.headless:
    world.step(render=True)
app.close()
sys.exit(exit_code)
