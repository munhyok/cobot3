"""Isaac Sim standalone: Y자 교환대에서 상자 교환 1회 이상을 실제로 굴려 본다 (ROS 없음).

    ~/isaacsim/python.sh y_station_usd.py --out out/y_station.usd
    ~/isaacsim/python.sh isaac_y_station_demo.py --mode surface          # 벨트 표면 속도(물리)로 이송
    ~/isaacsim/python.sh isaac_y_station_demo.py --mode scripted         # 상자를 직접 옮김 (항상 동작, 흐름 확인용)
    ~/isaacsim/python.sh isaac_y_station_demo.py --cycles 2 --headless

모드
    surface  : 벨트(키네마틱 강체)의 PhysX 표면 속도로 상자를 굴린다. 분기 패드는 선속도 + 각속도(원호 이송). 실제 마찰·벽 접촉이 들어간다.
               상자 위치는 물리에서 읽어 ExchangeController 에 넣는다 = 실제 센서 자리.
    scripted : 상자를 키네마틱으로 바꾸고 BeltFieldSim 이 계산한 위치를 그대로 넣는다.
               표면 속도가 설치 버전에서 안 먹을 때 형상·순서만 눈으로 확인하는 용도.

두 모드 모두 벨트 가로줄이 벨트 속도로 흐르고 분기 패드의 휠이 이송 방향으로 돌아서, 벨트가 도는 것이 보인다.

주의: 이 스크립트는 Isaac Sim 이 없는 PC 에서 작성했고 **Isaac Sim 안에서 아직 실행해 보지 않았다**.
      처음 실행할 때 확인할 것은 README 의 "Isaac Sim 첫 실행 점검" 참고.
"""

import argparse
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument("--usd", default=os.path.join(HERE, "out", "y_station.usd"))
ap.add_argument("--mode", choices=["surface", "scripted"], default="surface")
ap.add_argument("--cycles", type=int, default=1, help="교환 횟수 (2회째부터는 로봇 위 빈 상자를 '찬 상자'로 보고 다시 교환)")
ap.add_argument("--headless", action="store_true")
args = ap.parse_args()
info_path = os.path.splitext(args.usd)[0] + "_info.json"
if not (os.path.exists(args.usd) and os.path.exists(info_path)):
    sys.exit(f"씬이 없습니다. 먼저 실행: python y_station_usd.py --out {args.usd}")

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleRigidPrim  # noqa: E402
from pxr import Gf, UsdGeom, Vt  # noqa: E402

sys.path.insert(0, HERE)
from y_station_layout import YStationConfig, YStationLayout  # noqa: E402
from y_station_sim import BeltFieldSim, ExchangeController, State  # noqa: E402
from y_station_sim import field_velocity  # noqa: E402
from y_station_usd import SV_ANGULAR, SV_ENABLED, SV_VELOCITY  # noqa: E402

with open(info_path, encoding="utf-8") as f:
    INFO = json.load(f)
cfg = YStationConfig(**{k: (tuple(v) if isinstance(v, list) else v) for k, v in INFO["layout"]["config"].items()})
L = YStationLayout(cfg)

omni.usd.get_context().open_stage(args.usd)
for _ in range(20):
    app.update()
stage = omni.usd.get_context().get_stage()
world = World(stage_units_in_meters=1.0, physics_prim_path="/World/physicsScene", physics_dt=1 / 120, rendering_dt=1 / 60)
world.reset()
DT = world.get_physics_dt()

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
    """교환대 좌표계 명령 (vx, vy[, w]) → 각 벨트 강체의 로컬 표면 속도(+ 패드는 각속도)."""
    for name, b in INFO["station"]["belts"].items():
        cmd = cmd_belts.get(name, (0.0, 0.0))
        v = np.asarray(cmd[:2], float)
        w = float(cmd[2]) if len(cmd) > 2 else 0.0
        a = np.deg2rad(b["yaw_deg"])
        local = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]]) @ v
        prim = stage.GetPrimAtPath(b["prim"])
        prim.GetAttribute(SV_ENABLED).Set(bool(np.linalg.norm(v) > 0 or w != 0))
        prim.GetAttribute(SV_VELOCITY).Set(Gf.Vec3f(float(local[0]), float(local[1]), 0.0))
        prim.GetAttribute(SV_ANGULAR).Set(Gf.Vec3f(0.0, 0.0, w))


# ----- 벨트가 도는 모습 (시각용): 가로줄을 벨트 속도만큼 흘리고, 패드의 분류 휠을 이송 방향으로 돌린다 -----
_slat_x0 = {}
_slat_off = {}
for _name, _b in INFO["station"]["belts"].items():
    for _p in _b.get("slats", []):
        _slat_x0[_p] = stage.GetPrimAtPath(_p).GetAttribute("xformOp:translate").Get()
    _slat_off[_name] = 0.0
_PAD = INFO["station"]["belts"]["pad"]
_wheel_xy = np.asarray(_PAD["wheel_xy"])
_wheels = UsdGeom.PointInstancer(stage.GetPrimAtPath(_PAD["wheels"]))


def animate_belts(cmd_belts: dict, dt: float):
    for name, b in INFO["station"]["belts"].items():
        cmd = cmd_belts.get(name)
        if cmd is None:
            continue
        if b["kind"] == "belt":
            a = np.deg2rad(b["yaw_deg"])
            _slat_off[name] += float(cmd[0] * np.cos(a) + cmd[1] * np.sin(a)) * dt
            span = b["slat_span"]
            for p in b["slats"]:
                x0 = _slat_x0[p]
                x = (x0[0] + _slat_off[name] + span / 2) % span - span / 2
                stage.GetPrimAtPath(p).GetAttribute("xformOp:translate").Set(Gf.Vec3d(x, x0[1], x0[2]))
        else:
            v = field_velocity(cmd, _wheel_xy, L.J)
            half = np.arctan2(v[:, 1], v[:, 0]) / 2  # 휠 축(로컬 Y)이 이송 방향에 직각이 되게
            _wheels.GetOrientationsAttr().Set(Vt.QuathArray([Gf.Quath(float(np.cos(h)), 0.0, 0.0, float(np.sin(h))) for h in half]))


def set_lock(enabled: bool, crate_id=None):
    lock = stage.GetPrimAtPath(INFO["robot"]["lock"])
    if enabled and crate_id is not None:
        lock.GetRelationship("physics:body1").SetTargets([INFO["crates"][crate_id]])
    lock.GetAttribute("physics:jointEnabled").Set(bool(enabled))


def place_scripted(sim: BeltFieldSim):
    for cid, st in sim.crates.items():
        w = dock[:2] + R @ st[:2]
        h = (yaw0 + st[2]) / 2
        q = np.array([np.cos(h), 0.0, 0.0, np.sin(h)])
        crates[cid].set_world_pose(position=np.array([w[0], w[1], Z_CRATE]), orientation=q)


# ----- 준비 -----
for _ in range(int(1.0 / DT)):  # 상자가 벨트 위에 내려앉을 때까지
    world.step(render=True)

ctrl = ExchangeController(L, b_queue=list(INFO["b_queue"]))
sim = None
if args.mode == "scripted":
    for path in INFO["crates"].values():
        stage.GetPrimAtPath(path).GetAttribute("physics:kinematicEnabled").Set(True)
    set_lock(False)
    sim = BeltFieldSim(L, {cid: np.array([p[0], p[1], np.deg2rad(p[2])]) for cid, p in read_poses().items()})

full_id = INFO["full_on_robot"]
for cycle in range(args.cycles):
    if not ctrl.start(full_id):
        print(f"[y_station] 교환 {cycle + 1} 시작 불가: {ctrl.error}")
        break
    set_lock(False)
    t, last = 0.0, None
    while app.is_running():
        poses = sim.poses() if sim else read_poses()
        cmd = ctrl.step(poses, DT)
        if cmd.state != last:
            print(f"[y_station] t={t:6.2f}s  {cmd.state.value}")
            last = cmd.state
        if cmd.state in (State.DONE, State.ERROR):
            break
        if sim:
            sim.step(cmd.belts, DT, locked_id=ctrl.on_robot if cmd.lock else None)
            place_scripted(sim)
        else:
            set_belts(cmd.belts)
            if cmd.lock and ctrl.on_robot is not None:
                set_lock(True, ctrl.on_robot)
        animate_belts(cmd.belts, DT)
        world.step(render=True)
        t += DT
    set_belts({})
    p = (sim.poses() if sim else read_poses()).get(ctrl.on_robot or "", None)
    if ctrl.state is State.DONE and p is not None:
        print(f"[y_station] 교환 {cycle + 1} 완료 {t:.1f}s — 로봇 위 상자 오차: x {1e3 * (p[0] - L.rest_x):+.1f} mm, y {1e3 * p[1]:+.1f} mm, yaw {p[2]:+.2f}°")
    else:
        print(f"[y_station] 교환 {cycle + 1} 실패: {ctrl.error}")
        break
    full_id, ctrl.on_robot = ctrl.on_robot, None  # 다음 회차: 방금 받은 상자를 채워 온 것으로 본다

while app.is_running() and not args.headless:
    world.step(render=True)
app.close()
