"""Isaac Sim standalone: Y자 교환대(피벗 벨트)에서 상자 교환 1회 이상을 실제로 굴려 본다 (ROS 없음).

    ~/isaacsim/python.sh isaac_y_station_demo.py --build                 # 씬을 (다시) 만들고 실행
    ~/isaacsim/python.sh isaac_y_station_demo.py --mode surface          # 벨트 표면 속도(물리)로 이송
    ~/isaacsim/python.sh isaac_y_station_demo.py --mode scripted         # 상자를 직접 옮김 (항상 동작, 흐름 확인용)
    ~/isaacsim/python.sh isaac_y_station_demo.py --cycles 2 --headless
    ~/isaacsim/python.sh isaac_y_station_demo.py --drive 1.0             # 적재 로봇이 1 m 물러났다가 도킹한 뒤 교환, 끝나면 다시 물러남
    ~/isaacsim/python.sh isaac_y_station_demo.py --usd ../1m_test_v2_ystation.usd --route 0.9 -0.06 0 --other 0 -0.06
                                                                         # 통로2 에서 출발해 도로를 따라 교환대까지 와서 도킹·교환

모드
    surface  : 벨트(키네마틱 강체)의 PhysX 표면 속도(선속도)로 상자를 굴리고, 피벗 벨트는 강체를 직접 돌린다.
               실제 마찰·벽 접촉이 들어간다. 상자 위치는 물리에서 읽어 ExchangeController 에 넣는다 = 실제 센서 자리.
    scripted : 상자를 키네마틱으로 바꾸고 BeltFieldSim 이 계산한 위치를 그대로 넣는다.
               표면 속도가 설치 버전에서 안 먹을 때 형상·순서만 눈으로 확인하는 용도.

순서는 docs/flowchart 4.4 의 LE16 그대로다: TransferCoordinator(상위 조정기)가 ControlConveyor 의
UNLOAD_FULL 을 보내고, 찬 상자 수신 확인(FULL_RECEIVED) 뒤에 LOAD_EMPTY 를 보낸다.
--drive D: MiR250 을 바퀴로 움직인다 (덱 모듈·덱 벨트·잠긴 상자는 고정 관절로 차체에 붙어 같이 간다).
    교환 전마다 D [m] 후진 → docking.DockingController 로 도킹(±3 mm, ±0.5°, 재도킹 최대 3회) → 교환, 마지막에 다시 후진.
    도킹에 실패하면 교환을 시작하지 않는다 (flowchart LE11 ~ LE15).
--route X Y YAW: 적재 로봇(찬 상자를 실은 채)을 map 좌표 (X, Y), 방향 YAW [deg] 에 놓고 시작한다 (팀 월드 장면 전용).
    strawberry_transport 의 TransportController 가 도로 지도에서 경로를 짜고(A*), 구간을 예약하고, 길을 따라 도킹 접근점까지 간다.
    --other X Y 는 다른 로봇의 좌표다 (여러 번 쓸 수 있다. 좌표만 넣는 것이고 장면에 물체가 생기지는 않는다).
    접근점에 서면 --drive 와 같은 도킹 → 교환으로 이어진다. 센서는 쓰지 않고 base_link 자세만 읽는다 (실제로는 TF 자리).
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
ap.add_argument("--drive", type=float, default=0.0, metavar="D",
                help="교환 전에 적재 로봇을 D [m] 후진시켰다가 도킹한다 (0 = 도킹한 채 시작, MiR250 차체 장면 전용)")
ap.add_argument("--route", type=float, nargs=3, metavar=("X", "Y", "YAW_DEG"),
                help="적재 로봇을 이 자세(map 좌표, base_link)에 놓고 도로를 따라 교환대까지 오게 한다")
ap.add_argument("--other", type=float, nargs=2, action="append", default=[], metavar=("X", "Y"),
                help="다른 로봇의 좌표 (경로 계획이 피한다. 여러 번 쓸 수 있다)")
ap.add_argument("--roads", default=os.path.join(HERE, "..", "..", "..", "ros_ws", "src", "djshs2017", "strawberry_transport", "config",
                                                "roads_1m_test_v2.yaml"), help="도로 지도 설정")
ap.add_argument("--harvester", type=float, nargs="+", metavar="X",
                help="--route 와 같이: 수확 로봇(Nova Carter + M0609)을 X Y [YAW_DEG] 에 세운다. 경로 계획은 이 로봇의 실제 좌표를 읽어 쓴다")
ap.add_argument("--harvester-usd", default=os.path.join(HERE, "..", "robot", "novacarter_m0609_mounted.usd"), help="수확 로봇 모델")
ap.add_argument("--formation-gap", type=float, default=0.10, metavar="G",
                help="--harvester 만 주고 --route 를 안 주면: 적재 로봇을 수확 로봇 바로 앞에, 두 차체 사이 틈 G [m] 로 세워서 출발한다")
ap.add_argument("--harvest", default="0", metavar="N",
                help="--harvester 와 같이: 출발 전에 수확 로봇 팔이 딸기 N개를 잘라 적재 로봇의 상자에 놓는다 (1 ~ 4). "
                     "적재 로봇은 수확 로봇을 마주 보고 5 cm 앞에 선다 (strawberry_place 놓기 시험과 같은 배치)")
ap.add_argument("--harvest-after", default="auto", metavar="M",
                help="--harvest 와 같이: 복귀한 뒤 새 빈 상자에 놓을 딸기 수. 기본 auto = --harvest all 이면 딸 수 있는 딸기의 1/3, 숫자면 1")
ap.add_argument("--harvest-row", type=int, default=15, metavar="K", help="--harvest all: 베드를 따라 7 cm 간격으로 살펴볼 줄기 자리 수 (닿는 자리에만 딸기를 단다)")
ap.add_argument("--stem-reach", type=float, default=None, metavar="R",
                help="--harvest 와 같이: 팔 베이스에서 딸기 줄기까지 옆으로 떨어진 거리 [m] (기본 0.5187 = 통로가 좁은 1m_test_v2 장면)")
ap.add_argument("--harvest-debug", action="store_true",
                help="--harvest 와 같이: 팔이 딸기를 옮기는 동안 팔·딸기가 닿은 것을 기록해 찍는다 (화면에서는 팔 모양 갱신이 어긋날 수 있다)")
ap.add_argument("--loaders", type=int, choices=[1, 2], default=1,
                help="--harvest 와 같이: 적재 로봇 수. 2 = 수확 로봇 앞(A)과 뒤(B)에 한 대씩 서서 교대로 교환하러 다녀온다 "
                     "(A 가 간 동안 팔은 B 상자에, B 가 간 동안 A 의 새 상자에 놓는다)")
ap.add_argument("--style", choices=["none", "matte-black"], default="none",
                help="로봇 겉모습 테마 (이 실행에서만 덮어쓴다). matte-black = 무광 블랙 + 포인트 색 (A 주황, B 청록)")
ap.add_argument("--shot", default="", metavar="PNG", help="준비가 끝난 장면을 이 파일로 저장하고 끝낸다 (겉모습 확인용, 움직이지 않는다)")
ap.add_argument("--shot-eye", type=float, nargs=6, metavar="V", default=None, help="--shot 의 카메라: 눈 x y z, 보는 점 x y z")
ap.add_argument("--no-return", action="store_true", help="--route 와 같이: 교환 뒤 통로로 돌아가지 않는다")
ap.add_argument("--headless", action="store_true")
ap.add_argument("--build", action="store_true", help="씬(USD)을 다시 만든 뒤 실행. 씬이 없으면 자동으로 만든다")
args = ap.parse_args()
# 수확 로봇 모델(novacarter_m0609_mounted.usd)의 차체 범위: chassis_link 원점에서 앞으로 0.141 m, 뒤로 0.588 m, 폭 ±0.238 m
# (12-14 Isaac 에서 BBox 로 잰 값. 원점이 앞바퀴 축에 있어서 앞뒤가 다르다)
HARVESTER_FRONT, HARVESTER_REAR = 0.141, 0.588
HARVESTER_MID = 0.5 * (HARVESTER_FRONT - HARVESTER_REAR)  # 차체 가운데의 x (원점 기준, 뒤쪽이라 음수)
HARVESTER_RADIUS = 0.5 * (HARVESTER_FRONT + HARVESTER_REAR) + 0.005  # 차체 가운데에서 앞뒤 끝까지
LOADER_FRONT, LOADER_REAR = 0.3955, 0.4045  # 적재 로봇 base_link → 차체 앞 끝(덱의 열린 끝) / 뒤 끝 (차체 길이 0.80 m)
FACING_GAP = 0.05  # --harvest: 수확 로봇 앞 끝 ↔ 적재 로봇 차체 앞 끝 (놓기 시험에서 닿는 구역 12/15 를 확인한 간격)
HARVEST_ALL = -1
args.harvest = HARVEST_ALL if args.harvest == "all" else int(args.harvest)
args.harvest_after = -1 if args.harvest_after == "auto" else int(args.harvest_after)
if args.harvest_after < 0 and args.harvest != HARVEST_ALL:
    args.harvest_after = 1
if args.harvest:
    assert args.harvester and not args.route, "--harvest 는 --harvester X Y 와 같이, --route 없이 쓴다"
    import math as _m

    # 마주 보는 대형: 적재 로봇이 덱의 열린 끝을 수확 로봇 쪽으로 두고 선다 (yaw = 수확 로봇 + 180°)
    _hy = _m.radians(args.harvester[2]) if len(args.harvester) > 2 else 0.0
    _d = HARVESTER_FRONT + FACING_GAP + LOADER_FRONT
    args.route = [args.harvester[0] + _d * _m.cos(_hy), args.harvester[1] + _d * _m.sin(_hy), _m.degrees(_hy) + 180.0]
B_ROUTE = None
if args.loaders == 2:
    assert args.harvest and not args.no_return, "--loaders 2 는 --harvest 와 같이, --no-return 없이 쓴다"
    # 둘째 적재 로봇 B: 수확 로봇 뒤에서 덱의 열린 끝을 수확 로봇 쪽으로 두고 선다 (yaw = 수확 로봇과 같다)
    _d = HARVESTER_REAR + FACING_GAP + LOADER_FRONT
    B_ROUTE = [args.harvester[0] - _d * _m.cos(_hy), args.harvester[1] - _d * _m.sin(_hy), _m.degrees(_hy)]
if args.harvester and not args.route:
    # 대형 출발: 수확 로봇과 같은 방향으로, 그 앞 범퍼에서 틈 formation_gap 만큼 띄워 선다
    import math as _m

    _hy = _m.radians(args.harvester[2]) if len(args.harvester) > 2 else 0.0
    _d = HARVESTER_FRONT + args.formation_gap + LOADER_REAR
    args.route = [args.harvester[0] + _d * _m.cos(_hy), args.harvester[1] + _d * _m.sin(_hy), _m.degrees(_hy)]
args.usd = os.path.abspath(args.usd)  # 상대경로로 열면 Isaac 이 하위 레이어·참조의 상대경로를 엉뚱한 곳에서 찾는다
info_path = os.path.splitext(args.usd)[0] + "_info.json"

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": args.headless})

import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import SingleRigidPrim  # noqa: E402
from pxr import Gf, Sdf, UsdGeom, UsdPhysics  # noqa: E402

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
ROBOT_B = None  # 둘째 적재 로봇의 prim 정보 (INFO["robot"] 과 같은 모양)
if B_ROUTE:
    # 둘째 적재 로봇과 그 상자(full_1, 빈 상자로 시작)·잠금 관절을 이 실행에서만 만든다 (장면 파일은 그대로).
    # 만드는 방법은 y_station_usd._populate 와 같다: 도킹 자세에 만든 뒤 아래에서 출발 자세로 옮긴다
    from pxr import UsdShade  # noqa: E402

    import crate_asset as _ca  # noqa: E402
    import mir_deck_conveyor as _md  # noqa: E402

    _layer = os.path.dirname(args.usd)
    _mats = {k: UsdShade.Material(stage.GetPrimAtPath(f"/World/PhysMat/{k.capitalize()}")) for k in ("belt", "wall", "crate")}
    assert all(m.GetPrim().IsValid() for m in _mats.values()), "장면에 /World/PhysMat 재질이 없다"
    ROBOT_B = _md.build_robot(stage, "/World/RobotB", L, INFO["station"]["dock_pos"], INFO["station"]["dock_yaw_deg"], _mats,
                              mir="urdf", layer_dir=_layer, asset_dir=os.path.join(HERE, "assets"))
    assert ROBOT_B.get("mounted"), "둘째 적재 로봇의 MiR250 차체를 만들지 못했다"
    _c0 = stage.GetPrimAtPath(INFO["crates"][INFO["full_on_robot"]])  # 첫째 로봇 위 상자 (아직 도킹 자세)
    _t0 = _c0.GetAttribute("xformOp:translate").Get()
    _ca.add_crate(stage, "/World/Crates/full_1", (float(_t0[0]), float(_t0[1]), float(_t0[2])), float(_c0.GetAttribute("xformOp:rotateZ").Get()),
                  cfg.crate_mass, False, _layer, phys=_mats["crate"])
    INFO["crates"]["full_1"] = "/World/Crates/full_1"
    _lk = UsdPhysics.FixedJoint.Define(stage, "/World/RobotB/Lock")
    _lk.CreateBody0Rel().SetTargets([ROBOT_B["deck"]["prim"]])
    _lk.CreateBody1Rel().SetTargets(["/World/Crates/full_1"])
    _lk.CreateLocalPos0Attr(Gf.Vec3f(*map(float, _md.lock_local_pos(L))))
    _lk.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
    _lk.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    _lk.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    _lk.CreateJointEnabledAttr(True)
    _lk.CreateCollisionEnabledAttr(_md.LOCK_COLLISION_ENABLED)
    _lk.CreateExcludeFromArticulationAttr(True)
    ROBOT_B["lock"] = "/World/RobotB/Lock"
    for _ in range(20):
        app.update()


def _move_robot(robot: dict, crate_path: str, route):
    """물리를 시작하기 전에 로봇 전체와 실린 상자를 출발 자세로 옮긴다 (이 실행에서만, 파일은 그대로)."""
    bx, by, byaw = robot["base_docked"]
    d = np.deg2rad(route[2]) - byaw
    rd = np.array([[np.cos(d), -np.sin(d)], [np.sin(d), np.cos(d)]])
    for path in (robot["root"], crate_path):
        prim = stage.GetPrimAtPath(path)
        t = prim.GetAttribute("xformOp:translate").Get()
        xy = np.array(route[:2]) + rd @ (np.array([t[0], t[1]]) - np.array([bx, by]))
        prim.GetAttribute("xformOp:translate").Set(Gf.Vec3d(float(xy[0]), float(xy[1]), t[2]))
        prim.GetAttribute("xformOp:rotateZ").Set(float(prim.GetAttribute("xformOp:rotateZ").Get() + np.rad2deg(d)))


if args.route:
    assert args.drive == 0 and args.cycles == 1 and args.mode == "surface", "--route 는 --drive 없이, 1회, surface 모드로 쓴다"
    assert INFO["robot"].get("mounted"), "--route 는 MiR250 차체 장면에서만 쓴다"
    _move_robot(INFO["robot"], INFO["crates"][INFO["full_on_robot"]], args.route)
    if ROBOT_B:
        _move_robot(ROBOT_B, INFO["crates"]["full_1"], B_ROUTE)
HARVESTER_ROOT = "/World/Harvester"
if args.harvester:
    # 수확 로봇을 새 모델로 세운다 (이 실행에서만, 파일은 그대로). 팀 월드에 원래 있던 수확 로봇과 그 ROS 그래프는 끈다
    assert len(args.harvester) in (2, 3), "--harvester X Y [YAW_DEG]"
    args.harvester_usd = os.path.abspath(args.harvester_usd)
    assert os.path.exists(args.harvester_usd), f"수확 로봇 모델이 없다: {args.harvester_usd}"
    for _old in ("/World/NovaCarter", "/World/MiR250", "/World/M0609", "/World/ROS2_Bridge"):
        if stage.GetPrimAtPath(_old).IsValid():
            stage.GetPrimAtPath(_old).SetActive(False)
    _h = UsdGeom.Xform.Define(stage, HARVESTER_ROOT)
    _h.GetPrim().GetReferences().AddReference(args.harvester_usd)
    _h.AddTranslateOp().Set(Gf.Vec3d(args.harvester[0], args.harvester[1], 0.0))
    _h.AddRotateZOp().Set(float(args.harvester[2]) if len(args.harvester) > 2 else 0.0)
    # 원격 참조(Nova Carter 차체)가 다 올라올 때까지 기다린다. 물리를 시작한 뒤에 프림이 바뀌면 물리 뷰가 깨진다
    for _i in range(3000):
        app.update()
        _, _loading, _left = omni.usd.get_context().get_stage_loading_status()
        if _i > 120 and _loading == 0 and _left == 0:
            break
    for _ in range(120):
        app.update()
    assert stage.GetPrimAtPath(HARVESTER_ROOT + "/NovaCarter/chassis_link").IsValid(), "Nova Carter 차체를 불러오지 못했다 (인터넷 연결 확인)"
    assert stage.GetPrimAtPath(HARVESTER_ROOT + "/M0609/base_link").IsValid(), "M0609 를 불러오지 못했다 (모델 안의 참조 경로 확인)"
P = None  # strawberry_place/isaac/place_isaac (수확·놓기 부품). --harvest 일 때만 불러온다
RIGS = []
if args.harvest:
    # ----- 수확·놓기 준비 (물리를 시작하기 전에 장면을 고친다. 이 실행에서만) -----
    from types import SimpleNamespace  # noqa: E402

    PLACE_ISAAC = os.path.join(HERE, "..", "..", "..", "ros_ws", "src", "djshs2017", "strawberry_place", "isaac")
    sys.path.insert(0, os.path.abspath(PLACE_ISAAC))
    import place_isaac as P  # noqa: E402

    HV_ARM, HV_CARTER = HARVESTER_ROOT + "/M0609", HARVESTER_ROOT + "/NovaCarter"
    _pargs = SimpleNamespace(headless=args.headless, hold=0, berries=0, plain_berry=False, fruit_mass=0.030,
                             stem_flexibility="medium", cut_angle=1.130, grasp_finger=1.165, speed=1.5, track_tol=0.015, trace=False)
    _robots = P.L.RobotsLayout(robot_gap=FACING_GAP, crate_rest=-L.rest_x)
    assert abs(_robots.arm_front - _robots.arm_behind_chassis - HARVESTER_FRONT) < 1e-3, "수확 로봇 치수가 놓기 시험의 값과 다르다"
    _lay = _robots.demo_layout(**({} if args.stem_reach is None else {"stem_reach": args.stem_reach}))
    P.configure(_pargs, app, _lay, robots=_robots, robot_path=HV_ARM, crate_path=INFO["crates"][INFO["full_on_robot"]],
                loader_path=INFO["robot"]["root"], carter_path=HV_CARTER, dt=1 / 120)
    # 수확 로봇 차체는 세워 둔다 (이번 흐름에서 움직이지 않는다). 팔은 차체 대신 월드에 묶는다 → 놓기 시험과 같은 고정 베이스 팔
    P.freeze(stage, HV_CARTER)
    _tb = P.world_matrix(stage, HV_ARM + "/base_link")  # 아직 T_BASE = 단위행렬 → 월드 자세
    _rj = UsdPhysics.Joint(stage.GetPrimAtPath(HV_ARM + "/root_joint"))
    _rj.GetBody0Rel().SetTargets([])
    _rj.GetLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in _tb[:3, 3]]))
    _hyaw = float(np.arctan2(_tb[1, 0], _tb[0, 0]))
    _rj.GetLocalRot0Attr().Set(Gf.Quatf(float(np.cos(_hyaw / 2)), 0.0, 0.0, float(np.sin(_hyaw / 2))))
    P.set_base(_tb)
    for _name, _k, _c in (("joint_1", 1e5, 3e3), ("joint_2", 1e5, 3e3), ("joint_3", 8e4, 2.5e3), ("joint_4", 4e4, 1.2e3),
                          ("joint_5", 2e4, 6e2), ("joint_6", 1e4, 3e2)):  # 문혁 수확 시험과 같은 구동 강성
        _jp = stage.GetPrimAtPath(f"{HV_ARM}/joints/{_name}")
        _jp.GetAttribute("drive:angular:physics:stiffness").Set(_k)
        _jp.GetAttribute("drive:angular:physics:damping").Set(_c)
    # 로봇 위 상자는 빈 상자로 시작한다 (장면 파일에는 '찬 상자' 모양·질량으로 들어 있다)
    import crate_asset  # noqa: E402

    _cr = stage.GetPrimAtPath(INFO["crates"][INFO["full_on_robot"]])
    _empty = crate_asset.find_box_usd(False, P.BOX_DIR)
    if _empty is not None and stage.GetPrimAtPath(str(_cr.GetPath()) + "/Model").IsValid():
        stage.GetPrimAtPath(str(_cr.GetPath()) + "/Model").GetReferences().SetReferences([Sdf.Reference(str(_empty))])
        app.update()
        from pxr import Usd  # noqa: E402

        for _q in Usd.PrimRange(stage.GetPrimAtPath(str(_cr.GetPath()) + "/Model")):
            if _q.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(_q).CreateCollisionEnabledAttr(False)
                if _q.IsA(UsdGeom.Mesh):
                    UsdPhysics.MeshCollisionAPI.Apply(_q).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    UsdPhysics.MassAPI(_cr).GetMassAttr().Set(float(cfg.crate_mass))
    # 딸기 지그 (문혁): 팔 왼쪽(+Y, 베드 쪽)에 한 줄로 매단다
    _berry = str(P.BERRY_USD) if P.BERRY_USD.is_file() else None
    # 딸 수 있는 자리 고르기: 줄기 자리를 넉넉히 잡아 놓고, 수확 자세와 자른 뒤 길이 되는 자리에만 딸기를 단다
    _cands = P.L.stem_positions(P.LAYOUT, args.harvest_row if args.harvest == HARVEST_ALL else args.harvest + args.harvest_after)
    _stems, _skipped = [], []
    for _stem in _cands:
        _why = P.harvest_reach(_stem)
        (_skipped if _why else _stems).append((_stem, _why))
    if args.harvest == HARVEST_ALL:
        args.harvest_after = len(_stems) // 3 if args.harvest_after < 0 else min(args.harvest_after, max(len(_stems) - 1, 0))
        N_BEFORE = len(_stems) - args.harvest_after
        # 복귀 뒤에 딸 딸기는 줄 전체에 고루 남긴다 (끝에서부터 3개마다 1개)
        _keep = set(list(range(len(_stems) - 1, -1, -3))[:args.harvest_after])
        _stems = [s for i, s in enumerate(_stems) if i not in _keep] + [s for i, s in enumerate(_stems) if i in _keep]
    else:
        N_BEFORE = min(args.harvest, len(_stems))
        args.harvest_after = min(args.harvest_after, len(_stems) - N_BEFORE)
    print(f"[harvest] 줄기 자리 {len(_cands)}곳 가운데 딸 수 있는 곳 {len(_stems)}곳 (출발 전 {N_BEFORE}개, 복귀 뒤 {args.harvest_after}개)"
          + "".join(f"\n[harvest]   못 따는 자리 x {s[0]:+.3f}: {w}" for s, w in _skipped))
    assert N_BEFORE >= 1, "딸 수 있는 딸기가 없다"
    # 장면에 원래 달린 딸기(Farm/*/Berries, 충돌체가 있다)가 지그와 겹치는 구간은 이 실행에서만 끈다
    _xy = np.array([P.to_world(s)[:2] for s in _cands])
    _lo, _hi = _xy.min(axis=0) - [0.25, 0.20], _xy.max(axis=0) + [0.25, 0.20]
    _bb, _off = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]), []
    for _row in stage.GetPrimAtPath("/World/Farm").GetChildren():
        _bs = _row.GetChild("Berries")
        for _b in (_bs.GetChildren() if _bs.IsValid() else ()):
            _r = _bb.ComputeWorldBound(_b).ComputeAlignedRange()
            if not _r.IsEmpty() and all(_lo[k] <= _r.GetMidpoint()[k] <= _hi[k] for k in (0, 1)):
                _off.append(_b)
    for _b in _off:
        _b.SetActive(False)
    if _off:
        print(f"[harvest] 장면에 원래 달린 딸기 {len(_off)}개를 이 실행에서만 끔 (x {_lo[0]:+.2f}~{_hi[0]:+.2f}, y {_lo[1]:+.2f}~{_hi[1]:+.2f})")
    for _i, (_stem, _) in enumerate(_stems):
        _rig = P.StrawberryRig(stage=stage, cut_mode="dynamic_split", stem_center_world=P.to_world(_stem), fruit_mass=_pargs.fruit_mass,
                               stem_flexibility=_pargs.stem_flexibility, spawn_basket=False, berry_usd_path=_berry, hide_anchor=True,
                               root_path=f"/World/StrawberryRig_{_i}")
        _rig.build()
        RIGS.append((_rig, _stem))
    # 칼날 ↔ 줄기 충돌은 끈다 (자르는 것은 소프트웨어로 한다 — 문혁 시험과 같다)
    _blades = UsdPhysics.CollisionGroup.Define(stage, "/World/CollisionGroups/Blades")
    _blades.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets(
        [Sdf.Path(f"{HV_ARM}/left_triangle_blade"), Sdf.Path(f"{HV_ARM}/right_triangle_blade")])
    _stems = UsdPhysics.CollisionGroup.Define(stage, "/World/CollisionGroups/StrawberryRigs")
    _stems.GetCollidersCollectionAPI().CreateIncludesRel().SetTargets([Sdf.Path(r.root_path) for r, _ in RIGS])
    _blades.CreateFilteredGroupsRel().SetTargets([Sdf.Path("/World/CollisionGroups/StrawberryRigs")])
    if args.harvest_debug:
        from pxr import PhysxSchema, Usd  # noqa: E402

        for _root in [HV_ARM] + [r.root_path for r, _ in RIGS]:
            for _q in Usd.PrimRange(stage.GetPrimAtPath(_root)):
                if _q.HasAPI(UsdPhysics.RigidBodyAPI):
                    PhysxSchema.PhysxContactReportAPI.Apply(_q).CreateThresholdAttr().Set(0.0)
    for _ in range(10):
        app.update()
    print(f"[harvest] 준비: 팔 베이스 월드 {np.round(_tb[:3, 3], 3)}, 딸기 지그 {len(RIGS)}개 (줄기 월드 y {P.to_world(RIGS[0][1])[1]:+.3f}, z {P.to_world(RIGS[0][1])[2]:.3f}),"
          f" 적재 로봇 출발 자세 ({args.route[0]:+.3f}, {args.route[1]:+.3f}, {args.route[2]:.0f}°)")
if args.style != "none":
    import robot_style  # noqa: E402

    _painted = robot_style.apply(stage, args.style, arm=HARVESTER_ROOT + "/M0609" if args.harvester else None,
                                 carter=HARVESTER_ROOT + "/NovaCarter" if args.harvester else None,
                                 loaders=[(INFO["robot"]["root"], "orange")] + ([(ROBOT_B["root"], "teal")] if ROBOT_B else []),
                                 conveyors=["/World/YStation", INFO["robot"]["root"]] + ([ROBOT_B["root"]] if ROBOT_B else []))
    for _ in range(10):
        app.update()
    print(f"[style] {args.style}: 칠한 부품 수 {_painted}")
    if os.environ.get("STYLE_DEBUG") and args.harvester:
        from pxr import Usd, UsdShade  # noqa: E402

        for _root in (HARVESTER_ROOT, HARVESTER_ROOT + "/M0609", HARVESTER_ROOT + "/NovaCarter"):
            print("[style] children of", _root, [c.GetName() for c in stage.GetPrimAtPath(_root).GetChildren()])
        _seen = set()
        for _q in Usd.PrimRange(stage.GetPrimAtPath(HARVESTER_ROOT), Usd.TraverseInstanceProxies()):
            if _q.IsA(UsdGeom.Gprim) and UsdGeom.Imageable(_q).ComputePurpose() != "guide":
                _m = UsdShade.MaterialBindingAPI(_q).ComputeBoundMaterial()[0]
                _key = (str(_q.GetPath()).split("/")[3:5], str(_m.GetPath()) if _m else "-")
                if "StyleLooks" not in _key[1] and str(_key) not in _seen:
                    _seen.add(str(_key))
                    print("[style] not painted:", _q.GetPath(), "|", _key[1])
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
        # sv_sign: 로봇 덱 벨트(articulation 링크)는 표면 속도가 반대로 걸린다 (mir_deck_conveyor.DECK_SV_SIGN)
        prim.GetAttribute(SV_VELOCITY).Set(Gf.Vec3f(v * float(b.get("sv_sign", 1.0)), 0.0, 0.0))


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
if ROBOT_B:
    for _p in ROBOT_B["deck"]["slats"]:
        _slat_x0[_p] = stage.GetPrimAtPath(_p).GetAttribute("xformOp:translate").Get()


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


_lock_state = [None]  # 지금 다루는 적재 로봇(activate 로 고른다)의 잠금 상태
ROBOT = INFO["robot"]  # 지금 다루는 적재 로봇의 prim 정보


def set_lock(crate_id):
    """잠금 관절 (덱 벨트 ↔ 상자). crate_id = None 이면 해제."""
    if _lock_state[0] == crate_id:
        return
    _lock_state[0] = crate_id
    lock = stage.GetPrimAtPath(ROBOT["lock"])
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


_IN_BG = [False]
_print = print


def print(*a, **k):  # noqa: A001  뒤에서 도는 임무(적재 로봇 주행)가 찍는 줄 앞에 로봇 이름을 붙여 팔의 기록과 구분한다
    if _IN_BG[0] and a and ACT is not None:
        a = (f"<{ACT.name[-1]}> {a[0]}", *a[1:])
    _print(*a, **k)


BG: list = []  # 뒤에서 도는 임무 (제너레이터). 물리 한 칸마다 한 걸음씩 나아간다 → 팔이 움직이는 동안 적재 로봇도 같이 간다


def step_world():
    """물리 한 칸. GUI 에서는 RENDER_EVERY 칸마다 화면을 그린다. 그 전에 뒤에서 도는 임무를 한 걸음씩 진행한다."""
    _IN_BG[0] = True
    for g in list(BG):
        try:
            next(g)
        except StopIteration:
            BG.remove(g)
    _IN_BG[0] = False
    _tick[0] += 1
    world.step(render=RENDER and _tick[0] % RENDER_EVERY == 0)


def run(gen):
    """임무(제너레이터)를 앞에서 끝까지 돌리고 그 반환값을 돌려준다."""
    try:
        while True:
            next(gen)
            step_world()
    except StopIteration as e:
        return e.value


for _ in range(int(1.0 / DT)):  # 상자가 벨트 위에 내려앉을 때까지
    step_world()

if args.shot:
    from isaacsim.core.utils.viewports import set_camera_view  # noqa: E402
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport  # noqa: E402

    _hx, _hy2 = (args.harvester[0], args.harvester[1]) if args.harvester else (dock[0], dock[1])
    _eye = args.shot_eye or [_hx + 2.4, _hy2 - 0.25, 2.1, _hx - 0.2, _hy2 + 0.1, 0.65]
    set_camera_view(eye=np.array(_eye[:3]), target=np.array(_eye[3:]))
    for _ in range(90):  # 화면이 다 그려질 때까지
        world.step(render=True)
    capture_viewport_to_file(get_active_viewport(), os.path.abspath(args.shot))
    for _ in range(30):
        app.update()
    print(f"[shot] 화면 저장: {os.path.abspath(args.shot)}")
    app.close()
    sys.exit(0)
full_id = INFO["full_on_robot"]
ctrl = ExchangeController(L, on_robot=full_id, b_queue=list(INFO["b_queue"]))

# ----- 적재 로봇 주행 (--drive, --route) -----
DRIVE = args.drive > 0 or bool(args.route)
if DRIVE:
    assert ROBOT.get("mounted"), "--drive 는 MiR250 차체 장면에서만 쓴다 (--mir box 장면의 덱은 도킹 자세에 고정돼 있다)"
    assert args.mode == "surface", "--drive 는 --mode surface 에서만 쓴다"
    from isaacsim.core.prims import SingleArticulation  # noqa: E402
    from isaacsim.core.utils.types import ArticulationAction  # noqa: E402

    import docking as dk  # noqa: E402
    import mir_deck_conveyor as md  # noqa: E402

    sys.path.insert(0, str(md.SIM_DIR))
    from mir250_asset import LEFT_WHEEL_JOINT, MIR250, RIGHT_WHEEL_JOINT  # noqa: E402

    DOCK_YAW_DEG = INFO["station"]["dock_yaw_deg"]


class Loader:
    """적재 로봇 한 대의 상태: prim, 바퀴, 실은 상자, 잠금, 주행 기록."""

    def __init__(self, name: str, info: dict, crate_id):
        self.name, self.info, self.crate = name, info, crate_id
        self.lock_state = [crate_id]  # USD 의 잠금 관절은 처음에 실린 상자에 걸려 있다
        self.log = {"crate": 0.0, "module": 0.0}  # 주행 중 최대 어긋남 [m]: 상자 ↔ 덱 자리, 모듈 ↔ 차체
        self.start = None  # 출발 자세 (돌아올 자리·방향)
        self.n_loaded = 0  # 지금 실은 상자에 놓은 딸기 수
        self.mir = self.base = self.module = self.wheels = None
        if DRIVE:
            self.mir = SingleArticulation(info["mir_prim"], name=f"mir_{name}")
            self.mir.initialize()
            self.wheels = np.array([self.mir.get_dof_index(LEFT_WHEEL_JOINT), self.mir.get_dof_index(RIGHT_WHEEL_JOINT)])
            self.base = SingleRigidPrim(info["base_link"], name=f"base_{name}")
            self.module = SingleRigidPrim(info["module_prim"], name=f"module_{name}")

    def pose(self) -> tuple:
        p, q = self.base.get_world_pose()
        return float(p[0]), float(p[1]), _yaw(q)

    def stop(self):
        self.mir.apply_action(ArticulationAction(joint_velocities=np.zeros(2), joint_indices=self.wheels))


LOADERS = [Loader("loader_A", INFO["robot"], full_id)] + ([Loader("loader_B", ROBOT_B, "full_1")] if ROBOT_B else [])
ACT = None  # 지금 다루는 적재 로봇. 아래 주행·도킹·교환 함수는 모두 이 로봇을 움직인다 (임무는 한 번에 한 대만 돈다)
mir = base = module = WHEELS = drive_log = None


def activate(r: Loader):
    """이 로봇을 '지금 다루는 로봇' 으로 고른다: 바퀴·자세·잠금·덱 벨트가 이 로봇 것으로 바뀐다."""
    global ACT, ROBOT, mir, base, module, WHEELS, drive_log, _lock_state
    ACT, ROBOT, mir, base, module, WHEELS, drive_log, _lock_state = r, r.info, r.mir, r.base, r.module, r.wheels, r.log, r.lock_state
    BELTS["deck"] = r.info["deck"]  # 교환대가 굴리는 덱 벨트 = 이 로봇의 덱 벨트
    _belt_v.pop("deck", None)


activate(LOADERS[0])


def _yaw(q) -> float:
    return float(np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))


def robot_error() -> np.ndarray:
    """도킹 오차 (ex, ey, eyaw[rad]). 실제 시스템에서는 TF (교환대 ← 로봇) 자리."""
    p, q = base.get_world_pose()
    return dk.dock_error((p[0], p[1], _yaw(q)), dock, DOCK_YAW_DEG)


def set_wheels(v: float, w: float):
    wl, wr = dk.wheel_speeds(v, w, MIR250.wheel_radius, MIR250.wheel_base)
    mir.apply_action(ArticulationAction(joint_velocities=np.array([wl, wr]), joint_indices=WHEELS))


def watch_carried(crate_id):
    """주행 중 확인: 잠긴 상자가 덱 자리에, 모듈이 차체에 붙어 있는가 (최대 어긋남을 기록)."""
    e = robot_error()
    c, s_ = np.cos(e[2]), np.sin(e[2])
    mp, _ = module.get_world_pose()
    m_st = R.T @ (np.asarray(mp[:2]) - dock[:2])  # 모듈 원점 = 덱 좌표계 원점
    drive_log["module"] = max(drive_log["module"], float(np.hypot(*(m_st - e[:2]))))
    if crate_id is not None:
        x, y, _ = read_poses()[crate_id]
        dx, dy = x - e[0], y - e[1]
        in_deck = np.array([c * dx + s_ * dy, -s_ * dx + c * dy])  # 덱 좌표계에서 본 상자
        drive_log["crate"] = max(drive_log["crate"], float(np.hypot(in_deck[0] - L.rest_x, in_deck[1])))


def drive_line(x_goal: float, crate_id, max_s: float = 60.0) -> np.ndarray:
    """교환대 축을 따라 도킹 오차 ex = x_goal 인 곳까지 간 뒤 멈춘다."""
    cfg_d, t, still = dk.DockConfig(), 0.0, 0.0
    while app.is_running() and t < max_s:
        e = robot_error()
        arrived = abs(e[0] - x_goal) < 0.01
        v, w = (0.0, 0.0) if arrived else dk.line_cmd(e[0], e[1], e[2], x_goal, cfg_d, align=False)
        set_wheels(v, w)
        watch_carried(crate_id)
        step_world()
        t += DT
        still = still + DT if arrived and float(np.linalg.norm(base.get_linear_velocity()[:2])) < cfg_d.stop_speed else 0.0
        if still >= cfg_d.settle_s:
            break
    return robot_error()


def drive_dock(crate_id) -> bool:
    """도킹: 접근 → 정지 → 오차 판정 → (재도킹). 성공하면 True. (제너레이터: 물리 한 칸마다 yield)"""
    dc = dk.DockingController()
    dc.start()
    t, last = 0.0, None
    while app.is_running() and not dc.done:
        e = robot_error()
        v, w = dc.step(e, float(np.linalg.norm(base.get_linear_velocity()[:2])), DT)
        if dc.state != last:
            print(f"[docking]   t={t:6.2f}s  {dc.state.value:9s} 재시도 {dc.retry_count}  오차 x {1e3 * e[0]:+8.1f} mm  y {1e3 * e[1]:+6.1f} mm"
                  f"  yaw {np.rad2deg(e[2]):+5.2f}°")
            last = dc.state
        set_wheels(v, w)
        watch_carried(crate_id)
        yield
        t += DT
    set_wheels(0.0, 0.0)
    return dc.docked


ROADS = {}  # 도로 지도·예약 관리자 (가는 길과 돌아오는 길이 같이 쓴다)
harvester = None
if args.harvester:
    # 좌표는 USD 에서 읽기만 한다. SingleRigidPrim 으로 감싸면 차체 프림에 속성을 써서 visual 이 다시 만들어지고,
    # 그때 물리 뷰(tensor view)가 깨져 그 뒤의 속도 읽기가 전부 오류가 된다 (12-14 실측)
    harvester = stage.GetPrimAtPath(HARVESTER_ROOT + "/NovaCarter/chassis_link")
    harvest_log = {"yaw": 0.0, "start": None, "moved": 0.0, "closest": np.inf}  # 수확 로봇: 처음 자리, 거기서 움직인 최대 거리, 적재 로봇과의 최소 거리


def robot_pose() -> tuple:
    return ACT.pose()


def harvester_xy():
    """수확 로봇의 지금 좌표 (시뮬레이션에서 읽는다). 실제 시스템에서는 /harvest/odom + TF 자리."""
    if harvester is None:
        return None
    m = omni.usd.get_world_transform_matrix(harvester)
    p = m.ExtractTranslation()
    ax = m.TransformDir(Gf.Vec3d(1, 0, 0))  # 수확 로봇의 앞 방향
    harvest_log["yaw"] = float(np.arctan2(ax[1], ax[0]))
    xy = np.array([float(p[0]), float(p[1])])
    if harvest_log["start"] is None:
        harvest_log["start"] = xy
    harvest_log["moved"] = max(harvest_log["moved"], float(np.linalg.norm(xy - harvest_log["start"])))
    b = robot_pose()
    harvest_log["closest"] = min(harvest_log["closest"], float(np.hypot(b[0] - xy[0], b[1] - xy[1])))
    return float(xy[0]), float(xy[1])


def loader_end(yaw: float, h_xy) -> float:
    """적재 로봇 base_link 에서 수확 로봇 쪽 차체 끝까지의 거리 (앞 끝을 대고 있으면 LOADER_FRONT)."""
    b = robot_pose()
    toward = np.cos(yaw) * (h_xy[0] - b[0]) + np.sin(yaw) * (h_xy[1] - b[1])
    return LOADER_FRONT if toward > 0 else LOADER_REAR


def other_robots() -> dict:
    others = {f"other_{i}": tuple(o) for i, o in enumerate(args.other)}
    for r in LOADERS:  # 서 있는 다른 적재 로봇
        if r is not ACT:
            others[r.name] = r.pose()[:2]
    h = harvester_xy()
    if h is not None:
        # 막힘 판정에는 차체 가운데를 중심으로 한 원을 쓴다 (원점은 앞바퀴 축이라 그대로 쓰면 뒤쪽이 원 밖으로 나간다)
        yaw = harvest_log["yaw"]
        others["harvest"] = (h[0] + HARVESTER_MID * np.cos(yaw), h[1] + HARVESTER_MID * np.sin(yaw), HARVESTER_RADIUS)
    return others


def load_roads():
    if not ROADS:
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(args.roads)))))
        from strawberry_transport.core.road_graph import RoadGraph
        from strawberry_transport.core.traffic import TrafficManager

        graph = RoadGraph.load(args.roads)
        d = graph.nodes["D"]
        assert np.hypot(d.x - ROBOT["base_docked"][0], d.y - ROBOT["base_docked"][1]) < 0.01, "도로 지도의 D 가 이 장면의 도킹 자리와 다르다"
        ROADS.update(graph=graph, traffic=TrafficManager.for_graph(graph))
    return ROADS["graph"], ROADS["traffic"]


def drive_route(crate_id) -> bool:
    """도로 지도를 따라 도킹 접근점(S)까지 간다. 도착하면 True."""
    graph, traffic = load_roads()
    from strawberry_transport.core.transport import TransportConfig, TransportController

    # 이 데모의 수확 로봇은 서 있으므로 기다려도 길이 열리지 않는다 → 멀리 도는 길이라도 바로 간다 (기본은 15 s 기다려 본다)
    tc = TransportController(ACT.name, graph, traffic, cfg=TransportConfig(detour_patience_s=0.0))
    tc.start("S", float(ROBOT["base_docked"][2]))
    n_log, pose = 0, None
    while app.is_running() and not tc.done:
        p, q = base.get_world_pose()
        pose = (float(p[0]), float(p[1]), _yaw(q))
        speed = float(np.linalg.norm(base.get_linear_velocity()[:2]))
        v, w = tc.step(pose, speed, float(base.get_angular_velocity()[2]), other_robots(), DT)
        for t, state, note in tc.log[n_log:]:
            print(f"[route]   t={t:6.2f}s  {state:9s} {note}  | 로봇 x {pose[0]:+.3f} y {pose[1]:+.3f} yaw {np.rad2deg(pose[2]):+7.2f}°")
            if state == "DRIVING" and tc.route is not None and tc.leg_index == 0:
                print(f"[route]   경로 (예상 {tc.route.cost:.1f} s, 회전 {tc.route.turns}회): {' → '.join(tc.route.edges)}"
                      f"  | 막힌 구간 {sorted(tc.route.blocked_edges)} 교차점 {sorted(tc.route.blocked_nodes)}")
        n_log = len(tc.log)
        set_wheels(v, w)
        watch_carried(crate_id)
        yield
    set_wheels(0.0, 0.0)
    s_node = graph.nodes["S"]
    print(f"[route] {'도착' if tc.arrived else '실패 ' + tc.error_code}: {tc.t:.1f} s, 접근점 오차 x {1e3 * (pose[0] - s_node.x):+.1f} mm"
          f" y {1e3 * (pose[1] - s_node.y):+.1f} mm yaw {np.rad2deg(pose[2] - ROBOT['base_docked'][2]):+.2f}°,"
          f" 중심선에서 최대 {1e3 * tc.max_lateral_seen:.1f} mm (통로 옆 여유 {1e3 * min(graph.min_clearance(e) for e in graph.edges):.0f} mm)"
          f" | 주행 중 최대 어긋남: 상자 ↔ 덱 {1e3 * drive_log['crate']:.2f} mm, 모듈 ↔ 차체 {1e3 * drive_log['module']:.2f} mm")
    return tc.arrived


def drive_return(crate_id, start_pose) -> bool:
    """교환 뒤: 도킹 해제 → 통로의 복귀 자리 (flowchart LE20 ~ LE25). 도착하면 True."""
    graph, traffic = load_roads()
    from strawberry_transport.core import return_trip as rt

    start_slot = rt.slot_at(graph, start_pose[:2])
    assert start_slot is not None, "출발 자리가 통로 위가 아니라서 복귀 자리를 정할 수 없다"
    h0 = harvester_xy()
    if h0 is not None:  # 수확 로봇이 있으면 그 옆 자리: 출발할 때와 같은 쪽, 같은 간격
        hp = graph.project_on(h0, start_slot.edge)
        side = 1 if start_slot.s > hp.s else -1
        rcfg = rt.ReturnConfig(gap=abs(start_slot.s - hp.s))
        body_gap = rcfg.gap - loader_end(start_pose[2], h0) - (HARVESTER_FRONT if side * np.cos(harvest_log["yaw"]) > 0 else HARVESTER_REAR)
        print(f"[return] 복귀 자리 = 수확 로봇 ({h0[0]:+.3f}, {h0[1]:+.3f}) 에서 통로 {'동' if side > 0 else '서'}쪽으로 {rcfg.gap:.3f} m"
              f" (두 차체 사이 틈 {body_gap:.3f} m)")
    else:
        rcfg = rt.ReturnConfig()
        print(f"[return] 수확 로봇 좌표 없음 → 출발했던 자리 ({start_slot.x:+.3f}, {start_slot.y:+.3f}) 로 돌아간다")
    # 정지점 id 는 로봇마다 다르게 둔다: 서 있는 로봇이 자기 자리를 예약한 채로 있어서, 같은 이름이면 다른 로봇의 복귀가 막힌다
    from strawberry_transport.core.transport import TransportConfig

    # 가는 길과 같이: 수확 로봇이 서 있어 기다려도 막힌 길이 열리지 않으므로 멀리 도는 길이라도 바로 간다
    rc = rt.ReturnController(ACT.name, graph, traffic, cfg=rcfg, stop_node=f"{rt.STOP_NODE}.{ACT.name}",
                             transport_cfg=TransportConfig(detour_patience_s=0.0))
    # 출발 전 확인 (LE20): 빈 상자가 덱 자리에 있다 · 잠금이 걸려 있다 · 벨트가 멈췄다
    p = read_poses().get(crate_id) if crate_id else None
    on_deck = p is not None and abs(p[0] - L.rest_x) < 0.02 and abs(p[1]) < 0.02
    locked = crate_id is not None and _lock_state[0] == crate_id
    stopped = all(v == 0.0 for v in _belt_v.values())
    print(f"[undock] 출발 전 확인: 빈 상자 {crate_id} 덱 자리 {'OK' if on_deck else 'NG'}, 잠금 {'OK' if locked else 'NG'}, 벨트 정지 {'OK' if stopped else 'NG'}")
    drive_log["crate"] = drive_log["module"] = 0.0
    rc.start(float(start_pose[2]), on_deck, locked, stopped)
    n_log, pose, t_undock = 0, robot_pose(), None
    assert world.physics_sim_view.is_valid, "물리 뷰가 깨졌다 (속도를 읽을 수 없다)"
    while app.is_running() and not rc.done:
        pose = robot_pose()
        speed = float(np.linalg.norm(base.get_linear_velocity()[:2]))
        h = harvester_xy()
        slot = rt.formation_slot(graph, h, side, rcfg) if h is not None else start_slot
        v, w = rc.step(pose, speed, float(base.get_angular_velocity()[2]), other_robots(), slot, DT, crate_ok=drive_log["crate"] < 0.02)
        for t, state, note in rc.log[n_log:]:
            tag = "undock" if state == "UNDOCKING" else "return"
            print(f"[{tag}]   t={t:6.2f}s  {state:9s} {note}  | 로봇 x {pose[0]:+.3f} y {pose[1]:+.3f} yaw {np.rad2deg(pose[2]):+7.2f}°")
            if state == "RETURNING" and t_undock is None:
                t_undock = t
            if "DRIVING" in note and rc.transport.route is not None and rc.transport.leg_index == 0:
                r = rc.transport.route
                print(f"[return]   경로 (예상 {r.cost:.1f} s, 회전 {r.turns}회): {' → '.join(r.edges)}"
                      f"  | 막힌 구간 {sorted(r.blocked_edges)} 교차점 {sorted(r.blocked_nodes)}")
        n_log = len(rc.log)
        set_wheels(v, w)
        watch_carried(crate_id)
        yield
    set_wheels(0.0, 0.0)
    pose = robot_pose()
    if rc.slot is not None:
        print(f"[return] {'도착' if rc.arrived else '실패 ' + rc.error_code}: 전체 {rc.t:.1f} s (도킹 해제 {t_undock or 0.0:.1f} s),"
              f" 복귀 자리 오차 x {1e3 * (pose[0] - rc.slot.x):+.1f} mm y {1e3 * (pose[1] - rc.slot.y):+.1f} mm"
              f" yaw {np.rad2deg(pose[2] - start_pose[2]):+.2f}°, 재계획 {rc.retries}회, 자리 갱신 {rc.retargets}회,"
              f" 중심선에서 최대 {1e3 * max(rc.max_lateral_seen, rc.undock_max_lateral):.1f} mm"
              f" | 주행 중 최대 어긋남: 상자 ↔ 덱 {1e3 * drive_log['crate']:.2f} mm, 모듈 ↔ 차체 {1e3 * drive_log['module']:.2f} mm")
    else:
        print(f"[return] 실패 {rc.error_code}: {rc.log[-1][2]}")
    if harvester is not None:
        h = harvester_xy()
        front = np.cos(harvest_log["yaw"]) * (pose[0] - h[0]) + np.sin(harvest_log["yaw"]) * (pose[1] - h[1])
        end_gap = (front - HARVESTER_FRONT if front > 0 else -front - HARVESTER_REAR) - loader_end(pose[2], h)
        print(f"[return] 수확 로봇: 처음 자리에서 최대 {1e3 * harvest_log['moved']:.1f} mm 움직임, 적재 로봇 중심과의 최소 거리 {harvest_log['closest']:.3f} m,"
              f" 도착 뒤 두 차체 사이 틈 {1e3 * end_gap:.0f} mm")
    return rc.arrived


# ----- 수확 → 적재 (--harvest) -----
PSIM = [None]
LOADED: dict = {}  # 상자 id → 그 상자에 놓은 딸기 지그


def berries_in(crate_id) -> tuple:
    """그 상자에 놓았던 딸기 가운데 지금 상자 안에 있는 수, 놓았던 수."""
    rigs = LOADED.get(crate_id, [])
    d = crate_asset.load_dims(P.BOX_DIR)
    seat = P.L.seat_from_bottom(P.world_matrix(stage, INFO["crates"][crate_id]), d.floor_t)
    sv = SERVICES[crate_id]
    n = sum(bool(P.L.inside_crate(P.L.to_frame(seat, P.fruit_pos(r)), sv.crate.inner_x, sv.crate.inner_y, sv.crate.depth)) for r in rigs)
    return n, len(rigs)


SERVICES: dict = {}
TOUCH = {"fruit": None, "hits": {}, "sub": None}


def _on_touch(headers, data):
    """(--harvest-debug) 옮기는 동안 팔 또는 손에 든 딸기가 다른 것에 실제로 닿은 기록."""
    from pxr import PhysicsSchemaTools

    f = TOUCH["fruit"]
    if f is None:
        return
    arm = HARVESTER_ROOT + "/M0609"
    for h in headers:
        a, b = str(PhysicsSchemaTools.intToSdfPath(h.actor0)), str(PhysicsSchemaTools.intToSdfPath(h.actor1))
        if a.startswith(arm) == b.startswith(arm) and f not in (a, b):
            continue  # 팔끼리, 또는 팔·딸기와 무관한 접촉
        if f in (a, b) and (a.startswith(arm) or b.startswith(arm)):
            continue  # 손이 딸기를 쥐고 있는 접촉
        ks = range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data)
        imp = max((float(np.linalg.norm(list(data[k].impulse))) for k in ks), default=0.0)
        if imp > 0.0 or any(float(data[k].separation) <= 0.0 for k in ks):
            rec = TOUCH["hits"].setdefault(f"{a} <-> {b}", [PSIM[0].time, 0.0])
            rec[1] = max(rec[1], imp)


def report_berries(crate_id, when: str) -> int:
    n, total = berries_in(crate_id)
    print(f"[berries] {when}: 상자 {crate_id} 안 {n}/{total}개")
    return n


def harvest_berries(count: int, crate_id) -> tuple[int, int, str]:
    """수확 로봇 팔이 딸기를 최대 count 개 잘라 crate_id 상자에 놓는다. (상자 안에 들어간 수, 딴 수, 멈춘 이유)를 돌려준다.

    멈추는 조건: 맡은 딸기를 다 땀 / 상자 가득 참 (상자 장부가 FULL — 실제 시스템의 출발 신호와 같다).
    """
    from strawberry_place.core.collision_world import CollisionWorld, crate_boxes
    from strawberry_place.core.place_path import PlaceParams
    from strawberry_place.core.place_sequence import PlaceSequence
    from strawberry_place.core.reachability import ShootParams, build_reach_table

    P.STEP_HOOK = step_world
    if PSIM[0] is None:
        PSIM[0] = P.Sim(stage)
        PSIM[0].start()
    psim = PSIM[0]
    done = LOADED.setdefault(crate_id, [])

    def placed_centers(t_seat):
        out, inv = [], np.linalg.inv(t_seat)
        for r in done:
            body = P.world_matrix(stage, r.active_fruit_prim_path)
            if P.L.inside_crate(P.L.to_frame(t_seat, body[:3, 3]), services.crate.inner_x, services.crate.inner_y, services.crate.depth):
                out.extend(P.L.berry_spheres(inv @ body, P.FRUIT_RADIUS, 0.010, P.HeldBerry.STEM_LEN, 0.0016))
        return out

    services = SERVICES[crate_id] = P.DemoServices(psim, placed_centers, crate_path=INFO["crates"][crate_id])
    crate = services.crate
    world_factory = lambda pose: CollisionWorld(P.ARM, crate_boxes(pose, crate.inner_x, crate.inner_y, crate.depth))  # noqa: E731
    pose0 = services.crate_pose()
    world0 = world_factory(pose0)
    table = build_reach_table(P.ARM, pose0, [z.center for z in services.grid.zones], services.grid.open_axis,
                              is_free=lambda q: not world0.check(q, with_berry=False, tool_margin=0.003, released=True))
    unreachable = sorted(set(range(len(services.grid.zones))) - set(table.reachable_ids))
    services.book.unreachable.update(unreachable)
    k, base_p = P.ARGS.speed, PlaceParams()
    params = PlaceParams(crate_depth=crate.depth, joint_speed_scale=min(base_p.joint_speed_scale * k, 1.0), retreat_speed=base_p.retreat_speed * k,
                         descend_speed=base_p.descend_speed * k, ascend_speed=base_p.ascend_speed * k, tcp_accel=base_p.tcp_accel * k * k)
    print(f"[harvest] 상자 {crate_id}: 상자 자리(팔 기준) {np.round(pose0[:3, 3], 3)}, 닿는 구역 {len(table.reachable_ids)}/{len(services.grid.zones)}"
          + (f" (닿지 않아 뺀 구역 {unreachable})" if unreachable else ""))
    t0, ok, tried, why_stop = psim.time, 0, 0, "딸 딸기를 다 땀"
    for _ in range(count):
        if not RIGS:
            break
        if services.book.status().status == "FULL":
            why_stop = "상자 가득 참"
            break
        tried += 1
        rig, stem = RIGS.pop(0)
        h = P.harvest(psim, rig, stem)
        if not h["ok"]:
            print(f"[harvest]   t={psim.time - t0:6.1f}s  수확 실패: {h.get('why')}")
            psim.ramp(psim.q, 0.0, 0.3)
            psim.run(0.5)
            continue
        ex = P.IsaacExecutor(psim, lambda rig=rig: P.fruit_pos(rig), P.ARGS.track_tol, services.crate_pose)
        if args.harvest_debug:
            if TOUCH["sub"] is None:
                from omni.physx import get_physx_simulation_interface

                TOUCH["sub"] = get_physx_simulation_interface().subscribe_contact_report_events(_on_touch)
            TOUCH["fruit"], t_move = rig.active_fruit_prim_path, psim.time
            TOUCH["hits"].clear()
        out = PlaceSequence(P.ARM, services, ex, params, world_factory, shoot=ShootParams(eyes=P.L.LONG_SHOOT_EYES)).run(f"task-{len(done):03d}")
        psim.run(1.0)  # 놓인 딸기가 가라앉을 시간
        done.append(rig)
        if args.harvest_debug:
            TOUCH["fruit"] = None
            for pair, (t_hit, imp) in sorted(TOUCH["hits"].items(), key=lambda kv: kv[1][0])[:6]:
                print(f"[touch]     놓기 시작 +{t_hit - t_move:5.2f}s  충격량 {imp:.3f}  {pair.replace('/World/', '')}")
            for row in ex.log[:2]:
                print(f"[touch]     {row['event']}: 손에서 딸기까지 {1e3 * row['side']:.0f} mm")
        pos = P.L.to_frame(services.crate_pose(), P.fruit_pos(rig))
        inside = bool(P.L.inside_crate(pos, crate.inner_x, crate.inner_y, crate.depth))
        ok += int(out.success and inside)
        if not out.success:
            print(f"[harvest]     놓기 실패 이유: {out.message}")
        print(f"[harvest]   t={psim.time - t0:6.1f}s  절단 OK → 놓기 {'OK' if out.success else 'NG ' + out.error_code} 구역 {out.zone_id},"
              f" 상자 안 {'O' if inside else 'X'} (상자 좌표 {np.round(pos * 1000).astype(int).tolist()} mm), 손목 오차 최대 {1e3 * ex.max_track:.1f} mm")
    # 팔을 접어 세운다 (적재 로봇이 드나들 때 상자 위에 팔이 없게)
    psim.ramp(np.zeros(6), 0.0, 2.5)
    psim.run(0.5)
    body = {k2: v for k2, v in psim.body_contacts.items()}
    st = services.book.status()
    print(f"[harvest] 끝 ({why_stop}): {ok}/{tried}개가 상자 안, {psim.time - t0:.1f} s, 상자 상태 {st.status} 채움 비율 {st.fill_ratio:.3f},"
          f" 팔 ↔ 차체 접촉 {body or '없음'}, 물리 뷰 {'정상' if world.physics_sim_view.is_valid else '깨짐'}")
    return ok, tried, why_stop


def drive_out(crate_id, label: str):
    e = drive_line(-args.drive, crate_id)
    print(f"[docking] {label}: 후진 {args.drive:.2f} m → 로봇 x {e[0]:+.3f} m  y {1e3 * e[1]:+.1f} mm  yaw {np.rad2deg(e[2]):+.2f}°"
          f" | 주행 중 최대 어긋남: 상자 ↔ 덱 {1e3 * drive_log['crate']:.2f} mm, 모듈 ↔ 차체 {1e3 * drive_log['module']:.2f} mm")


sim = None
if args.mode == "scripted":
    for path in INFO["crates"].values():
        stage.GetPrimAtPath(path).GetAttribute("physics:kinematicEnabled").Set(True)
    set_lock(None)
    sim = BeltFieldSim(L, {cid: np.array([p[0], p[1], np.deg2rad(p[2])]) for cid, p in read_poses().items()})

pivot_yaw = 0.0  # 피벗 실제 각도 [deg]. 실제 장치에서는 엔코더 값
exit_code = 0
SUMMARY, SHORT = [], []
if DRIVE:
    for _r in LOADERS:
        _r.start = _r.pose()
        _r.stop()


def exchange(cycle: int, full_id):
    """교환대에서 찬 상자를 내리고 빈 상자를 받는다. 성공하면 True. (제너레이터)"""
    global pivot_yaw
    if ctrl.on_robot != full_id:  # 다른 적재 로봇이 도킹했다: 교환대 제어기에 지금 덱 위 상자를 알려 준다 (실제로는 도킹 때 받는 정보)
        ctrl.on_robot, ctrl.locked, ctrl.lock_id = full_id, True, full_id
    coord = TransferCoordinator(ctrl, f"demo_{ACT.name}_{cycle}")
    if not coord.start(full_id):
        print(f"[y_station] 교환 {cycle + 1} 시작 불가: {coord.error}")
        return False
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
        yield
        t += DT
    set_belts({})
    poses = sim.poses() if sim else read_poses()
    p = poses.get(ctrl.on_robot or "", None)
    if coord.ok and p is not None:
        a = poses[ctrl.a_stored[-1]]
        print(f"[y_station] 교환 {cycle + 1} 완료 {t:.1f}s — 로봇 위 상자 오차: x {1e3 * (p[0] - L.rest_x):+.1f} mm, y {1e3 * p[1]:+.1f} mm,"
              f" yaw {p[2]:+.2f}° / 가지 A 상자 yaw {a[2]:+.2f}° (목표 {L.branch_yaw_deg('A'):+.1f}°)")
        return True
    print(f"[y_station] 교환 {cycle + 1} 실패: {coord.error or 'TIMEOUT'} (phase {ctrl.phase.value}, 멈춘 단계 {ctrl._fault[2].value if ctrl._fault else '-'})")
    for cid, q in poses.items():
        print(f"    {cid}: x {q[0]:+.3f} y {q[1]:+.3f} yaw {q[2]:+.1f}°")
    return False


def trip(r: Loader, res: dict):
    """적재 로봇 한 대의 왕복: (이동 →) (도킹 →) 교환 (→ 복귀). res["ok"] 에 결과를 남긴다. (제너레이터)"""
    activate(r)
    res.update(ok=False, done=False, summary=[])
    tag = f"{r.name[-1]}: " if len(LOADERS) > 1 else ""
    try:
        for cycle in range(args.cycles):
            full_id = r.crate
            if args.route:
                if not (yield from drive_route(full_id)):
                    print("[route] 접근점에 가지 못했다 → 도킹·교환을 시작하지 않는다")
                    return
            if args.harvest:
                report_berries(full_id, "접근점 도착")
            if DRIVE:
                if args.drive > 0:
                    drive_out(full_id, f"교환 {cycle + 1} 전")
                if not (yield from drive_dock(full_id)):
                    print(f"[docking] 교환 {cycle + 1} " + ("도킹 실패 → 교환을 시작하지 않는다" if app.is_running()
                                                          else "도킹 중에 시뮬레이션 창이 닫혀 멈췄다 (도킹 실패가 아니다)"))
                    return
            if not (yield from exchange(cycle, full_id)):
                return
            if args.harvest:
                n_end = report_berries(full_id, "교환 뒤 (교환대 가지 A)")
                print(f"[berries] 놓은 {r.n_loaded}개 가운데 {n_end}개가 교환대까지 갔다 → {'합격' if n_end == r.n_loaded else '불합격'}")
                res["summary"].append(f"{tag}이동·교환 뒤 상자 안 {n_end}/{r.n_loaded}개")
                if n_end != r.n_loaded:
                    return
            r.crate, r.n_loaded = ctrl.on_robot, 0  # 다음 회차: 방금 받은 상자를 채워 온 것으로 본다
        if args.route and not args.no_return:
            if not (yield from drive_return(r.crate, r.start)):
                return
            res["summary"].append(f"{tag}복귀 완료")
        res["ok"] = True
    finally:
        if DRIVE:
            r.stop()
        res["done"] = True


def harvest_into(r: Loader, count: int, when: str) -> None:
    """팔이 딸기를 최대 count 개 따서 r 의 상자에 놓고 결과를 적는다."""
    got, tried, why = harvest_berries(count, r.crate)
    r.n_loaded += got
    tag = f"{r.name[-1]} " if len(LOADERS) > 1 else ""
    print(f"[harvest] {tag}{when}: {why}")
    report_berries(r.crate, f"{tag}{when}")
    SUMMARY.append(f"{tag}{when} 수확·적재 {got}/{tried}개 ({why})")
    SHORT.append(got != tried)  # 놓친 딸기가 있어도 주행·교환은 실린 것만으로 계속 확인한다


def wait_trip(res: dict) -> bool:
    while app.is_running() and not res["done"]:
        step_world()
    SUMMARY.extend(res.get("summary", []))
    return bool(res.get("ok"))


if len(LOADERS) == 2:
    # ----- 적재 로봇 2대 교대: 팔은 쉬지 않고, 한 대가 교환하러 간 동안 다른 대의 상자에 놓는다 -----
    A, B = LOADERS
    _n = len(RIGS)
    n_a1 = (_n * 2 + 4) // 5  # 닿는 딸기를 A → B → A 순서로 4 : 3 : 3 쯤으로 나눈다
    n_b = (_n - n_a1 + 1) // 2
    print(f"[전체] 적재 로봇 2대: 딸기 {_n}개를 A {n_a1}개 → B {n_b}개 → A(새 상자) {_n - n_a1 - n_b}개 로 나눈다")
    harvest_into(A, n_a1, "출발 전")
    res_a, res_b = {}, {}
    print("[전체] A 출발 → 팔은 B 상자에 놓는다")
    BG.append(trip(A, res_a))
    harvest_into(B, n_b, "출발 전")
    ok = wait_trip(res_a)
    if ok:
        print("[전체] A 복귀, B 출발 → 팔은 A 의 새 상자에 놓는다")
        BG.append(trip(B, res_b))
        harvest_into(A, len(RIGS), "복귀 뒤 새 상자")
        ok = wait_trip(res_b)
    exit_code = int(not ok)
else:
    A = LOADERS[0]
    if args.harvest:
        harvest_into(A, N_BEFORE, "출발 전")
    res_a = {}
    run(trip(A, res_a))
    SUMMARY.extend(res_a["summary"])
    exit_code = int(not res_a["ok"])
    if exit_code == 0 and args.route and not args.no_return and args.harvest and args.harvest_after:
        harvest_into(A, len(RIGS), "복귀 뒤 새 상자")
if args.harvest:
    exit_code = exit_code or int(any(SHORT))
    # app.close() 가 프로세스를 바로 끝내 종료 코드가 남지 않으므로 결과를 글로 남긴다
    if not app.is_running():
        print("[전체] 중단: 끝나기 전에 시뮬레이션 창이 닫혔다 (아래 '실패' 는 거기까지의 기록)")
    print(f"[전체] {'성공' if exit_code == 0 else ('일부 실패 (놓친 딸기 있음)' if any(SHORT) else '실패')}: " + ", ".join(SUMMARY))

if args.drive > 0 and exit_code == 0:
    drive_out(LOADERS[0].crate, "교환 뒤")
    set_wheels(0.0, 0.0)

while app.is_running() and not args.headless:
    world.step(render=True)
app.close()
sys.exit(exit_code)
