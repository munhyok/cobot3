"""Isaac Sim standalone: 딸기를 자른 자세에서 이어서 상자 구역에 내려놓는다 (ROS 없음).

    $ISAAC_SIM_DIR/python.sh place_demo.py                     # 딸기 1개, 화면 있음
    $ISAAC_SIM_DIR/python.sh place_demo.py --berries 3         # 3개를 차례로 (구역이 차는 순서 확인)
    $ISAAC_SIM_DIR/python.sh place_demo.py --headless          # 화면 없이, 결과는 터미널과 out/place_demo_result.json
    ISAAC_SIM_DIR 기본값은 ~/isaacsim (이 컴퓨터: /media/djshs2017/isaacsim/isaac-sim-5.1.0). run_place_demo.sh가 대신 불러 준다.

순서 (딸기 하나마다)
    1. 수확: 접근 → 선파지(1.06 rad) → 절단(1.165 rad). 문혁 수확 시험(run_harvest_unit_test.py)과 같은 순서·같은 관절 목표 방식.
       로봇 USD, 딸기 지그(strawberry_rig.py)는 문혁 파일을 그대로 불러 쓴다 (수정하지 않음).
       다른 점: 절단은 손가락이 멈춘 뒤에 낸다 (SettledCutter 설명 참고).
       파지점은 닫힌 패드의 중심 (link_6 + 0.244, 문혁 m0609_kinematics.py와 같은 기준)이라 패드가 줄기를 바로 문다.
    2. 놓기: 자른 직후의 관절각을 그대로 strawberry_place.core.PlaceSequence에 넘긴다.
       12 cm 후퇴 → 촬영 자세 → 측정 → 구역 예약 → 이송 → 수직 하강 → 약 10° 벌려 놓기 → 상승 → 완전 개방.
       구역 선택은 strawberry_crate의 ZoneSelector · ZoneBook 그대로다.

1차에서 실제와 다른 것
    - 측정: 손목 D455 영상이 아니라 상자 안 딸기의 실제 자세·모양(캡슐 + 줄기, 정답값)으로 구역 높이를 만든다
      (place_demo_logic.berry_spheres → zone_heights). 가득 참 판정은 이 높이로 한다.
    - 상자: 호태식 상자 USD + crate_asset 충돌체. 덱에 잠긴 상태로 보고 키네마틱으로 고정한다 (MiR·컨베이어 없음).
    - 관절각: 명령한 값을 현재 값으로 쓴다. 따라갔는지는 USD의 link_6 위치와 FK를 비교해 확인한다 (track_tol).
    - 팔 ↔ 상자 배치는 가정값 (place_demo_logic.DemoLayout). --gap, --crate-drop 으로 바꾼다.

재는 것
    - 손끝을 돌린 뒤 딸기가 파지 좌표에서 어디에 매달려 있는가 (놓기 로직의 가정: 손끝 방향으로 15 ~ 65 mm)
    - 10° 벌렸을 때 줄기가 빠졌는가, 놓인 위치와 예약한 구역 중심의 차이
    - 로봇이 상자에 닿았는가 (PhysX 접촉 보고)
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.stdout.reconfigure(line_buffering=True)  # app.close()가 프로세스를 바로 끝내도 출력이 남게

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--berries", type=int, default=1, help="차례로 수확해 놓을 딸기 수 (1 ~ 5)")
ap.add_argument("--hold", type=int, default=0, metavar="N",
                help="수확을 건너뛰고 딸기를 손에 쥔 상태에서 시작해 내려놓기만 최대 N번 반복 (상자가 가득 차면 멈춤)")
ap.add_argument("--speed", type=float, default=1.5,
                help="팔 속도 배율 (1.0 = strawberry_place 기본값: 관절 최대 속도의 30 %%, 후퇴 0.10 · 하강·상승 0.15 m/s). "
                     "딸기가 닿는 구간의 느린 하강(0.03 m/s)과 대기 시간은 바꾸지 않는다")
ap.add_argument("--robots", action="store_true",
                help="팔만 띄우지 않고 수확 로봇(Nova Carter + M0609)과 적재 로봇(MiR250 + 덱 컨베이어)을 마주 세워 놓고 한다. "
                     "두 차체는 세워 둔 상태(고정)이고 상자는 덱 위에 잠긴 것으로 본다. Nova Carter는 인터넷에서 받아 온다")
ap.add_argument("--loaders", type=int, choices=[1, 2], default=1,
                help="(--robots) 적재 로봇 수. 2 = 수확 로봇 앞(A)과 뒤(B)에 한 대씩. 먼저 채우는 쪽이 가득 차면 다른 쪽으로 넘어간다")
ap.add_argument("--max-per-crate", type=int, default=0, metavar="N",
                help="상자 하나에 N개까지만 놓고 가득 찬 것으로 본다 (0 = 실제로 가득 찰 때까지). 상자 넘어가기를 빨리 볼 때 쓴다")
ap.add_argument("--measure", choices=["truth", "camera"], default="truth",
                help="구역 높이를 재는 방법. truth = 놓은 딸기의 정답 자세로 계산 (예전 방식), "
                     "camera = 손목 D455 컬러·깊이 영상을 렌더링해 strawberry_crate 측정 흐름으로 잰다 (wrist_camera.py)")
ap.add_argument("--depth-min", type=float, default=0.35,
                help="(--measure camera) 이보다 가까운 깊이는 측정 실패로 둔다 [m]. 집게·쥔 딸기를 빼는 용도. 실제 D455 한계는 0.52")
ap.add_argument("--depth-noise", type=float, default=0.001,
                help="(--measure camera) 0.5 m 거리에서의 깊이 잡음 표준편차 [m] (거리 제곱에 비례). 0 = 잡음 없음")
ap.add_argument("--shoot-eye", type=float, nargs=3, default=None, metavar=("X", "Y", "Z"),
                help="촬영할 때 카메라 위치 (상자 좌표) [m]. 주지 않으면 place_demo_logic.LONG_SHOOT_EYES 후보를 차례로 쓴다")
ap.add_argument("--shoot-target", type=float, nargs=3, default=None, metavar=("X", "Y", "Z"),
                help="촬영할 때 카메라가 바라보는 점 (상자 좌표) [m]. 주지 않으면 상자 바닥 중심 (--measure camera 에서는 "
                     "place_demo_logic.CAMERA_SHOOT_TARGET)")
ap.add_argument("--dump-frames", default="", metavar="DIR", help="(--measure camera) 측정마다 마지막 컬러·깊이 영상을 저장할 폴더")
ap.add_argument("--shot", default="", metavar="PNG", help="끝난 뒤 화면 한 장을 이 파일로 저장한다")
ap.add_argument("--first", choices=["a", "b"], default="a", help="(--loaders 2) 먼저 채우는 상자. a = 앞, b = 뒤")
ap.add_argument("--facing", choices=["out", "in"], default="out",
                help="(--robots) 적재 로봇이 서는 방향. out = 수확 로봇을 등짐 (스토퍼 쪽 끝이 수확 로봇을 향함. A는 앞으로, B는 뒤로 "
                     "빠져나가는 운용), in = 덱의 열린 끝이 수확 로봇을 향함")
ap.add_argument("--gap", type=float, default=0.05,
                help="수확 로봇 앞 끝 ~ 상자 바깥 끝 간격 [m]. --robots 에서는 수확 로봇 앞 끝 ~ 적재 로봇 차체 앞 끝 간격")
ap.add_argument("--crate-rest", type=float, default=0.40,
                help="(--robots) 적재 로봇 차체 앞 끝(열린 끝) → 상자 중심 [m]. 0.40 = 덱 가운데 (허용 0.2725 ~ 0.5295). "
                     "수확 로봇에 가깝게 하려면 --facing out 에서는 크게(스토퍼 쪽), in 에서는 작게")
ap.add_argument("--crate-drop", type=float, default=0.0513, help="상자 안쪽 바닥이 팔 베이스보다 낮은 정도 [m]")
ap.add_argument("--stem-flexibility", choices=["rigid", "medium", "soft"], default="medium")
ap.add_argument("--fruit-mass", type=float, default=0.030)
ap.add_argument("--cut-angle", type=float, default=1.130, help="절단 판정 finger_joint 각도 [rad] (문혁 시험 기본값)")
ap.add_argument("--grasp-finger", type=float, default=1.165,
                help="절단·파지할 때 finger_joint 목표 [rad]. 문혁 시험은 1.165. 크게 주면 패드가 줄기를 더 세게 문다")
ap.add_argument("--plain-berry", action="store_true", help="호태식 딸기 모양을 쓰지 않고 캡슐로만 표시")
ap.add_argument("--track-tol", type=float, default=0.015, help="구간 끝에서 허용하는 손목 위치 오차 [m]")
ap.add_argument("--trace", action="store_true", help="놓기 시작 후 2초 동안 딸기·집게 상태를 0.05초마다 출력 (진단용)")
ap.add_argument("--out", default=str(HERE / "out" / "place_demo_result.json"))
ap.add_argument("--headless", action="store_true")
ap.add_argument("--keep-open", action="store_true", help="끝난 뒤 창을 닫지 않는다")
ARGS = ap.parse_args()
if not 1 <= ARGS.berries <= 5:
    ap.error("--berries 는 1 ~ 5")
if not 0.2 <= ARGS.speed <= 3.0:
    ap.error("--speed 는 0.2 ~ 3.0")
if ARGS.loaders == 2 and not ARGS.robots:
    ap.error("--loaders 2 는 --robots 와 같이 쓴다")
if not 0 <= ARGS.hold <= 300:
    ap.error("--hold 는 0 ~ 300")

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": ARGS.headless})

import numpy as np  # noqa: E402

if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import place_isaac as P  # noqa: E402  (장면·물리 진행·팔 실행기·수확. SimulationApp 을 띄운 뒤에 불러야 한다)

L = P.L
# 놓는 곳(적재 로봇 + 상자) 목록. 팔 베이스 = 월드 원점은 그대로 두고, 차체·바닥·적재 로봇을 그에 맞춰 놓는다.
# 쥐는 자리(--hold): 자르는 자세와 같은 손 자세(수평, 칼날이 위)로 그 상자 쪽을 보고 딸기를 쥔다 → 큰 회전 없이 놓기로 넘어간다
STATIONS: list[dict] = []
if ARGS.robots:
    try:
        for name, side in (("a", 1), ("b", -1))[:ARGS.loaders]:
            r = L.RobotsLayout(robot_gap=ARGS.gap, crate_rest=ARGS.crate_rest, side=side, facing_out=ARGS.facing == "out")
            STATIONS.append({"name": name.upper(), "robots": r, "layout": r.demo_layout(),
                             "hold": r.demo_layout(approach_yaw=0.0 if side > 0 else math.pi),
                             "crate": P.CRATE if side > 0 else P.CRATE + "B", "loader": P.LOADER if side > 0 else P.LOADER + "B"})
    except ValueError as e:
        ap.error(str(e))
else:
    lay = L.DemoLayout(gap=ARGS.gap, crate_drop=ARGS.crate_drop)
    STATIONS.append({"name": "A", "robots": None, "layout": lay, "crate": P.CRATE, "loader": None,
                     "hold": L.DemoLayout(gap=ARGS.gap, crate_drop=ARGS.crate_drop, approach_yaw=0.0)})
ROBOTS, LAYOUT, HOLD_LAYOUT = STATIONS[0]["robots"], STATIONS[0]["layout"], STATIONS[0]["hold"]
P.configure(ARGS, simulation_app, LAYOUT, HOLD_LAYOUT, robots=ROBOTS,
            more=[(st["robots"], st["loader"], st["crate"]) for st in STATIONS[1:]])
if ARGS.first == "b" and len(STATIONS) == 2:
    STATIONS.reverse()
from place_isaac import (ARM, CRATE_FULL, FRUIT_RADIUS, ROBOT, CollisionWorld, DemoServices, HeldBerry,  # noqa: E402
                         IsaacExecutor, PlaceParams, PlaceSequence, ShootParams, Sim, build_reach_table, build_stage,
                         crate_boxes, harvest, hold, world_matrix)


def main() -> int:
    stage, rigs, held = build_stage()
    sim = Sim(stage)
    sim.start()
    stems = [None] * len(held) if held else L.stem_positions(LAYOUT, ARGS.berries)
    items = held if held else rigs
    quiet = len(items) > 5  # 많이 놓을 때는 딸기마다 한 줄만

    base = PlaceParams()
    k = ARGS.speed
    params = None
    for st in STATIONS:  # 상자마다 장부·도달 표를 따로 둔다
        st["done"] = []  # 이 상자에 놓기를 끝낸 딸기
        st["full"] = False

        def placed_centers(t_world_seat, st=st):
            """상자 안에 있는 딸기의 모양 (상자 좌표의 구들: 캡슐 + 줄기, 실제 자세)."""
            out = []
            if not st["done"]:  # (장부를 만드는 중에도 한 번 불린다)
                return out
            inv = np.linalg.inv(t_world_seat)
            c = st["services"].crate
            for r in st["done"]:
                body = world_matrix(stage, r.path if isinstance(r, HeldBerry) else r.active_fruit_prim_path)
                if L.inside_crate(L.to_frame(t_world_seat, body[:3, 3]), c.inner_x, c.inner_y, c.depth):
                    out.extend(L.berry_spheres(inv @ body, FRUIT_RADIUS, 0.010, HeldBerry.STEM_LEN, 0.0016))
            return out

        if ARGS.measure == "camera":
            from wrist_camera import CameraServices  # noqa: PLC0415  (configure 뒤에 불러야 한다)
            services = st["services"] = CameraServices(sim, placed_centers, crate_path=st["crate"], depth_min=ARGS.depth_min,
                                                       depth_noise=ARGS.depth_noise, dump_dir=ARGS.dump_frames or None,
                                                       name=st["name"])
        else:
            services = st["services"] = DemoServices(sim, placed_centers, crate_path=st["crate"])
        crate = services.crate
        st["world_factory"] = lambda pose, crate=crate: CollisionWorld(ARM, crate_boxes(pose, crate.inner_x, crate.inner_y, crate.depth))
        # 이 정차 위치에서 닿지 않는 구역은 처음부터 후보에서 뺀다 (도달 표). 빼지 않으면 먼 열부터 채우는 순서 때문에
        # 첫 딸기가 닿지 않는 구역만 세 번 예약하다가 ARM_IK_FAILED로 끝난다.
        pose0 = services.crate_pose()
        world0 = st["world_factory"](pose0)
        table = build_reach_table(ARM, pose0, [z.center for z in services.grid.zones], services.grid.open_axis,
                                  is_free=lambda q, world0=world0: not world0.check(q, with_berry=False, tool_margin=0.003, released=True))
        st["unreachable"] = sorted(set(range(len(services.grid.zones))) - set(table.reachable_ids))
        services.book.unreachable.update(st["unreachable"])
        # 속도 배율은 이 시험에서만 건다 (코어 기본값은 그대로). 가속은 k² (같은 경로를 1/k 시간에 가도록).
        params = PlaceParams(crate_depth=crate.depth, joint_speed_scale=min(base.joint_speed_scale * k, 1.0),
                             retreat_speed=base.retreat_speed * k, descend_speed=base.descend_speed * k,
                             ascend_speed=base.ascend_speed * k, tcp_accel=base.tcp_accel * k * k,
                             # --hold 에는 딸기 베드가 없다: 상자 쪽을 보고 쥐므로 "자른 점 너머 금지" 면이 상자 쪽을 막는다 → 끈다
                             plant_clearance=None if held else base.plant_clearance)
        tilt = {z.zone_id: round(math.degrees(z.tilt)) for z in table.zones if z.reachable}
        print(f"\n상자 {st['name']}: 자리(팔 기준) {np.round(L.crate_seat_pose(st['layout'])[:3, 3], 3)}, 구역 {len(services.cells)}개, "
              f"채우는 순서 {list(services.book.selector.order)}")
        print(f"  도달 표: 닿는 구역 {len(table.reachable_ids)}/{len(services.grid.zones)}, 기울기(°) {tilt}"
              + (f" | 닿지 않아 뺀 구역 {st['unreachable']}" if st["unreachable"] else ""))
    sp = STATIONS[0]["services"].book.selector.params
    print(f"딸기 {len(items)}개. 속도 배율 {k:g}: 관절 {params.joint_speed_scale * 100:.0f} %, 후퇴 {params.retreat_speed:.2f} · 하강 {params.descend_speed:.2f} · "
          f"느린 하강 {params.slow_speed:.2f} · 상승 {params.ascend_speed:.2f} m/s")
    print(f"가득 참 기준: 구역 최고 높이 ≥ {sp.zone_full_height * 1000:.0f} mm, 채움 기준 높이 {sp.fill_ref_height * 1000:.0f} mm"
          + (f" | --hold: 딸기를 쥐고 시작, 최대 {len(held)}개" if held else "")
          + (f" | 채우는 순서: {' → '.join(x['name'] for x in STATIONS)}" if len(STATIONS) > 1 else ""))

    cam = ARGS.measure == "camera"
    shoot = ShootParams(eyes=(tuple(ARGS.shoot_eye),) if ARGS.shoot_eye else L.CAMERA_SHOOT_EYES if cam else L.LONG_SHOOT_EYES,
                        target=tuple(ARGS.shoot_target) if ARGS.shoot_target else L.CAMERA_SHOOT_TARGET if cam else (0.0, 0.0, 0.0))
    results = []
    stopped = ""
    for i, (rig, stem) in enumerate(zip(items, stems)):
        for x in STATIONS:
            if ARGS.max_per_crate and not x["full"] and len(x["done"]) >= ARGS.max_per_crate:
                x["full"] = True
                print(f"----- 상자 {x['name']}: {len(x['done'])}개 놓음 (--max-per-crate) → 다음 상자로")
        st = next((x for x in STATIONS if not x["full"]), None)
        if st is None:
            stopped = CRATE_FULL
            break
        services, crate, world_factory = st["services"], st["services"].crate, st["world_factory"]
        if held:
            h = hold(sim, rig, st["hold"])
        else:
            print(f"\n===== 딸기 {i + 1}/{len(items)} (줄기 {np.round(stem, 3)}) =====")
            h = harvest(sim, rig, stem)
        if not quiet or not h["ok"]:
            print(f"  {'쥐기' if held else '수확'}: {h}")
        entry = {"berry": i, "crate": st["name"], "hold" if held else "harvest": h}
        results.append(entry)
        if not h["ok"]:
            sim.ramp(sim.q, 0.0, 0.3)
            sim.run(0.5)
            continue
        berry_pos = lambda rig=rig: P.fruit_pos(rig)  # noqa: E731  (팔 베이스 좌표)
        executor = IsaacExecutor(sim, berry_pos, ARGS.track_tol, services.crate_pose)
        seq = PlaceSequence(ARM, services, executor, params, world_factory, shoot=shoot)
        sim.crate_contacts.clear()
        sim.body_contacts.clear()
        if ARGS.trace:
            t0 = sim.time

            def probe(rig=rig, t0=t0):
                if sim.time - t0 > 2.0:
                    return
                g = sim.grasp_frame()
                b = L.to_frame(g, P.fruit_pos(rig))
                e = sim.grasp_error()
                fj = sim.stage.GetPrimAtPath(f"{ROBOT}/joints/finger_joint").GetAttribute("state:angular:physics:position").Get()
                print(f"      t+{sim.time - t0:4.2f} berry(grasp)={np.round(b * 1000, 1)} "
                      f"err={e['grasp_pos_err_mm']} rot={e['grasp_rot_err_deg']}° finger={math.radians(fj or 0.0):.3f}")
            sim.probe = probe
        out = seq.run(f"task-{i:03d}")
        sim.probe = None
        sim.run(1.0)  # 놓인 딸기가 가라앉을 시간
        st["done"].append(rig)

        seat = services.crate_pose()
        p = L.to_frame(seat, berry_pos())
        inside = L.inside_crate(p, crate.inner_x, crate.inner_y, crate.depth)
        landed = L.zone_of(services.cells, float(p[0]), float(p[1])) if inside else -1
        target = services.grid.zones[out.zone_id].center if out.zone_id >= 0 else None
        contacts = None
        if sim.contact_ok:
            contacts = {k: dict(v) for k, v in sim.crate_contacts.items()}
            for v in contacts.values():  # 가장 세게 닿은 점을 상자 좌표로
                if "at_world" in v:
                    v["at_crate_mm"] = [round(float(x) * 1000, 1) for x in L.to_frame(seat, P.to_base(v.pop("at_world")))]
        entry.update({
            "place": {"success": out.success, "error_code": out.error_code, "message": out.message,
                      "zone_id": out.zone_id, "opened": out.opened, "blind": out.blind, "replans": out.replans,
                      "steps": list(out.steps)},
            "hang": executor.log,
            "max_track_error_mm": round(executor.max_track * 1000, 1),
            "tool_at_lowest": executor.tool_low,
            "berry_in_crate_frame_mm": [round(float(v) * 1000, 1) for v in p],
            "berry_inside_crate": bool(inside),
            "landed_zone": landed,
            "offset_from_zone_center_mm": (None if target is None else
                                           [round((float(p[0]) - target[0]) * 1000, 1),
                                            round((float(p[1]) - target[1]) * 1000, 1)]),
            "robot_crate_contacts": contacts,
            "robot_body_contacts": dict(sim.body_contacts) if ROBOTS else None,
        })
        entry["zone_peak_before_mm"] = (None if out.zone_id < 0 or not services.last_heights[0] else
                                        round(services.last_heights[0][out.zone_id] * 1000, 1))
        touch = sum(v["touch"] for v in (contacts or {}).values())
        if quiet:
            off = entry["offset_from_zone_center_mm"]
            print(f"[{i + 1:3d}] {st['name'] if len(STATIONS) > 1 else ''} t={sim.time:6.1f}s {'OK ' if out.success and inside else 'NG '} 구역 {out.zone_id:2d} → 놓인 곳 {landed:2d} "
                  f"(구역 높이 {entry['zone_peak_before_mm']} mm, 기울기 {executor.tool_low.get('tilt_deg')}°, 손끝 최저 "
                  f"{min(executor.tool_low.get('lowest_parts_mm', {'-': None}).values())} mm) 중심 차 {off} mm, "
                  f"상자 접촉 {touch}건, 다시 계획 {out.replans}" + (f", 차체 접촉 {dict(sim.body_contacts)}" if sim.body_contacts else "") + (f" | {out.error_code} {out.message}" if not out.success else ""))
            if not out.success:
                print(f"        단계: {' → '.join(out.steps)}")
        if not out.success and out.error_code == CRATE_FULL:
            st["full"] = True
            st["done"].pop()
            sim.ramp(sim.q, 0.0, 0.4)  # 손에 든 딸기는 그 자리에서 놓는다 (상자 교환 요청 상황)
            sim.run(0.5)
            results.pop()
            rest = [x["name"] for x in STATIONS if not x["full"]]
            print(f"----- 상자 {st['name']} 가득 참 (t={sim.time:.1f}s, 손에 든 딸기 1개는 버림)" + (f" → 상자 {rest[0]}로 넘어간다" if rest else ""))
            if not rest:
                stopped = CRATE_FULL
                break
            continue
        if quiet:
            continue
        print(f"  놓기: success={out.success} code={out.error_code!r} 구역={out.zone_id} 벌림={out.opened} "
              f"다시 계획={out.replans} {out.message}")
        print(f"        단계: {' → '.join(out.steps)}")
        for row in executor.log:
            print(f"        [{row['event']}] 손끝 방향 {row['along_tool'] * 1000:6.1f} mm, 옆으로 {row['side'] * 1000:5.1f} mm "
                  f"(x {row['side_x'] * 1000:6.1f}, y {row['side_y'] * 1000:6.1f}), 손끝 축과 {row['angle_deg']:5.1f}°")
        print(f"        딸기 위치(상자 좌표) {entry['berry_in_crate_frame_mm']} mm, 상자 안={inside}, 놓인 구역={landed}, "
              f"구역 중심과 차이={entry['offset_from_zone_center_mm']} mm")
        print(f"        가장 낮은 자세: {executor.tool_low}")
        print(f"        손목 위치 오차 최대 {entry['max_track_error_mm']} mm, 로봇 ↔ 상자 접촉={entry['robot_crate_contacts']}")

    crates = {}
    for st in STATIONS:
        sv = st["services"]
        sv._publish("PRE_SELECT")
        bs = sv.book.status()
        mine = [r for r in results if r.get("crate") == st["name"] and "place" in r]
        crates[st["name"]] = {
            "loaded_count": bs.loaded_count, "status": str(bs.status), "full": st["full"],
            "fill_ratio": None if math.isnan(bs.fill_ratio) else round(bs.fill_ratio, 3),
            "zone_peak_mm": [None if math.isnan(v) else round(v * 1000, 1) for v in sv.last_heights[0]],
            "zone_mean_mm": [None if math.isnan(v) else round(v * 1000, 1) for v in sv.last_heights[1]],
            "unreachable_zones": st["unreachable"],
            "crate_seat_in_arm": [round(float(v), 4) for v in sv.crate_pose()[:3, 3]],
            "robots": None if not st["robots"] else {"side": st["robots"].side, "facing_out": st["robots"].facing_out,
                                                     "robot_gap": st["robots"].robot_gap, "crate_rest": st["robots"].crate_rest,
                                                     "crate_inset": st["robots"].crate_inset, "crate_gap": st["robots"].crate_gap},
            "measure": ARGS.measure, "measure_compare": getattr(sv, "compare", None),
            "placed": len(mine), "inside": sum(1 for r in mine if r["place"]["success"] and r["berry_inside_crate"]),
        }
    first = crates[STATIONS[0]["name"]]
    summary = {
        "unreachable_zones": first["unreachable_zones"], "robots": first["robots"],
        "layout": {"gap": LAYOUT.gap, "crate_drop": LAYOUT.crate_drop, "crate_seat_in_arm": first["crate_seat_in_arm"]},
        "berries": results,
        "crate": {k2: first[k2] for k2 in ("loaded_count", "fill_ratio", "zone_peak_mm", "zone_mean_mm")},
        "crates": crates,
        "sim_time_s": round(sim.time, 2),
        "stopped": stopped,
    }
    ok = sum(1 for r in results if r.get("place", {}).get("success") and r.get("berry_inside_crate"))
    print(f"\n===== 결과: {ok}/{len(results)}개가 상자 안에 놓임 | 멈춘 이유: {stopped or '딸기를 다 씀'}")
    for name, c in crates.items():
        print(f"  상자 {name}: 놓기 {c['placed']}번 중 {c['inside']}개가 안에 놓임, 장부 loaded={c['loaded_count']}, 상태 {c['status']}, 채움 비율 {c['fill_ratio']}")
        print(f"      구역 최고 높이(mm) {c['zone_peak_mm']}")
        print(f"      구역 평균 높이(mm) {c['zone_mean_mm']}")
        if held:
            by_zone: dict[int, list[int]] = {}
            for r in results:
                if "place" in r and r.get("crate") == name:
                    rec = by_zone.setdefault(r["place"]["zone_id"], [0, 0])
                    rec[0] += 1
                    rec[1] += int(r["landed_zone"] == r["place"]["zone_id"])
            print("      구역별 (놓은 수 / 그 구역에 놓인 수): " + ", ".join(f"{z}: {a}/{b}" for z, (a, b) in sorted(by_zone.items())))
    hits = sum(1 for r in results if any(v["touch"] for v in (r.get("robot_crate_contacts") or {}).values()))
    print(f"      로봇 ↔ 상자 접촉이 있었던 놓기: {hits}건")
    if ROBOTS:
        body: dict[str, int] = {}
        for r in results:
            for k2, v in (r.get("robot_body_contacts") or {}).items():
                body[k2] = body.get(k2, 0) + v
        print(f"      팔 ↔ 적재 로봇·자기 차체 접촉 (부품: 횟수): {body or '없음'}")
    out_path = Path(ARGS.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(summary, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"저장: {out_path}")

    if ARGS.shot:
        from isaacsim.core.utils.viewports import set_camera_view  # noqa: PLC0415
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport  # noqa: PLC0415
        set_camera_view(eye=[0.6, -2.6, 1.3], target=[0.0, 0.0, -0.15], camera_prim_path="/OmniverseKit_Persp")
        for _ in range(40):
            simulation_app.update()
        capture_viewport_to_file(get_active_viewport(), ARGS.shot)
        for _ in range(10):
            simulation_app.update()
        print(f"화면 저장: {ARGS.shot}")
    if ARGS.keep_open and not ARGS.headless:
        print("창을 닫으면 끝난다.")
        while simulation_app.is_running():
            sim.step()
    return 0 if ok == len(results) else 1


if __name__ == "__main__":
    code = 1
    try:
        code = main()
    except Exception:  # noqa: BLE001  (close()가 프로세스를 바로 끝내므로 먼저 찍는다)
        import traceback
        traceback.print_exc(file=sys.stdout)
    finally:
        simulation_app.close()
    sys.exit(code)
