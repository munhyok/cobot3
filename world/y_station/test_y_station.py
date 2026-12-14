"""Y자 교환대(피벗 벨트) 단독 검증. 기능별로 따로 돌릴 수 있다.

    python3 test_y_station.py                       # numpy 만 (Isaac·ROS 불필요). USD 테스트는 pxr 가 없으면 건너뜀
    python3 test_y_station.py test_interlock        # 이름에 이 글자가 들어간 테스트만
    ~/isaacsim/python.sh test_y_station.py --isaac  # Isaac Sim 앱을 켜서 pxr 로 USD 테스트까지
    pytest test_y_station.py

기준: docs/flowchart/strawberry_robot_flowchart_main_1.md 4.4 (LE16~LE20), 5.5.4, ConveyorStatus.msg, ControlConveyor.action
"""

import json
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from y_station_layout import YStationConfig, YStationLayout  # noqa: E402
from y_station_sim import (BeltFieldSim, ExchangeController, Op, Phase, Step, LOAD_STEPS, UNLOAD_STEPS,  # noqa: E402
                           initial_crates, run_exchange)

DT = 0.01


def _setup(cfg=None, n_empty=None):
    L = YStationLayout(cfg or YStationConfig())
    crates, queue = initial_crates(L, n_empty)
    return L, BeltFieldSim(L, crates), ExchangeController(L, on_robot="full_0", b_queue=queue)


def _run_goal(ctrl, sim, sensor=None, max_s=60.0):
    """지금 Goal 이 끝날 때까지 돌린다. 반환: 지나온 단계 이름."""
    steps = []
    t = 0.0
    while ctrl.active and t < max_s:
        poses = sim.poses()
        cmd = ctrl.step(sensor(poses) if sensor else poses, DT, sim.pivot_yaw_deg)
        if cmd.step is not Step.IDLE and (not steps or steps[-1] != cmd.step.value):
            steps.append(cmd.step.value)
        sim.step(cmd.belts, DT, cmd.pivot_yaw_deg, locked_id=cmd.lock_id)
        t += DT
    return steps


# ============================================================
# 1. 형상
# ============================================================
def test_layout_geometry():
    L = YStationLayout()
    c = L.cfg
    cx, cy, _ = c.crate
    assert L.a_capacity >= 2 and L.b_capacity >= c.n_empty
    # 모든 벨트 폭이 같다 (상자는 언제나 벨트 방향과 나란하므로 가지를 넓힐 필요가 없다)
    assert len({round(b.width, 9) for b in L.belts.values()}) == 1
    # 가지는 피벗 축 P 에서 곧게 뻗는다: 경로 좌표 ↔ 점 변환이 맞는다
    for br in "AB":
        s, lat = L.path_coords(br, L.path_point(br, 1.3, 0.05))
        assert abs(s - 1.3) < 1e-9 and abs(lat - 0.05) < 1e-9
        assert abs(L.branch_yaw_deg(br)) == c.branch_angle_deg
    # 대기 위치의 상자는 가지 방향과 나란하고, 전부 통로 안, 서로 겹치지 않음
    spots = [L.spot("A", L.a_park_s(k)) for k in range(L.a_capacity)] + [L.spot("B", L.b_queue_s(k)) for k in range(L.b_capacity)]
    for x, y, yaw in spots:
        assert abs(abs(yaw) - c.branch_angle_deg) < 1e-9
        assert L.inside_corridor(L.crate_corners((x, y), yaw)).all(), (x, y)
    for ss in ([L.a_park_s(k) for k in range(L.a_capacity)], [L.b_queue_s(k) for k in range(L.b_capacity)]):
        assert all(abs(a - b) >= cx - 1e-9 for i, a in enumerate(ss) for b in ss[i + 1:])
    # 로봇 위 정위치: 덱 안, 스토퍼에 닿음
    assert L.stopper_x >= -c.robot_len and abs(L.stopper_x + cx / 2 - L.rest_x) < 1e-9


def test_pivot_swing_clearance():
    """피벗이 0 ~ ±각도로 도는 동안, 같이 도는 것(벨트·가이드·판·상자)은 회전 원 안, 고정 구조물은 회전 원 밖."""
    L = YStationLayout()
    c = L.cfg
    # 같이 도는 것의 가장 먼 점 (가이드 상자는 끝점에서 두께만큼 더 나간다 → 0.75 t 로 넉넉히 잡는다)
    r_wall = max(np.hypot(*p) for w in L.pivot_walls for p in (w["p0"], w["p1"])) + c.wall_t * 0.75
    rot = [p for pl in L.pivot_plates.values() for p in pl["a"] + pl["b"]]
    rot += [(sx * c.pivot_len / 2, sy * L.belts["pivot"].width / 2) for sx in (-1, 1) for sy in (-1, 1)]
    r_rot = max(r_wall, max(np.hypot(*p) for p in rot))
    assert r_rot <= L.table_r, (r_rot, L.table_r)
    # 피벗 가운데(허용 오차 끝)에 선 상자의 모서리
    assert np.hypot(c.crate[0] / 2 + c.center_tol, c.crate[1] / 2) < L.table_r
    # 고정 구조물: 벽(두께 절반 뺌), 고정 판, 벨트 모서리
    fixed = [p for w in L.walls if not w["name"].startswith("deck_") for p in (w["p0"], w["p1"])]
    fixed += [p for pl in L.fixed_plates.values() for p in pl["a"] + pl["b"]]
    for name in ("stem", "a_out", "b_feed"):
        b = L.belts[name]
        n = np.array([-b.axis[1], b.axis[0]])
        fixed += [np.asarray(b.center) + sx * b.length / 2 * b.axis + sy * b.width / 2 * n for sx in (-1, 1) for sy in (-1, 1)]
    r_fix = min(np.linalg.norm(np.asarray(p) - L.P) for p in fixed)
    assert r_fix >= L.swing_r - 1e-9, (r_fix, L.swing_r)
    assert r_fix - c.wall_t / 2 > r_rot, "고정 가이드와 피벗 가이드가 닿는다"
    # 두 가지의 안쪽 가이드가 서로 겹치지 않는다 (가지 A 는 y < 0, 가지 B 는 y > 0 쪽에만)
    for w in L.walls:
        if w["name"].startswith(("A_inner", "B_inner")):
            sg = L.sign(w["name"][0])
            assert sg * w["p0"][1] > c.wall_t / 2 and sg * w["p1"][1] > c.wall_t / 2, w
    # 피벗이 가지 각도일 때 피벗 벨트 끝 ~ 가지 벨트 시작 사이(판 구간)가 상자 길이의 1/3 이하
    assert L.s_b0 - c.pivot_len / 2 <= c.crate[0] / 3
    assert L.P[0] - L.stem_x1 - c.pivot_len / 2 <= c.crate[0] / 3


def test_crate_matches_team_box_model():
    """상자 치수가 팀 상자 모델(world/box/box.json)의 바깥 치수와 같고, 레인·피벗 길이가 그 상자에서 나온다."""
    from pathlib import Path

    c = YStationConfig()
    assert c.crate == (0.525, 0.33, 0.08)
    assert abs(c.lane_width - (c.crate[1] + 0.04)) < 1e-9  # 양쪽 20 mm
    assert abs(c.pivot_len - (c.crate[0] + 0.10)) < 1e-9  # 앞뒤 50 mm
    L = YStationLayout(c)
    assert abs(L.max_bridge - c.crate_floor[0] / 3) < 1e-9  # 벨트에 닿는 바닥 길이 기준
    assert L.s_b0 - c.pivot_len / 2 <= L.max_bridge and L.P[0] - L.stem_x1 - c.pivot_len / 2 <= L.max_bridge
    assert L.a_capacity == 2 and L.b_capacity == 3
    box_json = __import__("crate_asset").DEFAULT_BOX_DIR / "box.json"
    if not box_json.exists():
        print("  (world/box/box.json 없음 → 모델 대조 건너뜀)")
        return
    d = json.loads(box_json.read_text(encoding="utf-8"))["dims_mm"]
    assert (d["length"], d["width"], d["height"]) == tuple(round(v * 1000) for v in c.crate)


def test_crate_asset_collision_matches_box():
    """상자 충돌 조각이 팀 상자 치수와 맞고, 가이드·스토퍼가 테두리 높이에서 가장 바깥 치수(525 × 330)를 잡는다."""
    import crate_asset as ca

    d = ca.load_dims()
    c = YStationConfig()
    assert (d.length, d.width, d.height) == c.crate and (d.floor_x, d.floor_y) == c.crate_floor
    slabs = {s.name: s for s in ca.collision_slabs(d)}
    assert len(slabs) == 15
    assert slabs["Floor"].size[:2] == (d.floor_x, d.floor_y)
    rx, ry = d.rim_outer
    assert abs(rx - 0.514) < 1e-9 and abs(ry - 0.324) < 1e-9
    # 기운 벽: 위로 갈수록 바깥으로. 윗끝이 벽 윗단(492 × 302) 바깥면에 온다
    w = slabs["Wall_PosY"]
    a = np.deg2rad(w.rot_deg[0])
    top_y = w.center[1] + (-np.sin(a)) * w.size[2] / 2 + np.cos(a) * w.size[1] / 2
    assert w.rot_deg[0] < 0 and abs(top_y - (d.top_y / 2 - d.wall_t + ca.SLAB_T)) < 1.5e-3, top_y
    w = slabs["Wall_NegX"]
    assert w.rot_deg[1] < 0 and w.center[0] < 0
    # 조각은 모두 상자 바깥 치수 안, 바닥 아래로 나가지 않는다
    for s in slabs.values():
        if s.rot_deg == (0.0, 0.0, 0.0):
            assert abs(s.center[0]) + s.size[0] / 2 <= d.length / 2 + 1e-9, s.name
            assert abs(s.center[1]) + s.size[1] / 2 <= d.width / 2 + 1e-9, s.name
            assert s.center[2] - s.size[2] / 2 >= -1e-9 and s.center[2] + s.size[2] / 2 <= d.height + 1e-9, s.name
    # 가이드 높이(85 mm)까지 올리면 손잡이 끝·클립 끝을 잡는다 → 레이아웃의 상자 치수 그대로
    ex, ey = ca.contact_extent(d, 0.0, c.wall_h)
    assert abs(ex - c.crate[0]) < 1e-9 and abs(ey - c.crate[1]) < 1e-9
    # 예전 높이(50 mm)였다면 기운 벽에 닿아 한쪽 여유가 20 mm 가 아니라 약 38 mm 였다
    ex50, ey50 = ca.contact_extent(d, 0.0, 0.05)
    assert 0.47 < ex50 < 0.49 and 0.29 < ey50 < 0.30
    assert abs((c.lane_width - ey50) / 2 - 0.0376) < 1e-3
    assert abs((c.lane_width - ey) / 2 - 0.02) < 1e-9
    assert c.crate_mass > 0 and c.full_extra_mass > 0


def test_deck_module_fits_mir250():
    """덱 모듈이 MiR250 위에 들어가고, 교환대와 높이·폭이 같고, 상자가 덱 가운데에 선다."""
    import mir_deck_conveyor as md

    L = YStationLayout()
    c = L.cfg
    spec = md.DeckModuleSpec()
    fit = md.check_fit(L, spec)
    assert abs(fit["module_h"] - 0.20) < 1e-9  # MiR 윗면 0.30 + 모듈 0.20 = 벨트 윗면 0.50
    assert fit["side_margin"] > 0.05 and fit["behind_stopper"] > 0.1 and fit["front_of_crate"] > 0.1
    # 덱 벨트 = 교환대 벨트와 같은 폭·높이, 차체 길이
    deck, stem = L.belts["deck"], L.belts["stem"]
    assert deck.width == stem.width and deck.length == spec.body_len and deck.center == (-spec.body_len / 2, 0.0)
    assert abs(L.rest_x + spec.body_len / 2) < 1e-9  # 상자 자리 = 덱 가운데
    assert abs(L.stopper_x - (L.rest_x - c.crate[0] / 2)) < 1e-9  # 스토퍼가 손잡이 끝을 받는다
    assert c.wall_h >= c.crate[2] + 0.005 - 1e-9
    # 프레임 조각은 차체 윗면과 벨트 프레임 사이, 차체 발자국 안
    for p in md.frame_parts(L, spec):
        assert p.center[2] - p.size[2] / 2 >= spec.top_z - 1e-9 and p.center[2] + p.size[2] / 2 <= c.lane_z - spec.belt_frame_drop + 1e-9, p.name
        assert -spec.body_len <= p.center[0] - p.size[0] / 2 and p.center[0] + p.size[0] / 2 <= 0.0, p.name
        assert abs(p.center[1]) + p.size[1] / 2 <= spec.body_wid / 2 + 1e-9, p.name
    bx, _ = md.mir_base_xy(spec)
    assert abs(bx + spec.body_center_x + spec.body_len / 2) < 1e-9
    assert np.allclose(md.lock_local_pos(L), [0.0, 0.0, c.lane_z + md.LOCK_Z_OFFSET])
    # 잠글 때 상자를 들어 올리지 않는다 (0.003 이면 2 ~ 3 mm 들린다). 낮게 쓰려면 관절 충돌이 켜져 있어야 한다:
    # 꺼져 있으면 잠금을 풀 때 상자가 덱 벨트를 뚫고 떨어진다 (Isaac 12-13 실측)
    assert 0.0 <= md.LOCK_Z_OFFSET <= 0.001 and md.LOCK_COLLISION_ENABLED is True
    # 치수가 팀 MiR250 값과 같다 (strawberry_sim/mir250_asset)
    sys.path.insert(0, str(md.SIM_DIR))
    try:
        from mir250_asset import MIR250
    except ImportError:
        print("  (mir250_asset 없음 → MiR250 치수 대조 건너뜀)")
        return
    assert (spec.body_len, spec.body_wid, spec.top_z, spec.body_center_x) == (MIR250.body_len, MIR250.body_wid, MIR250.top_z, MIR250.body_center_x)
    # 모듈이 다른 높이의 벨트에는 맞지 않는다
    try:
        md.check_fit(YStationLayout(YStationConfig(lane_z=0.38)), spec)
        raise RuntimeError("벨트 높이 0.38 m 는 막혀야 한다")
    except AssertionError:
        pass


def test_deck_frame_follows_mir_base():
    """덱 좌표계는 MiR250 base_link 에 붙어 있다: 도킹하면 교환대 좌표계와 겹치고, 차체가 움직이면 같이 간다."""
    import docking as dk
    import mir_deck_conveyor as md

    spec = md.DeckModuleSpec()
    for dock, yaw_deg in (((0.0, 0.0, 0.0), 0.0), ((-4.8, 1.5, 0.0), -90.0), ((2.0, 1.0, 0.0), 37.0)):
        base = md.base_pose_docked(dock, yaw_deg, spec)
        assert np.allclose(md.deck_frame_pose(base, spec), [dock[0], dock[1], np.deg2rad(yaw_deg)], atol=1e-12)
        assert np.allclose(dk.dock_error(base, dock, yaw_deg, spec), 0.0, atol=1e-12)  # 도킹 = 오차 0
        # 차체를 교환대 축으로 0.3 m 뒤, 왼쪽으로 20 mm, 2° 돌려 놓으면 오차가 그대로 나온다
        a = np.deg2rad(yaw_deg)
        ex, ey, eyaw = -0.3, 0.02, np.deg2rad(2.0)
        bx, by = md.mir_base_xy(spec)
        deck_w = np.array([dock[0] + np.cos(a) * ex - np.sin(a) * ey, dock[1] + np.sin(a) * ex + np.cos(a) * ey])
        th = a + eyaw
        moved = (deck_w[0] + np.cos(th) * bx - np.sin(th) * by, deck_w[1] + np.sin(th) * bx + np.cos(th) * by, th)
        assert np.allclose(dk.dock_error(moved, dock, yaw_deg, spec), [ex, ey, eyaw], atol=1e-12)
    # 차체 중심이 덱 가운데: base_link 는 덱 좌표계 원점에서 뒤로 body_len / 2 + body_center_x
    assert np.allclose(md.base_pose_docked()[:2], [-spec.body_len / 2 - spec.body_center_x, 0.0])
    # 벨트가 articulation 링크일 때 표면 속도 부호 (Isaac 5.1 실측값. 바꾸면 교환이 OUT_TO_PIVOT 에서 멈춘다)
    assert md.DECK_SV_SIGN == -1.0
    wl, wr = dk.wheel_speeds(0.2, 0.0, 0.1, 0.403)
    assert abs(wl - 2.0) < 1e-12 and abs(wr - 2.0) < 1e-12
    wl, wr = dk.wheel_speeds(0.0, 1.0, 0.1, 0.403)  # 왼쪽으로 돌면 오른쪽 바퀴가 앞으로
    assert abs(wl + 2.015) < 1e-12 and abs(wr - 2.015) < 1e-12


def test_docking_reaches_le11_tolerance():
    """LE10 ~ LE11: 접근 → 정지 → 오차 판정. 1 m 밖에서 옆 ±50 mm, 방향 ±5° 어긋나 있어도 한 번에 ±3 mm, ±0.5° 안."""
    import docking as dk

    cfg = dk.DockConfig()
    assert cfg.tol_xy == 0.003 and abs(cfg.tol_yaw - 0.008727) < 1e-6 and cfg.retreat == 0.30 and cfg.max_retries == 3
    for e0 in ((-1.0, 0.0, 0.0), (-1.0, 0.02, np.deg2rad(2)), (-1.0, -0.05, np.deg2rad(-5)), (-0.5, 0.004, np.deg2rad(0.6))):
        ctrl, model, t = dk.run_docking(e0)
        assert ctrl.docked and ctrl.retry_count == 0 and ctrl.error_code == "", (e0, ctrl.state, ctrl.retry_count)
        assert ctrl.within(model.err) and ctrl.within(ctrl.final_error), (e0, model.err)
        assert abs(model.v) < cfg.stop_speed and t < 15.0, (e0, model.v, t)  # 멈춘 뒤에 판정한다
    # 느린 구동계(명령을 0.2 s 늦게 따라감)에서도 지나치지 않는다
    ctrl, model, _ = dk.run_docking((-1.0, 0.02, 0.0), tau=0.2)
    assert ctrl.docked and model.err[0] <= cfg.tol_xy


def test_docking_retries_then_fails():
    """LE12, LE15: 판정에 실패하면 0.3 m 물러났다 다시 접근한다. 3회를 다 쓰면 DOCKING_FAILED, 그 뒤 명령은 0."""
    import docking as dk

    # 가까이에서 옆으로 20 mm 어긋남: 한 번에는 못 맞추고 재도킹으로 맞춘다
    ctrl, model, _ = dk.run_docking((-0.05, 0.02, 0.0))
    assert ctrl.docked and 1 <= ctrl.retry_count <= 3 and ctrl.within(model.err)
    # 지나친 채 시작 (ex > 허용): 물러났다가 다시 들어온다
    ctrl, model, _ = dk.run_docking((0.01, 0.0, 0.0))
    assert ctrl.docked and ctrl.retry_count == 1
    # 후퇴 거리가 너무 짧으면 옆 오차를 줄일 수 없다 → 3회 뒤 실패. 정지 명령만 낸다
    ctrl, model, _ = dk.run_docking((-0.05, 0.05, 0.0), dk.DockConfig(retreat=0.02))
    assert ctrl.state is dk.DockState.FAILED and ctrl.error_code == "DOCKING_FAILED" and ctrl.retry_count == 3
    assert not ctrl.within(ctrl.final_error) and ctrl.step(model.err, 0.0, 0.01) == (0.0, 0.0)
    # 움직이지 못하면 (바퀴 고장 등) 제한 시간 뒤 실패
    c = dk.DockingController(dk.DockConfig(timeout_s=2.0))
    c.start()
    for _ in range(300):
        c.step((-0.5, 0.0, 0.0), 0.0, 0.01)
    assert c.state is dk.DockState.FAILED and c.error_code == "DOCKING_TIMEOUT"
    # 시작 전에는 명령을 내지 않는다. 정지 판정은 실제 속도로 한다 (명령 0 만으로는 DOCKED 가 아니다)
    c = dk.DockingController()
    assert c.step((-0.5, 0.0, 0.0), 0.0, 0.01) == (0.0, 0.0) and c.state is dk.DockState.IDLE
    c.start()
    c.step((0.0, 0.0, 0.0), 0.2, 0.01)
    for _ in range(200):
        c.step((0.0, 0.0, 0.0), 0.2, 0.01)  # 아직 0.2 m/s 로 움직이는 중
    assert c.state is dk.DockState.SETTLE
    for _ in range(60):
        c.step((0.0, 0.0, 0.0), 0.0, 0.01)
    assert c.docked


def test_dock_misalignment_stays_in_funnel():
    """MiR 도킹 오차(±3 mm, ±0.5°)에서도 로봇 위 상자가 줄기 깔때기 입구 안에 있다."""
    L = YStationLayout()
    assert abs(L.dock_entry_margin(0.0, 0.0, slack=0.0) - (L.cfg.lane_width - L.cfg.crate[1]) / 2 - L.cfg.flare) < 1e-9
    assert L.dock_entry_margin(0.003, 0.5) > 0.005  # 가이드 안에서 한쪽으로 20 mm 치우친 가장 나쁜 경우
    assert L.dock_entry_margin(0.003, -0.5) > 0.005
    assert L.dock_entry_margin(0.010, 1.5) < 0.0  # 이 정도면 걸린다


def test_pivot_carries_crate():
    """피벗이 돌면 그 위의 상자도 같은 각도로 돌고, 중심은 P 에 그대로 있다."""
    L, sim, _ = _setup()
    sim.crates["full_0"][:] = [*L.P, 0.0]
    for target in (L.branch_yaw_deg("A"), L.branch_yaw_deg("B"), 0.0):
        for _ in range(400):
            sim.step({}, DT, target)
        p = sim.crates["full_0"]
        assert abs(sim.pivot_yaw_deg - target) < 1e-9
        assert abs(np.rad2deg(p[2]) - target) < 1e-6 and np.linalg.norm(p[:2] - L.P) < 1e-9


# ============================================================
# 2. 인계 순서 (flowchart LE16, 5.5.4)
# ============================================================
def test_full_exchange_sequence_and_seat_accuracy():
    L, sim, ctrl = _setup()
    r = run_exchange(L, ctrl, sim, "full_0")
    assert r["ok"], r
    assert r["steps"] == [s.value for s in UNLOAD_STEPS + LOAD_STEPS] + ["REFILL"]
    assert r["phases"] == ["IDLE", "UNLOADING", "FULL_RECEIVED", "LOADING_EMPTY", "EMPTY_LOCKED"]
    assert r["max_outside"] == 0, "상자가 통로 밖으로 나감"
    assert r["max_misalign_deg"] < 0.5, "상자 방향이 벨트 방향과 어긋남"
    assert r["time_s"] < 40
    # 찬 상자: 가지 A 맨 끝 자리, 가지 방향(-30°)으로 나란히
    f = sim.crates["full_0"]
    assert np.linalg.norm(f[:2] - L.path_point("A", L.a_park_s(0))) < 0.01
    assert abs(np.rad2deg(f[2]) + L.cfg.branch_angle_deg) < 0.5
    # 빈 상자: 로봇 위 정위치 (허용 오차 안), 로봇 방향(0°)
    e = sim.crates[ctrl.on_robot] - np.array([L.rest_x, 0.0, 0.0])
    assert abs(e[0]) <= L.cfg.seat_tol_xy and abs(e[1]) <= L.cfg.seat_tol_xy and abs(np.rad2deg(e[2])) <= L.cfg.seat_tol_yaw_deg, e
    # 다음 빈 상자가 공급 대기 위치로 당겨졌고, 피벗은 줄기 방향으로 돌아와 있다
    assert abs(L.path_s("B", sim.crates[ctrl.b_queue[0]]) - L.s_feed) < 0.01
    assert abs(sim.pivot_yaw_deg) < L.cfg.pivot_tol_deg


def test_interlock_belts_stop_while_pivot_turns():
    """피벗이 도는 동안 모든 벨트 정지. 피벗은 상자가 가운데 섰을 때(또는 비었을 때)만 돈다."""
    L, sim, ctrl = _setup()
    seen = {"turn_steps": 0}

    def on_step(t, cmd, s):
        if s.pivot_rate:
            seen["turn_steps"] += 1
            assert not any(cmd.belts.values()), (t, cmd.step, cmd.belts)
            near = [p for p in s.crates.values() if np.linalg.norm(p[:2] - L.P) < L.table_r]
            assert all(np.linalg.norm(p[:2] - L.P) <= L.cfg.center_tol for p in near), (t, cmd.step)

    r = run_exchange(L, ctrl, sim, "full_0", on_step=on_step)
    assert r["ok"] and r["interlock_violations"] == 0
    assert seen["turn_steps"] > 3 * 100  # 30° 회전 3번 (각 1.5 초)


def test_status_follows_5_5_4_table():
    """ConveyorStatus 가 5.5.4 의 단계별 센서 조건과 맞는다."""
    L, sim, ctrl = _setup()
    st = ctrl.status(sim.poses())
    assert st.full_crate_on_robot is False and st.crate_locked and st.sensed_crate_id == "full_0"  # 아직 찬 상자로 선언 전
    assert ctrl.send_goal(Op.UNLOAD_FULL, "full_0", "c1")
    assert ctrl.result is None  # Goal 수락은 완료가 아니다
    mid = {}

    def sensor(poses):
        if ctrl.step_name is Step.OUT_TO_PIVOT and -0.2 < poses["full_0"][0] < 0.2:  # 인계 경계에 걸친 순간
            mid["st"] = ctrl.status(poses)
        return poses

    _run_goal(ctrl, sim, sensor)
    assert mid["st"].transfer_in_progress and not mid["st"].stopped and not mid["st"].crate_locked
    assert mid["st"].sensed_crate_id == "" and not mid["st"].full_crate_on_robot  # 양쪽에 걸친 상자는 어느 쪽에도 세지 않는다
    # 찬 상자 수신 확인: 정지 / 정지, 로봇 측 부재 + 스테이션 측 수신
    r = ctrl.result
    assert r.success and r.final_status.transfer_phase == "FULL_RECEIVED"
    assert r.final_status.stopped and r.final_status.full_crate_received_at_station
    assert not r.final_status.full_crate_on_robot and not r.final_status.empty_crate_on_robot and not r.final_status.transfer_in_progress
    # 빈 상자 수령 → 고정·종료: 빈 상자 존재, 잠금, 정지
    assert ctrl.send_goal(Op.LOAD_EMPTY, ctrl.b_queue[0], "c2")
    _run_goal(ctrl, sim)
    r = ctrl.result
    assert r.success and r.final_status.transfer_phase == "EMPTY_LOCKED"
    assert r.final_status.empty_crate_on_robot and r.final_status.crate_locked and r.final_status.stopped
    assert r.final_status.sensed_crate_id == "empty_0" == ctrl.on_robot


def test_goal_order_and_id_checks():
    L, sim, ctrl = _setup()
    # 앞 단계(찬 상자 수신) 전에는 빈 상자를 요청할 수 없다
    assert not ctrl.send_goal(Op.LOAD_EMPTY, "empty_0") and ctrl.result.error_code == "GOAL_REJECTED"
    # 상자 ID 가 로봇 위 상자와 다르면 거절, 도킹 인터록이 없으면 거절
    assert not ctrl.send_goal(Op.UNLOAD_FULL, "other") and ctrl.result.error_code == "GOAL_REJECTED"
    ctrl.docked = False
    assert not ctrl.send_goal(Op.UNLOAD_FULL, "full_0") and ctrl.result.error_code == "DOCKING_UNSAFE"
    ctrl.docked = True
    assert ctrl.phase is Phase.IDLE and ctrl.locked  # 거절은 상태를 바꾸지 않는다
    assert ctrl.send_goal(Op.UNLOAD_FULL, "full_0", "u1")
    assert not ctrl.send_goal(Op.LOAD_EMPTY, "empty_0")  # 실행 중에는 다른 Goal 거절
    _run_goal(ctrl, sim)
    # 예약된 빈 상자(대기열 맨 앞)가 아니면 거절
    assert not ctrl.send_goal(Op.LOAD_EMPTY, "empty_1") and ctrl.result.error_code == "GOAL_REJECTED"
    # 이미 끝낸 command_id 는 다시 실행하지 않고 같은 결과를 돌려준다
    before = sim.poses()
    assert ctrl.send_goal(Op.UNLOAD_FULL, "full_0", "u1") and ctrl.result.success and not ctrl.active
    assert sim.poses() == before and ctrl.phase is Phase.FULL_RECEIVED
    # 복구는 기본 비활성
    assert not ctrl.send_goal(Op.RECOVER_ONCE, "") and ctrl.result.error_code == "GOAL_REJECTED"


def test_repeat_until_station_full():
    L, sim, ctrl = _setup()
    full = "full_0"
    for k in range(L.a_capacity):
        r = run_exchange(L, ctrl, sim, full)
        assert r["ok"] and r["max_outside"] == 0 and r["max_misalign_deg"] < 0.5, (k, r)
        full = ctrl.on_robot  # 로봇이 받은 상자를 채워서 돌아옴
    assert len(ctrl.a_stored) == L.a_capacity
    r = run_exchange(L, ctrl, sim, full)
    assert not r["ok"] and r["error"] == "WAIT_STATION"
    assert ctrl.locked and ctrl.on_robot == full  # 찬 상자는 로봇 위에 잠긴 채로


def test_empty_crate_none_keeps_full_on_robot():
    """빈 상자가 없으면 찬 상자를 먼저 배출하지 않는다 (LE9)."""
    L, sim, ctrl = _setup(n_empty=0)
    r = run_exchange(L, ctrl, sim, "full_0")
    assert not r["ok"] and r["error"] == "EMPTY_CRATE_NONE"
    assert ctrl.locked and abs(sim.crates["full_0"][0] - L.rest_x) < 1e-9 and ctrl.phase is Phase.IDLE


# ============================================================
# 3. 고장 (flowchart LE17~LE19, 4.4.3)
# ============================================================
def test_seat_error_is_crate_lock_failed():
    """정위치 오차가 허용값을 넘으면 잠그지 않고 CRATE_LOCK_FAILED. 벨트 정지, 주행 허가 없음."""
    L, sim, ctrl = _setup()

    def bad_sensor(poses):
        if ctrl.step_name is Step.SEATING:
            x, y, _ = poses["empty_0"]
            poses["empty_0"] = (x, y + 0.02, 0.0)  # 좌우 20 mm 어긋났다고 보고
        return poses

    r = run_exchange(L, ctrl, sim, "full_0", sensor=bad_sensor)
    assert not r["ok"] and r["error"] == "CRATE_LOCK_FAILED"
    assert ctrl.phase is Phase.FAULT and not ctrl.locked and ctrl.on_robot is None
    cmd = ctrl.step(sim.poses(), DT, sim.pivot_yaw_deg)
    assert not any(cmd.belts.values()) and cmd.status.transfer_phase == "FAULT" and not cmd.status.jam_detected


def test_jam_timeout_and_recover_once():
    """상자가 걸려 안 움직이면 CONVEYOR_JAM (양측 벨트 정지, 부분 인계 보존). 복구는 켜져 있을 때 1회만."""
    for enabled in (False, True):
        L, sim, ctrl = _setup(YStationConfig(recover_enabled=enabled, step_timeout_s=8.0))
        assert ctrl.send_goal(Op.UNLOAD_FULL, "full_0", "u")
        stuck = {"on": True}
        t = 0.0
        while ctrl.active and t < 30:
            cmd = ctrl.step(sim.poses(), DT, sim.pivot_yaw_deg)
            belts = dict(cmd.belts)
            if stuck["on"] and sim.crates["full_0"][0] > 0.3:  # 줄기 위에서 걸림: 벨트가 돌아도 상자가 안 간다
                belts = {}
            sim.step(belts, DT, cmd.pivot_yaw_deg, locked_id=cmd.lock_id)
            t += DT
        assert ctrl.result.error_code == "CONVEYOR_JAM" and ctrl.phase is Phase.FAULT
        st = ctrl.step(sim.poses(), DT, sim.pivot_yaw_deg).status
        assert st.jam_detected and st.transfer_phase == "FAULT" and not st.crate_locked
        assert ctrl.send_goal(Op.RECOVER_ONCE, "", "r") is enabled
        if not enabled:
            continue
        x_jam = sim.crates["full_0"][0]
        stuck["on"] = False  # 역회전으로 걸림이 풀렸다고 본다
        seen_back = False
        while ctrl.active and t < 80:
            cmd = ctrl.step(sim.poses(), DT, sim.pivot_yaw_deg)
            seen_back |= cmd.step is Step.RECOVER and cmd.belts.get("stem", 0.0) < 0
            sim.step(cmd.belts, DT, cmd.pivot_yaw_deg, locked_id=cmd.lock_id)
            t += DT
        assert seen_back and x_jam > 0.3
        assert ctrl.result.success and ctrl.phase is Phase.FULL_RECEIVED  # 멈춘 단계부터 이어서 끝냄
        assert not ctrl.send_goal(Op.RECOVER_ONCE, "", "r2")  # 최대 1회


def test_pivot_not_clear_is_jam():
    """피벗 위에 엉뚱한 상자가 있으면 돌리지 않는다."""
    L, sim, ctrl = _setup()
    assert ctrl.send_goal(Op.UNLOAD_FULL, "full_0", "u")
    _run_goal(ctrl, sim)
    sim.crates["stray"] = np.array([L.P[0] + 0.1, 0.0, 0.0])
    assert ctrl.send_goal(Op.LOAD_EMPTY, "empty_0", "l")
    _run_goal(ctrl, sim)
    assert ctrl.result.error_code == "CONVEYOR_JAM" and abs(sim.pivot_yaw_deg - L.branch_yaw_deg("A")) < 1e-6


# ============================================================
# 4. 다른 치수
# ============================================================
def test_other_angles_and_rest_position():
    for ang in (25.0, 30.0, 35.0):
        L, sim, ctrl = _setup(YStationConfig(branch_angle_deg=ang))
        r = run_exchange(L, ctrl, sim, "full_0")
        assert r["ok"] and r["max_outside"] == 0 and r["max_misalign_deg"] < 0.5, (ang, r)
    try:
        YStationLayout(YStationConfig(branch_angle_deg=15.0))
        raise RuntimeError("15° 는 생성 때 막혀야 한다")
    except AssertionError:
        pass
    # 상자 대기 위치를 로봇 앞쪽으로 옮긴 경우 (암 도달 거리 때문에 바꿀 수 있는 값)
    L, sim, ctrl = _setup(YStationConfig(crate_rest_x=-0.31))
    r = run_exchange(L, ctrl, sim, "full_0")
    assert r["ok"] and abs(sim.crates[ctrl.on_robot][0] + 0.31) <= L.cfg.seat_tol_xy


def test_control_dt_matches_isaac_step():
    """world.step 한 번의 시간: headless 는 물리 한 칸, GUI 는 렌더 주기(물리 2칸)."""
    from y_station_sim import control_dt

    assert abs(control_dt(1 / 120, 1 / 60, render=False) - 1 / 120) < 1e-12
    assert abs(control_dt(1 / 120, 1 / 60, render=True) - 1 / 60) < 1e-12
    assert abs(control_dt(1 / 120, 1 / 120, render=True) - 1 / 120) < 1e-12
    assert abs(control_dt(1 / 120, 1 / 240, render=True) - 1 / 120) < 1e-12  # 렌더가 더 빨라도 물리 한 칸은 돈다
    # 같은 교환을 두 주기로 돌려도 걸리는 시간이 같다 (제어기가 dt 에 맞춰 돈다)
    times = []
    for dt in (1 / 120, 1 / 60):
        L, sim, ctrl = _setup()
        r = run_exchange(L, ctrl, sim, "full_0", dt=dt)
        assert r["ok"]
        times.append(r["time_s"])
    assert abs(times[0] - times[1]) < 0.5, times


# ============================================================
# 5. USD (pxr 가 있을 때만)
# ============================================================
def test_usd_scene_if_pxr_available():
    try:
        from pxr import Usd, UsdGeom, UsdPhysics, UsdShade
    except ImportError:
        print("  (pxr 없음 → USD 테스트 건너뜀. ~/isaacsim/python.sh test_y_station.py --isaac 로 실행)")
        return
    import crate_asset as ca
    from y_station_usd import SV_LOCAL, SV_VELOCITY, main

    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "y.usd")
        info = main(["--out", out, "--dock", "2", "1", "0", "--dock-yaw", "90"])
        st = Usd.Stage.Open(out)
        saved = json.load(open(os.path.join(d, "y_info.json"), encoding="utf-8"))
        assert saved["b_queue"] == info["b_queue"]
        belts = info["station"]["belts"]
        assert sorted(belts) == ["a_out", "b_feed", "b_store", "deck", "pivot", "stem"]
        # 벨트 6개: 강체 + 표면 선속도 속성. 각속도 속성은 어디에도 없다 (deg/s 단위 함정)
        # 교환대 벨트는 키네마틱. 로봇 덱 벨트는 MiR250 에 붙으면 동적 강체다 (차체와 같이 움직인다)
        mounted = info["robot"]["mounted"]
        assert mounted == (info["robot"]["mir"] == "urdf")
        for name, b in belts.items():
            p = st.GetPrimAtPath(b["prim"])
            assert p.IsValid(), name
            assert p.GetAttribute("physics:kinematicEnabled").Get() is (not (name == "deck" and mounted)), name
            assert b.get("sv_sign", 1.0) == (-1.0 if name == "deck" and mounted else 1.0), name
            assert p.GetAttribute(SV_VELOCITY).IsValid() and p.GetAttribute(SV_LOCAL).Get() is True
            assert not p.GetAttribute("physxSurfaceVelocity:surfaceAngularVelocity").IsAuthored(), name
            assert len(b["slats"]) >= 5 and not st.GetPrimAtPath(b["slats"][0]).HasAPI(UsdPhysics.CollisionAPI), name
        # 피벗: rotateZ 로 돌린다. 강체와 겉모습 둘 다. 가이드·판은 강체의 자식 충돌체 (같이 돈다)
        pv = belts["pivot"]
        assert pv["kind"] == "pivot" and pv["rate_deg_s"] > 0
        for path in (pv["prim"], pv["visual"]):
            assert st.GetPrimAtPath(path).GetAttribute("xformOp:rotateZ").IsValid(), path
        L = YStationLayout()
        for w in L.pivot_walls:
            assert st.GetPrimAtPath(f"{pv['prim']}/Walls/{w['name']}").HasAPI(UsdPhysics.CollisionAPI), w["name"]
        for name in L.pivot_plates:
            plate = st.GetPrimAtPath(f"{pv['prim']}/Plate_{name}")
            assert plate.IsA(UsdGeom.Mesh) and plate.GetAttribute("physics:approximation").Get() == "convexHull"
        # 고정 가이드는 피벗 회전 원 밖 (교환대 좌표). 삼각형 메시 충돌체는 하나도 없다
        # (참조한 MiR250 차체는 빼고 본다. 꺼 둔 팀 상자 원본 충돌체도 convexHull 이어야 PhysX 오류가 없다)
        for x in st.Traverse():
            if x.IsA(UsdGeom.Mesh) and x.HasAPI(UsdPhysics.CollisionAPI):
                if str(x.GetPath()).startswith(info["robot"]["mir_prim"]):
                    continue
                assert x.GetAttribute("physics:approximation").Get() == "convexHull", x.GetPath()
        # 겉보기 재질이 벨트 면에 묶여 있다
        mat = UsdShade.MaterialBindingAPI(st.GetPrimAtPath(belts["stem"]["prim"] + "/Surface")).ComputeBoundMaterial()[0]
        assert str(mat.GetPath()) == "/World/Looks/belt"
        # 가지 B 의 빈 상자는 가지 방향으로 돌아 있다 (도킹 90° + 가지 30°)
        m = UsdGeom.Xformable(st.GetPrimAtPath(info["crates"]["empty_0"])).ComputeLocalToWorldTransform(0)
        xdir = m.TransformDir((1, 0, 0))
        assert abs(np.rad2deg(np.arctan2(xdir[1], xdir[0])) - 120.0) < 1e-4
        # 강체 안에 강체 없음
        for x in st.Traverse():
            if x.HasAPI(UsdPhysics.RigidBodyAPI):
                q = x.GetParent()
                while q.GetPath() != q.GetPath().absoluteRootPath:
                    assert not q.HasAPI(UsdPhysics.RigidBodyAPI), x.GetPath()
                    q = q.GetParent()
        # 상자: 월드 위치가 도킹 자세(2, 1, yaw 90°)로 변환돼 있어야 함
        full = UsdGeom.Xformable(st.GetPrimAtPath(info["crates"]["full_0"])).ComputeLocalToWorldTransform(0).ExtractTranslation()
        assert np.allclose([full[0], full[1]], [2.0, 1.0 + L.rest_x], atol=1e-6), full
        assert len(info["crates"]) == 1 + L.cfg.n_empty
        lock = UsdPhysics.FixedJoint(st.GetPrimAtPath(info["robot"]["lock"]))
        assert [str(t) for t in lock.GetBody1Rel().GetTargets()] == [info["crates"]["full_0"]]
        assert [str(t) for t in lock.GetBody0Rel().GetTargets()] == [belts["deck"]["prim"]]  # 덱 벨트에 묶는다
        assert lock.GetCollisionEnabledAttr().Get() is True  # 덱 벨트 ↔ 상자 충돌은 잠긴 동안에도 켜 둔다
        import mir_deck_conveyor as md

        assert abs(lock.GetLocalPos0Attr().Get()[2] - (L.cfg.lane_z + md.LOCK_Z_OFFSET)) < 1e-6
        zc = UsdGeom.Xformable(st.GetPrimAtPath(info["crates"]["full_0"])).ComputeLocalToWorldTransform(0).ExtractTranslation()[2]
        assert abs(zc - (L.cfg.lane_z + md.LOCK_Z_OFFSET)) < 1e-6  # 처음 잠긴 상자는 기준점 높이에 놓인다

        # 상자: 강체 + 질량, 충돌 조각 15개, 팀 상자 USD 는 모양만 (원본 충돌체는 꺼짐)
        cache = UsdGeom.BBoxCache(0, ["default", "render"])
        for cid, path in info["crates"].items():
            cp = st.GetPrimAtPath(path)
            full_c = cid.startswith("full")
            assert cp.HasAPI(UsdPhysics.RigidBodyAPI) and cp.GetAttribute("physics:kinematicEnabled").Get() is False
            want = L.cfg.crate_mass + (L.cfg.full_extra_mass if full_c else 0.0)
            assert abs(cp.GetAttribute("physics:mass").Get() - want) < 1e-6
            on = [x for x in Usd.PrimRange(cp) if x.HasAPI(UsdPhysics.CollisionAPI) and x.GetAttribute("physics:collisionEnabled").Get() is not False]
            assert len(on) == 15 and all(str(x.GetPath()).startswith(path + "/Collision/") for x in on), cid
            if ca.find_box_usd(full_c) is None:
                assert info["crate_models"][cid] is None
                continue
            model = st.GetPrimAtPath(path + "/Model")
            assert info["crate_models"][cid] and not os.path.isabs(info["crate_models"][cid])  # 상대경로 참조
            off = [x for x in Usd.PrimRange(model) if x.HasAPI(UsdPhysics.CollisionAPI)]
            assert len(off) >= 5 and all(x.GetAttribute("physics:collisionEnabled").Get() is False for x in off), cid
            size = cache.ComputeLocalBound(model).ComputeAlignedRange().GetSize()
            assert abs(size[0] - L.cfg.crate[0]) < 2e-3 and abs(size[1] - L.cfg.crate[1]) < 2e-3, (cid, size)  # 모양 = 525 × 330
        # 로봇: MiR250 차체 + 모듈 조각 + 덱 가이드·스토퍼 (높이 = 가이드 높이)
        rb = info["robot"]
        assert rb["mir"] in ("urdf", "box") and st.GetPrimAtPath(rb["mir_prim"]).IsValid()
        assert rb["module_prim"] == rb["root"] + "/Module" and st.GetPrimAtPath(rb["module_prim"] + "/MountPlate").IsValid()
        r = cache.ComputeWorldBound(st.GetPrimAtPath(rb["module_prim"] + "/Walls")).ComputeAlignedRange()
        assert abs(r.GetMin()[2] - L.cfg.lane_z) < 1e-6 and abs(r.GetMax()[2] - (L.cfg.lane_z + L.cfg.wall_h)) < 1e-6
        # 덱 벨트의 겉모습(가로줄·드럼)은 벨트 강체의 자식이다 → 강체가 움직이면 같이 간다
        assert all(sl.startswith(belts["deck"]["prim"] + "/Visual/") for sl in belts["deck"]["slats"])
        assert lock.GetExcludeFromArticulationAttr().Get() is True  # 잠금은 켜고 끄므로 articulation 밖 관절
        assert np.allclose(rb["base_docked"], md.base_pose_docked((2.0, 1.0, 0.0), 90.0))
        if mounted:
            # 모듈·덱 벨트 = 동적 강체, MiR250 base_link 에 고정 관절 (articulation 안). MiR250 의 자식 prim 이 아니다
            spec = md.DeckModuleSpec()
            mod, deck_p = st.GetPrimAtPath(rb["module_prim"]), st.GetPrimAtPath(belts["deck"]["prim"])
            base_p = st.GetPrimAtPath(rb["base_link"])
            assert rb["base_link"] == rb["mir_prim"] + "/base_link" and base_p.HasAPI(UsdPhysics.RigidBodyAPI)
            assert st.GetPrimAtPath(rb["mir_prim"]).HasAPI(UsdPhysics.ArticulationRootAPI)
            for body, want_mass in ((mod, spec.module_mass), (deck_p, spec.belt_mass)):
                assert body.HasAPI(UsdPhysics.RigidBodyAPI) and body.GetAttribute("physics:kinematicEnabled").Get() is False
                assert abs(body.GetAttribute("physics:mass").Get() - want_mass) < 1e-6
                assert not str(body.GetPath()).startswith(rb["mir_prim"] + "/")
            xc = UsdGeom.XformCache()
            for jp, body in ((rb["mount"], mod), (rb["deck_mount"], deck_p)):
                j = UsdPhysics.FixedJoint(st.GetPrimAtPath(jp))
                assert [str(t) for t in j.GetBody0Rel().GetTargets()] == [rb["base_link"]], jp
                assert [str(t) for t in j.GetBody1Rel().GetTargets()] == [str(body.GetPath())], jp
                assert j.GetExcludeFromArticulationAttr().Get() is False, jp
                # 관절 기준점이 두 강체에서 같은 월드 자세를 가리킨다 (붙일 때 끌려가지 않는다)
                rel = xc.GetLocalToWorldTransform(body) * xc.GetLocalToWorldTransform(base_p).GetInverse()
                assert np.allclose([*j.GetLocalPos0Attr().Get()], [*rel.ExtractTranslation()], atol=1e-6), jp
                q = j.GetLocalRot0Attr().Get()
                assert abs(abs(q.GetReal()) - 1.0) < 1e-6 and np.allclose([*j.GetLocalPos1Attr().Get()], 0.0), jp
            # 차체 base_link 는 도킹 자세에 놓여 있다 (월드 2, 1, yaw 90° → 덱 뒤쪽 = −Y)
            bw = xc.GetLocalToWorldTransform(base_p).ExtractTranslation()
            assert np.allclose([bw[0], bw[1]], rb["base_docked"][:2], atol=1e-6)
            # 붙어 있는 부품끼리는 충돌을 끈다
            fp = [str(t) for t in UsdPhysics.FilteredPairsAPI(mod).GetFilteredPairsRel().GetTargets()]
            assert rb["mir_prim"] in fp and belts["deck"]["prim"] in fp
        else:
            assert not st.GetPrimAtPath(rb["module_prim"]).HasAPI(UsdPhysics.RigidBodyAPI) and "mount" not in rb
        # 벨트 윗면 높이 = lane_z (줄기·피벗). 피벗은 가이드 높이만큼 더 올라온다
        bb = UsdGeom.BBoxCache(0, ["default"]).ComputeWorldBound(st.GetPrimAtPath(belts["stem"]["prim"])).ComputeAlignedRange()
        assert abs(bb.GetMax()[2] - L.cfg.lane_z) < 1e-6
        bb = UsdGeom.BBoxCache(0, ["default"]).ComputeWorldBound(st.GetPrimAtPath(pv["prim"] + "/Surface")).ComputeAlignedRange()
        assert abs(bb.GetMax()[2] - L.cfg.lane_z) < 1e-6


def test_usd_into_team_world_if_pxr_available():
    """--into: 팀 월드(1m_test_v2.usd) 위에 올린 파일. 원본은 그대로이고, 교환대는 바닥판 위·온실 밖에 있다."""
    try:
        from pxr import Usd, UsdGeom, UsdPhysics, UsdShade
    except ImportError:
        print("  (pxr 없음 → 월드 합치기 테스트 건너뜀. ~/isaacsim/python.sh test_y_station.py --isaac 로 실행)")
        return
    import hashlib

    import y_station_usd as yu

    world = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "1m_test_v2.usd")
    if not os.path.exists(world):
        print(f"  (팀 월드 없음 → 건너뜀: {world})")
        return
    digest = lambda: hashlib.sha256(open(world, "rb").read()).hexdigest()  # noqa: E731
    before = digest()
    dock, yaw, pad = (-4.8, 1.5, 0.0), -90.0, (-6.5, -3.5, -3.0, 3.5)
    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "w.usd")
        info = yu.main(["--into", world, "--out", out, "--dock", *map(str, dock), "--dock-yaw", str(yaw), "--pad", *map(str, pad)])
        assert digest() == before, "원본 월드 파일이 바뀌었다"
        st = Usd.Stage.Open(out)
        subs = list(st.GetRootLayer().subLayerPaths)
        assert subs == [info["world"]] and not os.path.isabs(subs[0]) and subs[0].endswith("1m_test_v2.usd"), subs
        assert str(st.GetDefaultPrim().GetPath()) == "/World" and UsdGeom.GetStageUpAxis(st) == "Z"
        # 월드 것은 그대로 있고, 물리 씬은 하나뿐이다. 조명·바닥을 새로 만들지 않았다
        for path in ("/World/House/Floor", "/World/Farm/Row_00", "/World/NovaCarter", "/World/M0609", "/World/Ground"):
            assert st.GetPrimAtPath(path).IsValid(), path
        assert [str(x.GetPath()) for x in st.Traverse() if x.IsA(UsdPhysics.Scene)] == ["/World/physicsScene"]
        root = st.GetRootLayer()
        for path in ("/World/physicsScene", "/World/Lights", "/World/Ground", "/World/Looks", "/World/House", "/World/Farm"):
            assert root.GetPrimAtPath(path) is None, f"새 레이어가 월드의 {path} 를 건드렸다"
        # 교환대·로봇·상자·잠금
        belts = info["station"]["belts"]
        for name, b in belts.items():  # 로봇 덱 벨트만 동적 강체 (MiR250 에 고정 관절로 붙는다)
            moving = name == "deck" and info["robot"]["mounted"]
            assert st.GetPrimAtPath(b["prim"]).GetAttribute("physics:kinematicEnabled").Get() is (not moving), name
        if info["robot"]["mounted"]:
            for jp in (info["robot"]["mount"], info["robot"]["deck_mount"]):
                assert [str(t) for t in UsdPhysics.FixedJoint(st.GetPrimAtPath(jp)).GetBody0Rel().GetTargets()] == [info["robot"]["base_link"]]
        assert len(info["crates"]) == 4 and all(st.GetPrimAtPath(c).HasAPI(UsdPhysics.RigidBodyAPI) for c in info["crates"].values())
        lock = UsdPhysics.FixedJoint(st.GetPrimAtPath(info["robot"]["lock"]))
        assert [str(t) for t in lock.GetBody1Rel().GetTargets()] == [info["crates"]["full_0"]]
        # 재질은 월드의 /World/Looks 와 따로 둔다. 모듈 전역값은 원래대로 돌아와 있다
        mat = UsdShade.MaterialBindingAPI(st.GetPrimAtPath(belts["stem"]["prim"] + "/Surface")).ComputeBoundMaterial()[0]
        assert str(mat.GetPath()) == yu.WORLD_LOOKS_ROOT + "/belt" and not st.GetPrimAtPath("/World/Looks/belt").IsValid()
        assert yu.LOOKS_ROOT == "/World/Looks"
        # 참조(상자·MiR)는 상대경로이고 실제로 풀린다 (모양이 있다)
        cache = UsdGeom.BBoxCache(0, ["default", "render"])
        rng = lambda path: cache.ComputeWorldBound(st.GetPrimAtPath(path)).ComputeAlignedRange()  # noqa: E731
        assert info["robot"]["mir"] == "urdf" and not rng(info["robot"]["mir_prim"]).IsEmpty()
        assert not rng(info["crates"]["empty_0"] + "/Model").IsEmpty() and not os.path.isabs(info["crate_models"]["empty_0"])
        # 도킹 자세: 로봇 위 상자 = 도킹 지점에서 교환대 −X (= 월드 +Y, yaw −90°) 로 rest_x
        L = YStationLayout()
        full = UsdGeom.Xformable(st.GetPrimAtPath(info["crates"]["full_0"])).ComputeLocalToWorldTransform(0).ExtractTranslation()
        assert np.allclose([full[0], full[1]], [dock[0], dock[1] - L.rest_x], atol=1e-6), full
        # 바닥판: 윗면 z = 0 (온실 바닥과 같은 높이), 밑면은 Ground 윗면에 닿는다. 충돌체
        pr = rng(yu.PAD_PATH)
        assert info["pad"]["prim"] == yu.PAD_PATH and st.GetPrimAtPath(yu.PAD_PATH).HasAPI(UsdPhysics.CollisionAPI)
        assert np.allclose([*pr.GetMin()], [pad[0], pad[1], -yu.PAD_T], atol=1e-6) and np.allclose([*pr.GetMax()], [pad[2], pad[3], 0.0], atol=1e-6)
        assert abs(rng("/World/Ground").GetMax()[2] - pr.GetMin()[2]) < 1e-4 and abs(rng("/World/House/Floor").GetMax()[2] - pr.GetMax()[2]) < 1e-4
        # 교환대·로봇·상자는 모두 바닥판 안(가장자리 여유 0.2 m)에 있고, 다리·바퀴 밑면이 바닥판 윗면이다
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        for path in ("/World/YStation", "/World/Robot", "/World/Crates"):
            r = rng(path)
            lo, hi = np.minimum(lo, [*r.GetMin()]), np.maximum(hi, [*r.GetMax()])
        assert lo[0] >= pad[0] + 0.2 and lo[1] >= pad[1] + 0.2 and hi[0] <= pad[2] - 0.2 and hi[1] <= pad[3] - 0.2, (lo, hi)
        assert abs(rng("/World/YStation").GetMin()[2]) < 1e-6 and abs(rng(info["robot"]["mir_prim"]).GetMin()[2]) < 5e-3
        # 온실 바닥·이랑·수확 로봇과 겹치지 않는다 (위에서 본 범위)
        for path in ("/World/House/Floor", "/World/Farm", "/World/M0609", "/World/NovaCarter"):
            r = rng(path)
            if r.IsEmpty():  # NovaCarter 는 원격 참조라 오프라인이면 범위가 없다
                continue
            apart = hi[0] < r.GetMin()[0] or lo[0] > r.GetMax()[0] or hi[1] < r.GetMin()[1] or lo[1] > r.GetMax()[1]
            assert apart, f"{path} 와 겹친다: 교환대 {lo[:2]} ~ {hi[:2]}"
        del st
        # 원본을 덮어쓰려 하면 거부한다
        try:
            yu.build_into_world(world, world)
            raise RuntimeError("원본 월드를 덮어쓰는 호출이 통과했다")
        except AssertionError:
            pass
        assert digest() == before


if __name__ == "__main__":
    app = None
    if "--isaac" in sys.argv:  # pxr 는 Isaac Sim 앱이 켜진 뒤에만 import 된다
        from isaacsim import SimulationApp

        sys.stdout.reconfigure(line_buffering=True)
        app = SimulationApp({"headless": True})
    only = [a for a in sys.argv[1:] if not a.startswith("--")]
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and (not only or any(o in name for o in only)):
            try:
                fn()
                print(f"PASS {name}")
            except Exception as e:  # noqa: BLE001
                fails += 1
                print(f"FAIL {name}: {type(e).__name__}: {e}")
    print(f"결과: {'전부 통과' if not fails else f'{fails}개 실패'}")
    if app is not None:
        app.close()
    sys.exit(1 if fails else 0)
