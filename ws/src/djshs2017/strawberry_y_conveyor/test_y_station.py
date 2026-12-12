"""Y자 교환대 단독 검증 (Isaac·ROS 불필요). `python3 test_y_station.py` 또는 `pytest`.

USD 테스트는 pxr(usd-core 또는 Isaac Sim python)이 있을 때만 실행된다.
"""

import json
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from y_station_layout import YStationConfig, YStationLayout  # noqa: E402
from y_station_sim import BeltFieldSim, ExchangeController, State, belt_misalign_deg, initial_crates, run_exchange  # noqa: E402


def _setup(cfg=None):
    L = YStationLayout(cfg or YStationConfig())
    crates, queue = initial_crates(L)
    return L, BeltFieldSim(L, crates), ExchangeController(L, b_queue=queue)


def test_layout_geometry():
    L = YStationLayout()
    cx, cy, _ = L.cfg.crate
    assert L.a_capacity >= 2 and L.b_capacity >= L.cfg.n_empty
    # 가지 폭 = 줄기 폭 (상자가 가지 방향으로 돌아서 들어가므로 넓힐 필요가 없다)
    assert abs(L.belts["a_out"].width - L.belts["stem"].width) < 1e-9
    # 원호 끝에서 방향이 가지 각도와 같고, 경로가 끊기지 않는다
    for br in "AB":
        assert abs(L.path_yaw_deg(br, L.arc_len) - L.sign(br) * L.cfg.branch_angle_deg) < 1e-9
        assert np.linalg.norm(L.path_point(br, L.arc_len - 1e-6) - L.path_point(br, L.arc_len + 1e-6)) < 1e-5
        s, lat = L.path_coords(br, L.path_point(br, 1.3, 0.05))
        assert abs(s - 1.3) < 1e-9 and abs(lat - 0.05) < 1e-9
    # 대기 위치의 상자는 가지 방향과 나란하고, 전부 통로 안, 서로 겹치지 않음
    spots = [L.spot("A", L.a_park_s(k)) for k in range(L.a_capacity)] + [L.spot("B", L.b_queue_s(k)) for k in range(L.b_capacity)]
    for x, y, yaw in spots:
        assert abs(abs(yaw) - L.cfg.branch_angle_deg) < 1e-9
        assert L.inside_corridor(L.crate_corners((x, y), yaw)).all(), (x, y)
    for br, ss in (("A", [L.a_park_s(k) for k in range(L.a_capacity)]), ("B", [L.b_queue_s(k) for k in range(L.b_capacity)])):
        assert all(abs(a - b) >= cx - 1e-9 for i, a in enumerate(ss) for b in ss[i + 1:])
    # 로봇 위 정위치: 덱 안, 스토퍼에 닿음
    assert L.stopper_x >= -L.cfg.robot_len and abs(L.stopper_x + cx / 2 - L.rest_x) < 1e-9


def test_pad_arc_turns_crate_with_belt():
    """패드 속도장만 바꿔서 상자가 원하는 가지로 가고, 원호를 도는 동안 상자 방향 = 벨트 방향 (칸막이 없음)."""
    L, sim, ctrl = _setup()
    v = L.cfg.belt_speed
    for br, belt in (("A", "a_out"), ("B", "b_feed")):
        st = np.array([*L.J, 0.0])
        vb = tuple(v * L.branch_dir(br))
        for _ in range(400):
            on_arc = L.path_s(br, st) < L.arc_len
            st = st + sim.crate_twist(st, {"pad": ctrl.pad_arc(br, True) if on_arc else vb, belt: vb}) * 0.01
            assert belt_misalign_deg(L, st) < 0.5
        s, lat = L.path_coords(br, st)
        assert s > 0.9 and abs(lat) < 0.01
        assert abs(np.rad2deg(st[2]) - L.sign(br) * L.cfg.branch_angle_deg) < 0.5


def test_full_exchange_sequence_and_seat_accuracy():
    L, sim, ctrl = _setup()
    r = run_exchange(L, ctrl, sim, "full_0")
    assert r["ok"], r
    assert r["states"] == ["OUT_STEM", "OUT_BRANCH", "IN_BRANCH", "IN_STEM", "SEATING", "LOCKED", "REFILL", "DONE"]
    assert r["max_outside"] == 0, "상자가 통로 밖으로 나감"
    assert r["max_misalign_deg"] < 1.0, "상자 방향이 벨트 방향과 어긋남"
    assert r["time_s"] < 40
    # 찬 상자: 가지 A 맨 끝 자리, 가지 방향(-30°)으로 나란히
    f = sim.crates["full_0"]
    assert np.linalg.norm(f[:2] - L.path_point("A", L.a_park_s(0))) < 0.01
    assert abs(np.rad2deg(f[2]) + L.cfg.branch_angle_deg) < 0.5
    # 빈 상자: 로봇 위 정위치 (허용 오차 안), 로봇 방향(0°)
    e = sim.crates[ctrl.on_robot] - np.array([L.rest_x, 0.0, 0.0])
    assert abs(e[0]) <= L.cfg.seat_tol_xy and abs(e[1]) <= L.cfg.seat_tol_xy and abs(np.rad2deg(e[2])) <= L.cfg.seat_tol_yaw_deg, e
    # 다음 빈 상자가 공급 대기 위치로 당겨짐
    assert abs(L.path_s("B", sim.crates[ctrl.b_queue[0]]) - L.s_feed) < 0.01


def test_repeat_until_a_full():
    L, sim, ctrl = _setup()
    full = "full_0"
    for k in range(L.a_capacity):
        r = run_exchange(L, ctrl, sim, full)
        assert r["ok"] and r["max_outside"] == 0 and r["max_misalign_deg"] < 1.0, (k, r)
        full = f"full_{k + 1}"  # 로봇이 받은 상자를 채워서 돌아옴
        sim.crates[full] = sim.crates.pop(ctrl.on_robot)
    assert len(ctrl.a_stored) == L.a_capacity
    r = run_exchange(L, ctrl, sim, full)
    assert not r["ok"] and r["error"] == "A_FULL"


def test_b_empty_error():
    L = YStationLayout()
    crates, _ = initial_crates(L, n_empty=0)
    ctrl = ExchangeController(L, b_queue=[])
    r = run_exchange(L, ctrl, BeltFieldSim(L, crates), "full_0")
    assert not r["ok"] and r["error"] == "B_EMPTY"


def test_seat_verify_retries_then_fails():
    """정위치 오차가 허용값을 넘으면 뺐다가 다시 넣고, 계속 실패하면 ERROR(SEAT)."""
    L, sim, ctrl = _setup()
    seen = []

    def step_with_bad_sensor():
        poses = sim.poses()
        if ctrl.state is State.SEATING and ctrl.empty_id:
            x, y, _ = poses[ctrl.empty_id]
            poses[ctrl.empty_id] = (x, y + 0.02, 0.0)  # 좌우 20 mm 어긋났다고 보고
        return poses

    assert ctrl.start("full_0")
    for _ in range(20000):
        cmd = ctrl.step(step_with_bad_sensor(), 0.01)
        if not seen or seen[-1] != cmd.state.value:
            seen.append(cmd.state.value)
        if cmd.state in (State.DONE, State.ERROR):
            break
        sim.step(cmd.belts, 0.01)
    assert ctrl.state is State.ERROR and ctrl.error == "SEAT"
    assert seen.count("RESEAT") == L.cfg.seat_retries


def test_other_angles_and_rest_position():
    for ang in (25.0, 30.0):
        L, sim, ctrl = _setup(YStationConfig(branch_angle_deg=ang, curve_radius=1.2))
        r = run_exchange(L, ctrl, sim, "full_0")
        assert r["ok"] and r["max_outside"] == 0 and r["max_misalign_deg"] < 1.0, (ang, r)
    # 상자 대기 위치를 로봇 앞쪽으로 10 cm 옮긴 경우 (암 도달 거리 때문에 바꿀 수 있는 값)
    L, sim, ctrl = _setup(YStationConfig(crate_rest_x=-0.31))
    r = run_exchange(L, ctrl, sim, "full_0")
    assert r["ok"] and abs(sim.crates[ctrl.on_robot][0] + 0.31) <= L.cfg.seat_tol_xy


def test_usd_scene_if_pxr_available():
    try:
        from pxr import Usd, UsdGeom, UsdPhysics
    except ImportError:
        print("  (pxr 없음 → USD 테스트 건너뜀)")
        return
    from y_station_usd import SV_ANGULAR, SV_LOCAL, SV_VELOCITY, main

    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "y.usd")
        info = main(["--out", out, "--dock", "2", "1", "0", "--dock-yaw", "90"])
        st = Usd.Stage.Open(out)
        saved = json.load(open(os.path.join(d, "y_info.json"), encoding="utf-8"))
        assert saved["b_queue"] == info["b_queue"]
        # 벨트 6개: 키네마틱 강체 + 표면 속도 속성
        for name, b in info["station"]["belts"].items():
            p = st.GetPrimAtPath(b["prim"])
            assert p.IsValid(), name
            assert p.GetAttribute("physics:kinematicEnabled").Get() is True
            assert p.GetAttribute(SV_VELOCITY).IsValid() and p.GetAttribute(SV_LOCAL).Get() is True
        assert len(info["station"]["belts"]) == 6
        # 분기 패드는 삼각형 메시 충돌체
        pad = st.GetPrimAtPath(info["station"]["belts"]["pad"]["prim"] + "/Surface")
        assert pad.IsA(UsdGeom.Mesh) and pad.HasAPI(UsdPhysics.CollisionAPI)
        assert st.GetPrimAtPath(info["station"]["belts"]["pad"]["prim"]).GetAttribute(SV_ANGULAR).IsValid()
        # 움직임 표시: 직선 벨트마다 가로줄, 패드에는 분류 휠. 시각용이라 충돌체가 아니다
        for name, b in info["station"]["belts"].items():
            if b["kind"] == "belt":
                assert len(b["slats"]) >= 5 and not st.GetPrimAtPath(b["slats"][0]).HasAPI(UsdPhysics.CollisionAPI), name
        wheels = UsdGeom.PointInstancer(st.GetPrimAtPath(info["station"]["belts"]["pad"]["wheels"]))
        assert len(wheels.GetPositionsAttr().Get()) == len(info["station"]["belts"]["pad"]["wheel_xy"]) > 50
        # 겉보기 재질이 벨트 면에 묶여 있다
        from pxr import UsdShade
        mat = UsdShade.MaterialBindingAPI(st.GetPrimAtPath(info["station"]["belts"]["stem"]["prim"] + "/Surface")).ComputeBoundMaterial()[0]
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
        L = YStationLayout()
        full = UsdGeom.Xformable(st.GetPrimAtPath(info["crates"]["full_0"])).ComputeLocalToWorldTransform(0).ExtractTranslation()
        assert np.allclose([full[0], full[1]], [2.0, 1.0 + L.rest_x], atol=1e-6), full
        assert len(info["crates"]) == 1 + L.cfg.n_empty
        lock = UsdPhysics.FixedJoint(st.GetPrimAtPath(info["robot"]["lock"]))
        assert [str(t) for t in lock.GetBody1Rel().GetTargets()] == [info["crates"]["full_0"]]
        # 벨트 윗면 높이 = lane_z (줄기 벨트)
        bb = UsdGeom.BBoxCache(0, ["default"]).ComputeWorldBound(st.GetPrimAtPath(info["station"]["belts"]["stem"]["prim"])).ComputeAlignedRange()
        assert abs(bb.GetMax()[2] - L.cfg.lane_z) < 1e-6


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            try:
                fn()
                print(f"PASS {name}")
            except AssertionError as e:
                fails += 1
                print(f"FAIL {name}: {e}")
    sys.exit(1 if fails else 0)
