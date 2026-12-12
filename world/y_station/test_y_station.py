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
from y_station_sim import BeltFieldSim, ExchangeController, State, initial_crates, run_exchange  # noqa: E402


def _setup(cfg=None):
    L = YStationLayout(cfg or YStationConfig())
    crates, queue = initial_crates(L)
    return L, BeltFieldSim(L, crates), ExchangeController(L, b_queue=queue)


def test_layout_geometry():
    L = YStationLayout()
    cx, cy, _ = L.cfg.crate
    assert L.branch_width > cy and L.branch_width < cx + cy  # 돌지 않은 상자가 지나가는 폭
    assert L.a_capacity >= 2 and L.b_capacity >= L.cfg.n_empty
    # 분기점에서 상자 발자국이 패드 안에 있어야 방향 전환 때 벽에 닿지 않는다
    assert L.belts["pad"].contains(L.crate_corners(L.J)).all()
    # 대기 위치의 상자는 전부 통로 안, 서로 겹치지 않음
    spots = [L.branch_point("A", L.a_park_s(k)) for k in range(L.a_capacity)]
    spots += [L.branch_point("B", L.b_queue_s(k)) for k in range(L.b_capacity)]
    for p in spots:
        assert L.inside_corridor(L.crate_corners(p)).all(), p
    for i, a in enumerate(spots):
        for b in spots[i + 1:]:
            assert abs(a[0] - b[0]) >= cx - 1e-9 or abs(a[1] - b[1]) >= cy - 1e-9, (a, b)
    # 로봇 위 정위치: 덱 안, 스토퍼에 닿음
    assert L.stopper_x >= -L.cfg.robot_len and abs(L.stopper_x + cx / 2 - L.rest_x) < 1e-9


def test_pad_velocity_directions():
    """패드 속도 방향만 바꿔서 상자가 원하는 가지로 간다 (칸막이 없음)."""
    L, sim, _ = _setup()
    v = L.cfg.belt_speed
    p = L.J.copy()
    for _ in range(200):
        p = p + sim.crate_velocity(p, {"pad": tuple(v * L.u_a), "a_out": tuple(v * L.u_a)}) * 0.01
    assert L.branch_s("A", p) > 0.4 and abs(L.branch_lateral("A", p)) < 0.01
    p = L.J.copy()
    for _ in range(200):
        p = p + sim.crate_velocity(p, {"pad": tuple(v * L.u_b), "b_feed": tuple(v * L.u_b)}) * 0.01
    assert L.branch_s("B", p) > 0.4 and abs(L.branch_lateral("B", p)) < 0.01


def test_full_exchange_sequence_and_seat_accuracy():
    L, sim, ctrl = _setup()
    r = run_exchange(L, ctrl, sim, "full_0")
    assert r["ok"], r
    assert r["states"] == ["OUT_STEM", "OUT_BRANCH", "IN_BRANCH", "IN_STEM", "SEATING", "LOCKED", "REFILL", "DONE"]
    assert r["max_outside"] == 0, "상자가 통로 밖으로 나감"
    assert r["time_s"] < 40
    # 찬 상자: 가지 A 맨 끝 자리
    assert np.linalg.norm(sim.crates["full_0"] - L.branch_point("A", L.a_park_s(0))) < 0.01
    # 빈 상자: 로봇 위 정위치 (허용 오차 안)
    e = sim.crates[ctrl.on_robot] - np.array([L.rest_x, 0.0])
    assert abs(e[0]) <= L.cfg.seat_tol_xy and abs(e[1]) <= L.cfg.seat_tol_xy, e
    # 다음 빈 상자가 공급 대기 위치로 당겨짐
    assert abs(L.branch_s("B", sim.crates[ctrl.b_queue[0]]) - L.s_feed) < 0.01


def test_repeat_until_a_full():
    L, sim, ctrl = _setup()
    full = "full_0"
    for k in range(L.a_capacity):
        r = run_exchange(L, ctrl, sim, full)
        assert r["ok"] and r["max_outside"] == 0, (k, r)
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
    for ang in (25.0, 35.0):
        L, sim, ctrl = _setup(YStationConfig(branch_angle_deg=ang, a_len=1.7))
        r = run_exchange(L, ctrl, sim, "full_0")
        assert r["ok"] and r["max_outside"] == 0, (ang, r)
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
    from y_station_usd import SV_LOCAL, SV_VELOCITY, main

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
