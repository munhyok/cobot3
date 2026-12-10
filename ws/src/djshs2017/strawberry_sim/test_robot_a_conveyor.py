"""로봇 A(MiR250 + 듀얼 컨베이어) 가능성 검증. `python test_robot_a_conveyor.py` (pxr 있으면 USD 빌드까지)."""

import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from robot_a_conveyor import (  # noqa: E402
    Formation,
    LaneState,
    RobotAConfig,
    RobotAState,
    aisle_check,
    docking_error_samples,
    next_state,
    plan_exchange,
    reach_check,
    transfer_alignment,
)

# 팀 하우스 기본값 (djshs2017_strawberry-sim 브랜치 FarmConfig): 이랑 폭 1.3 m, 베드 폭 0.3 m(통로 1.0 m),
# 기둥 지름 0.05 m(베드 중심선 아래), 가장 낮은 딸기 끝 ≈ 1.0 - 0.14(화방 처짐) - 0.08(소화경) - 0.045(과실) ≈ 0.735 m
AISLE_LOW = 1.3 - 0.05  # 상자 높이(베드 아래)에서는 기둥 사이가 실제 폭
LOWEST_FRUIT = 0.735


def test_both_lanes_reachable_ur5e_and_m0609():
    cfg, f = RobotAConfig(), Formation()
    for name, reach in (("UR5e", 0.85), ("M0609", 0.90)):
        r = reach_check(cfg, f, reach)
        print(f"  {name}: " + ", ".join(f"{k} {v['max_dist']:.2f} m (여유 {v['margin']:.2f})" for k, v in r.items()))
        assert r["A"]["ok"] and r["B"]["ok"]


def test_aisle_and_height():
    a = aisle_check(RobotAConfig(), AISLE_LOW, LOWEST_FRUIT)
    print(f"  로봇 A 상자 윗면 {a['robot_top_z']:.2f} m, 좌우 여유 {a['side_margin']:.2f} m, 제자리 회전 {a['can_spin_in_place']}")
    assert a["height_ok"] and a["width_ok"]


def test_docking_tolerance_vl_marker():
    rng = np.random.default_rng(0)
    for crate_w, expect_min in ((0.26, 0.99), (0.28, None)):
        cfg = RobotAConfig(crate=(0.40, crate_w, 0.10))
        errs = docking_error_samples(rng, 5000)
        ok = np.mean([transfer_alignment(cfg, *e)["ok"] for e in errs])
        print(f"  상자 폭 {crate_w*1e3:.0f} mm, 레인 {cfg.lane_width*1e3:.0f} mm: VL 마커 오차에서 이송 성공 {ok*100:.1f}%")
        if expect_min:
            assert ok >= expect_min
    # 깔때기 없이 580 mm 폭에 280 mm 상자 2줄 → 여유 5 mm
    tight = RobotAConfig(module_wid=0.58, crate=(0.40, 0.28, 0.10), guide_chamfer=0.0)
    errs = docking_error_samples(np.random.default_rng(1), 5000)
    ok = np.mean([transfer_alignment(tight, *e)["ok"] for e in errs])
    print(f"  (모듈 580 mm + 상자 280 mm + 깔때기 없음) 이송 성공 {ok*100:.1f}%")
    assert ok < 0.99


def test_exchange_plan_and_state_machine():
    steps = plan_exchange({"A": LaneState.FULL, "B": LaneState.NONE})
    assert steps[0] == {"lane": "A", "robot_belt": "out", "station_belt": "in", "expect": "crate_left_robot"}
    assert steps[1]["lane"] == "B" and steps[1]["robot_belt"] == "in"
    # 다음 사이클: B 가 차고 A 가 빈 상태
    steps = plan_exchange({"A": LaneState.NONE, "B": LaneState.FULL})
    assert [s["lane"] for s in steps] == ["B", "A"]
    s = RobotAState.FOLLOW
    for ev in ["crate_full", "arrived", "docked", "transfer_done", "undocked", "rejoined"]:
        s = next_state(s, ev)
    assert s == RobotAState.FOLLOW
    try:
        next_state(RobotAState.FOLLOW, "docked")
        raise AssertionError("잘못된 전이가 허용됨")
    except ValueError:
        pass


def test_build_usd_if_pxr_available():
    try:
        import pxr  # noqa: F401
    except ImportError:
        print("  (pxr 없음 → USD 테스트 건너뜀)")
        return
    from pxr import Usd, UsdGeom, UsdPhysics

    from robot_a_conveyor import SV_ENABLED, build_demo_stage

    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "ra.usd")
        info = build_demo_stage(out)
        st = Usd.Stage.Open(out)
        cfg = RobotAConfig()
        # 로봇 A 앞끝(Dock) 이 스테이션 도킹점과 일치
        dock = UsdGeom.Xformable(st.GetPrimAtPath("/World/RobotA/Chassis/Dock")).ComputeLocalToWorldTransform(0)
        assert np.allclose(list(dock.ExtractTranslation()), info["station"]["dock_pos"], atol=1e-6)
        # 레인 윗면 높이 = 스테이션 벨트 윗면 높이
        bc = UsdGeom.BBoxCache(0, ["default"])
        top = lambda p: bc.ComputeWorldBound(st.GetPrimAtPath(p)).ComputeAlignedRange().GetMax()[2]  # noqa: E731
        assert abs(top("/World/RobotA/Lane_A/Surface") - top("/World/Station/Belt_A/Surface")) < 1e-6
        assert abs(top("/World/RobotA/Lane_A/Surface") - cfg.lane_z) < 1e-6
        # 벨트에 표면 속도 속성, 잠금 관절 존재
        assert st.GetPrimAtPath("/World/Station/Belt_B").GetAttribute(SV_ENABLED).IsValid()
        lock = st.GetPrimAtPath("/World/RobotA/Lock_A")
        assert lock.IsA(UsdPhysics.FixedJoint) and lock.GetAttribute("physics:jointEnabled").Get()
        # 강체 중첩 없음
        for p in st.Traverse():
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                q = p.GetParent()
                while q and not q.IsPseudoRoot():
                    assert not q.HasAPI(UsdPhysics.RigidBodyAPI), f"중첩 강체 {p.GetPath()}"
                    q = q.GetParent()
        assert len(info["station"]["empties"]) >= 2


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
