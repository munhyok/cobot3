"""적재 로봇 A(전방)·B(후방), 상자 가로 1개 설계 검증. `python3 test_robot_a_conveyor.py` (pxr 있으면 USD 빌드까지)."""

import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from robot_a_conveyor import (  # noqa: E402
    CrateState,
    Formation,
    RobotAConfig,
    RobotAState,
    Role,
    aisle_check,
    choose_active,
    docking_error_samples,
    exchange_trip,
    next_state,
    plan_exchange,
    reach_check,
    transfer_alignment,
)

# 팀 하우스 기본값 (djshs2017_strawberry-sim 브랜치 FarmConfig): 이랑 폭 1.3 m, 베드 폭 0.3 m(통로 1.0 m),
# 기둥 지름 0.05 m(베드 중심선 아래), 가장 낮은 딸기 끝 ≈ 1.0 - 0.14(화방 처짐) - 0.08(소화경) - 0.045(과실) ≈ 0.735 m
AISLE_LOW = 1.3 - 0.05  # 상자 높이(베드 아래)에서는 기둥 사이가 실제 폭
LOWEST_FRUIT = 0.735
AISLE_LEN = 30.0  # 베드 길이 (가정)
M0609, UR5E = 0.90, 0.85
BERRY_S = 14.0  # 딸기 1개 11~12단계 포함 처리 시간 (pipeline 문서 추정)
CRATE_CAP = 86  # crate_fill_monitor 시뮬레이션 최소 적재량


def test_reach_front_and_rear_crosswise():
    cfg = RobotAConfig()
    for z in (0.56, 0.75):
        for gap in (0.05, 0.10):
            f = Formation(arm_base_z=z, gap=gap)
            r = reach_check(cfg, f, M0609)
            u = reach_check(cfg, f, UR5E)
            print(f"  암 높이 {z:.2f}, 간격 {gap:.2f}: A {r['A']['max_dist']:.2f} m, B {r['B']['max_dist']:.2f} m "
                  f"(M0609 한계 {0.9*M0609:.2f} {'OK' if r['A']['ok'] and r['B']['ok'] else 'X'}, "
                  f"UR5e 한계 {0.9*UR5E:.2f} {'OK' if u['A']['ok'] and u['B']['ok'] else 'X'})")
            assert r["A"]["ok"] and r["B"]["ok"]
            assert abs(r["A"]["max_dist"] - r["B"]["max_dist"]) < 1e-9, "암이 가운데면 앞뒤 대칭이어야 함"


def test_longitudinal_crate_would_exceed_m0609():
    # 같은 대형에서 상자를 세로(400 mm 가 진행 방향)로 실으면 먼 쪽이 M0609 한계를 넘음 → 가로 적재 이유
    cfg = RobotAConfig(crate=(0.40, 0.26, 0.10), lane_width=0.30)
    r = reach_check(cfg, Formation(), M0609)
    print(f"  세로 적재: {r['A']['max_dist']:.2f} m > 한계 {0.9*M0609:.2f}")
    assert not r["A"]["ok"]


def test_aisle_and_height():
    a = aisle_check(RobotAConfig(), AISLE_LOW, LOWEST_FRUIT)
    print(f"  상자 윗면 {a['robot_top_z']:.2f} m, 좌우 여유 {a['side_margin']:.2f} m, 제자리 회전 {a['can_spin_in_place']}")
    assert a["height_ok"] and a["width_ok"] and a["lane_fits_module"]


def test_docking_tolerance_vl_marker():
    errs = docking_error_samples(np.random.default_rng(0), 5000)
    ok = np.mean([transfer_alignment(RobotAConfig(), *e)["ok"] for e in errs])
    print(f"  레인 440 mm, 상자 400 mm, 깔때기 15 mm: VL 마커 오차에서 이송 성공 {ok*100:.1f}%")
    assert ok >= 0.99
    tight = RobotAConfig(lane_width=0.405, guide_chamfer=0.0)
    ok = np.mean([transfer_alignment(tight, *e)["ok"] for e in errs])
    print(f"  (레인 405 mm, 깔때기 없음) 이송 성공 {ok*100:.1f}%")
    assert ok < 0.99


def test_exchange_plan_and_state_machine():
    steps = plan_exchange(CrateState.FULL)
    assert [s["expect"] for s in steps] == ["crate_on_station", "station_belt_clear", "empty_on_station", "crate_on_robot"]
    assert steps[0]["robot_belt"] == "out" and steps[-1]["robot_belt"] == "in"
    try:
        plan_exchange(CrateState.FILLING)
        raise AssertionError("가득 차지 않은 상자를 교환하려 함")
    except ValueError:
        pass
    s = RobotAState.FOLLOW
    for ev in ["crate_full", "arrived", "docked", "transfer_done", "undocked", "rejoined"]:
        s = next_state(s, ev)
    assert s == RobotAState.FOLLOW
    try:
        next_state(RobotAState.FOLLOW, "docked")
        raise AssertionError("잘못된 전이가 허용됨")
    except ValueError:
        pass


def test_choose_active():
    E, F, FU, N = CrateState.EMPTY, CrateState.FILLING, CrateState.FULL, CrateState.NONE
    assert choose_active({Role.FRONT: E, Role.REAR: E}) is Role.FRONT
    assert choose_active({Role.FRONT: F, Role.REAR: E}, Role.FRONT) is Role.FRONT
    assert choose_active({Role.FRONT: FU, Role.REAR: E}, Role.FRONT) is Role.REAR  # A 가득 → B 로 전환
    assert choose_active({Role.FRONT: N, Role.REAR: F}, Role.REAR) is Role.REAR
    assert choose_active({Role.FRONT: E, Role.REAR: FU}, Role.REAR) is Role.FRONT
    assert choose_active({Role.FRONT: N, Role.REAR: FU}, Role.REAR) is None  # 둘 다 못 씀 → 대기
    assert choose_active({Role.REAR: E}) is Role.REAR  # A 가 대형에 없음


def test_exchange_trip_and_detour():
    near = exchange_trip(Role.REAR, 5.0, AISLE_LEN, station_at_exit=True)
    far = exchange_trip(Role.FRONT, 5.0, AISLE_LEN, station_at_exit=False)
    back = exchange_trip(Role.FRONT, 5.0, AISLE_LEN, station_at_exit=True)
    print(f"  통로 5 m 지점: B(출입구 스테이션) {near['time_s']/60:.1f} min, "
          f"A 우회 {far['time_s']/60:.1f} min, A(안쪽 끝 스테이션) {back['time_s']/60:.1f} min")
    assert far["detour"] and far["time_s"] > back["time_s"] > near["time_s"]
    worst = exchange_trip(Role.FRONT, 0.0, AISLE_LEN, station_at_exit=False)
    assert worst["time_s"] < CRATE_CAP * BERRY_S, "최악의 우회도 다른 상자를 채우는 시간 안에 끝나야 함"


def simulate_aisle(n_berries=600, station_at=("entrance",), cap=CRATE_CAP):
    """통로 1개를 수확하며 A·B 를 번갈아 채우고 교환. 반환: 수확 로봇 대기 시간 [s], 교환 횟수."""
    t, wait, n_ex = 0.0, 0.0, 0
    crates = {Role.FRONT: CrateState.EMPTY, Role.REAR: CrateState.EMPTY}
    count = {Role.FRONT: 0, Role.REAR: 0}
    back_at = {}  # 교환 중인 로봇 → 돌아오는 시각
    active = None
    for k in range(n_berries):
        progress = AISLE_LEN * k / n_berries
        for r, tb in list(back_at.items()):
            if tb <= t:
                crates[r], count[r] = CrateState.EMPTY, 0
                del back_at[r]
        active = choose_active({r: s for r, s in crates.items() if r not in back_at}, active)
        if active is None:  # 둘 다 못 씀 → 먼저 오는 로봇까지 대기
            tb = min(back_at.values())
            wait += tb - t
            t = tb
            r = min(back_at, key=back_at.get)
            crates[r], count[r] = CrateState.EMPTY, 0
            del back_at[r]
            active = choose_active({r: s for r, s in crates.items() if r not in back_at}, active)
        t += BERRY_S
        count[active] += 1
        crates[active] = CrateState.FILLING
        if count[active] >= cap:
            crates[active] = CrateState.FULL
            at_exit = ("entrance" in station_at and active is Role.REAR) or ("back" in station_at and active is Role.FRONT)
            back_at[active] = t + exchange_trip(active, progress, AISLE_LEN, at_exit)["time_s"]
            crates[active] = CrateState.NONE
            n_ex += 1
    return wait, n_ex


def test_no_harvester_wait_with_two_loaders():
    for stations in (("entrance",), ("entrance", "back")):
        wait, n_ex = simulate_aisle(station_at=stations)
        print(f"  스테이션 {'+'.join(stations)}: 통로 1개(600개) 교환 {n_ex}회, 수확 로봇 대기 {wait:.0f} s")
        assert wait == 0.0
    # 상자가 작아 빨리 차면(20개) 대기가 생김 → 모델이 대기를 잡아내는지 확인
    wait, _ = simulate_aisle(cap=20)
    assert wait > 0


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
        wpos = lambda p: np.array(UsdGeom.Xformable(st.GetPrimAtPath(p)).ComputeLocalToWorldTransform(0).ExtractTranslation())  # noqa: E731
        # 로봇 A 앞끝(Dock_Front) 이 스테이션 도킹점과 일치
        assert np.allclose(wpos("/World/RobotA/Chassis/Dock_Front"), info["station"]["dock_pos"], atol=1e-6)
        # 레인 윗면 높이 = 스테이션 벨트 윗면 높이
        bc = UsdGeom.BBoxCache(0, ["default"])
        rng = lambda p: bc.ComputeWorldBound(st.GetPrimAtPath(p)).ComputeAlignedRange()  # noqa: E731
        assert abs(rng("/World/RobotA/Lane/Surface").GetMax()[2] - rng("/World/Station/Belt/Surface").GetMax()[2]) < 1e-6
        assert abs(rng("/World/RobotA/Lane/Surface").GetMax()[2] - cfg.lane_z) < 1e-6
        # 상자는 가로: Y 폭이 X 길이보다 큼, 레인 가이드 안
        c = rng("/World/RobotA/Crate")
        size = c.GetMax() - c.GetMin()
        assert size[1] > size[0] and size[1] < cfg.lane_width
        # 상자는 수확 로봇 쪽 끝: A 는 뒤끝(-X), B 는 앞끝(+X)
        assert wpos("/World/RobotA/Crate")[0] < wpos("/World/RobotA/Chassis")[0]
        assert wpos("/World/Formation/RobotB/Crate")[0] > wpos("/World/Formation/RobotB/Chassis")[0]
        # B 와 수확 로봇 사이 간격 = gap
        gap = rng("/World/Formation/Harvester").GetMin()[0] - rng("/World/Formation/RobotB/Chassis/MiR250").GetMax()[0]
        assert abs(gap - Formation().gap) < 1e-6
        # 벨트에 표면 속도 속성, 잠금 관절 존재
        assert st.GetPrimAtPath("/World/Station/Belt").GetAttribute(SV_ENABLED).IsValid()
        lock = st.GetPrimAtPath("/World/RobotA/Lock")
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
