"""MiR250 에셋(URDF → USD)·MiR 적재 로봇·대형 주행 검증.

실행: python3 test_mir250.py   (pxr 가 있으면 USD 테스트까지, ROS 2 xacro 가 있으면 URDF 재생성 비교까지)
"""

import _paths  # noqa: F401  (world / machine / common 폴더를 import 경로에 추가)
import math
import os
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from farm_layout import FarmConfig, aisle_waypoints  # noqa: E402
from mir250_asset import (  # noqa: E402
    MIR250,
    MIR_DIR,
    URDF_PATH,
    load_stl,
    make_tf,
    matrix_to_quat_wxyz,
    merge_fixed_joints,
    parse_urdf,
)
from nav_utils import FollowerConfig, FormationConfig, FormationCoordinator, RoutePath, aisle_route  # noqa: E402
from robot_a_conveyor import Formation, RobotAConfig, Role  # noqa: E402

NOVA = (0.725, 0.50)  # Nova Carter 길이·폭 [m]


def _has_pxr() -> bool:
    try:
        import pxr  # noqa: F401
    except ImportError:
        print("  (pxr 없음 → 건너뜀)")
        return False
    return True


# ============================================================
# 1. URDF
# ============================================================
def test_urdf_wheels_and_mass():
    r = parse_urdf()
    m = merge_fixed_joints(r)
    moving = [j for j in m.joints]
    assert m.root == "base_link" and len(m.links) == 11 and len(moving) == 10  # 바퀴 2 + 캐스터 4 × (회전축, 바퀴)
    assert all(j.type == "continuous" for j in moving)
    left = next(j for j in m.joints if j.name == "left_wheel_joint")
    right = next(j for j in m.joints if j.name == "right_wheel_joint")
    sep = np.linalg.norm(left.tf[:3, 3] - right.tf[:3, 3])
    radius = m.links["left_wheel_link"].collisions[0].size[0]
    print(f"  구동 바퀴 반지름 {radius:.3f} m, 간격 {sep:.3f} m, 차체 질량 {m.links['base_link'].inertial.mass:.1f} kg")
    assert abs(radius - MIR250.wheel_radius) < 1e-9 and abs(sep - MIR250.wheel_base) < 1e-9
    assert abs(left.tf[2, 3] - radius) < 1e-9, "base_link 원점은 바닥, 바퀴 축 높이 = 반지름"
    # 레이저 2개(1.2 kg)가 차체에 합쳐짐, 빈 링크(IMU·초음파·surface)는 사라짐
    assert abs(m.links["base_link"].inertial.mass - (97.0 + 2 * 1.2)) < 1e-6
    assert not {"imu_link", "front_laser_link", "surface"} & set(m.links)
    # 모든 바퀴가 바닥에 닿음 (캐스터 바퀴 중심 높이 = 캐스터 반지름)
    for n in ("fl", "fr", "bl", "br"):
        z = m.link_tf(f"{n}_caster_wheel_link")[2, 3]
        assert abs(z - m.links[f"{n}_caster_wheel_link"].collisions[0].size[0]) < 1e-6


def test_mesh_matches_spec_and_robot_a_config():
    v, f = load_stl(MIR_DIR / "meshes" / "collision" / "mir_250_base.stl")
    lo, hi = v.min(0), v.max(0)
    size = hi - lo
    print(f"  차체 메시 {size[0]:.3f} × {size[1]:.3f} m, 바닥 틈 {lo[2] * 1000:.0f} mm, 윗면 {hi[2]:.3f} m, 삼각형 {len(f)}개")
    assert abs(size[0] - MIR250.body_len) < 0.002 and abs(size[1] - MIR250.body_wid) < 0.002
    assert abs(hi[2] - MIR250.top_z) < 0.002 and lo[2] > 0.0  # 차체 볼록 껍질이 바닥에 닿지 않음
    cfg = RobotAConfig()
    assert (cfg.base_len, cfg.base_wid, cfg.base_h) == (MIR250.body_len, MIR250.body_wid, MIR250.top_z)
    # URDF 시각 메시 원점 = body_center_x (구동 바퀴 축 → 차체 중심)
    base = parse_urdf().links["base_link"]
    assert abs(base.visuals[0].tf[0, 3] - MIR250.body_center_x) < 1e-9 and abs(0.5 * (lo[0] + hi[0])) < 1e-3


def test_rotation_helpers():
    for rpy in [(0, 0, 0), (math.pi / 2, 0, 0), (0.3, -0.7, 2.0), (math.pi, 0, 0.25 * math.pi)]:
        r = make_tf(rpy=rpy)[:3, :3]
        assert np.allclose(r @ r.T, np.eye(3)) and abs(np.linalg.det(r) - 1) < 1e-9
        w, x, y, z = matrix_to_quat_wxyz(r)
        rq = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                       [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                       [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        assert np.allclose(rq, r)


def test_urdf_regenerates_identically_if_xacro():
    from mir250_asset import generate_urdf

    try:
        with tempfile.TemporaryDirectory() as d:
            out = generate_urdf(Path(d) / "urdf" / "mir_250.urdf")
            assert out.read_text(encoding="utf-8") == URDF_PATH.read_text(encoding="utf-8"), "저장소 URDF 가 xacro 결과와 다름"
    except RuntimeError:
        print("  (xacro 없음 → 건너뜀)")


# ============================================================
# 2. USD (pxr)
# ============================================================
def test_build_usd_articulation_if_pxr():
    if not _has_pxr():
        return
    from pxr import Usd, UsdGeom, UsdPhysics

    from mir250_asset import build_usd
    from robot_usd_utils import find_articulation_root, find_wheels

    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / "mir250.usd"
        info = build_usd(out)
        st = Usd.Stage.Open(str(out))
        assert find_articulation_root(st, "/MiR250") == "/MiR250"
        lj, rj, radius, base_w = find_wheels(st, "/MiR250")
        print(f"  find_wheels: {lj}/{rj}, 반지름 {radius:.3f} m, 간격 {base_w:.3f} m")
        assert (lj, rj) == ("left_wheel_joint", "right_wheel_joint") and info["wheel_joints"] == [lj, rj]
        assert abs(radius - MIR250.wheel_radius) < 1e-6 and abs(base_w - MIR250.wheel_base) < 1e-6
        driven = [p.GetName() for p in st.Traverse() if p.IsA(UsdPhysics.RevoluteJoint) and p.HasAPI(UsdPhysics.DriveAPI, "angular")]
        assert sorted(driven) == ["left_wheel_joint", "right_wheel_joint"], "캐스터는 자유 회전"
        assert not st.GetPrimAtPath("/MiR250").GetAttribute("physxArticulation:enabledSelfCollisions").Get()
        bodies = [p for p in st.Traverse() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
        assert len(bodies) == 11
        for p in bodies:  # 중첩 강체 없음
            assert not p.GetParent().HasAPI(UsdPhysics.RigidBodyAPI)
        # 관절 프레임이 맞는지: 부모 localPos0 → 월드 = 자식 링크 원점
        xf = UsdGeom.XformCache()
        for p in st.Traverse():
            if p.IsA(UsdPhysics.RevoluteJoint):
                j = UsdPhysics.Joint(p)
                b0 = st.GetPrimAtPath(j.GetBody0Rel().GetTargets()[0])
                b1 = st.GetPrimAtPath(j.GetBody1Rel().GetTargets()[0])
                w0 = xf.GetLocalToWorldTransform(b0).Transform(j.GetLocalPos0Attr().Get())
                assert np.allclose(np.array(w0), np.array(xf.GetLocalToWorldTransform(b1).ExtractTranslation()), atol=1e-6)
        rng = UsdGeom.BBoxCache(0, ["default"]).ComputeWorldBound(st.GetPrimAtPath("/MiR250")).ComputeAlignedRange()
        assert abs(rng.GetMin()[2]) < 1e-6, "바퀴 아래가 바닥(z=0)"


def test_robot_a_mir_mode_if_pxr():
    if not _has_pxr():
        return
    from pxr import Usd, UsdGeom, UsdPhysics

    from mir250_asset import build_usd
    from robot_a_conveyor import build_demo_stage

    with tempfile.TemporaryDirectory() as d:
        mir = Path(d) / "assets" / "mir250.usd"
        build_usd(mir)
        out = Path(d) / "ra.usd"
        info = build_demo_stage(str(out), mir_usd=str(mir))
        st = Usd.Stage.Open(str(out))
        cfg = RobotAConfig()
        bc = UsdGeom.BBoxCache(0, ["default"])
        rng = lambda p: bc.ComputeWorldBound(st.GetPrimAtPath(p)).ComputeAlignedRange()  # noqa: E731
        for robot in ("/World/RobotA", "/World/Formation/RobotB"):
            body = rng(f"{robot}/MiR/base_link")
            frame = rng(f"{robot}/Chassis/ModuleFrame")
            # 모듈이 MiR 차체 바로 위, 앞뒤·좌우 중심이 맞음
            assert abs(frame.GetMin()[2] - cfg.base_h) < 1e-6
            assert np.allclose(np.array(body.GetMidpoint())[:2], np.array(frame.GetMidpoint())[:2], atol=0.002)
            mount = UsdPhysics.FixedJoint(st.GetPrimAtPath(f"{robot}/Mount"))
            assert str(mount.GetBody0Rel().GetTargets()[0]) == f"{robot}/MiR/base_link"
            assert mount.GetExcludeFromArticulationAttr().Get()
            assert UsdPhysics.FixedJoint(st.GetPrimAtPath(f"{robot}/Lock")).GetExcludeFromArticulationAttr().Get()
            chassis = st.GetPrimAtPath(f"{robot}/Chassis")
            assert not chassis.GetAttribute("physics:kinematicEnabled").Get(), "MiR 모드 모듈은 동적 강체"
            assert st.GetPrimAtPath(f"{robot}/Lane").GetAttribute("physics:kinematicEnabled").Get()
            assert not st.GetPrimAtPath(f"{robot}/Chassis/MiR250").IsValid(), "상자 차체는 없어야 함"
        assert info["robot_a"]["base"] == "mir250" and info["robot_a"]["base_link"] == "/World/RobotA/MiR/base_link"
        # reference 는 씬 기준 상대 경로
        refs = st.GetPrimAtPath("/World/RobotA/MiR").GetMetadata("references").GetAddedOrExplicitItems()
        assert refs and not os.path.isabs(refs[0].assetPath)
        for p in st.Traverse():  # 중첩 강체 없음 (reference 안 포함)
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                q = p.GetParent()
                while q and not q.IsPseudoRoot():
                    assert not q.HasAPI(UsdPhysics.RigidBodyAPI), f"중첩 강체 {p.GetPath()}"
                    q = q.GetParent()


# ============================================================
# 3. 대형 주행 (단순 차동구동 모델)
# ============================================================
def _corners(x, y, yaw, length, width):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[x + c * dx - s * dy, y + s * dx + c * dy]
                     for dx, dy in ((length / 2, width / 2), (length / 2, -width / 2), (-length / 2, -width / 2), (-length / 2, width / 2))])


def _overlap(p, q) -> bool:
    for poly in (p, q):  # 분리축 정리
        for i in range(4):
            e = poly[(i + 1) % 4] - poly[i]
            n = np.array([-e[1], e[0]])
            a, b = p @ n, q @ n
            if a.max() < b.min() or b.max() < a.min():
                return False
    return True


def _run_formation(route, gap=0.10, dt=1 / 60, t_max=900.0):
    cfg = RobotAConfig()
    form = Formation(gap=gap)
    offsets = {"A": form.robot_center_x(Role.FRONT, cfg), "B": form.robot_center_x(Role.REAR, cfg)}
    fc = FormationCoordinator(route, FormationConfig(offsets=offsets), FollowerConfig(v_max=0.4))
    size = {"H": NOVA, "A": (cfg.base_len, cfg.base_wid), "B": (cfg.base_len, cfg.base_wid)}
    poses = {n: list(p) for n, p in fc.start_poses().items()}
    t, settle, worst, hits = 0.0, 0.0, 0.0, 0
    while t < t_max and not fc.done:
        cmd = fc.step({n: tuple(p) for n, p in poses.items()})
        for n, (v, w) in cmd.items():
            x, y, yaw = poses[n]
            poses[n] = [x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw + w * dt]
        t += dt
        rect = {n: _corners(*poses[n], *size[n]) for n in poses}
        hits += sum(_overlap(rect[a], rect[b]) for a, b in (("H", "A"), ("H", "B"), ("A", "B")))
        settle = settle + dt if all(fc.in_aisle(n) for n in fc.names) else 0.0
        if settle > 5.0:
            worst = max(worst, *(abs(e) for e in fc.errors.values()))
    return fc, poses, t, worst, hits


def test_route_path_projection():
    route = aisle_route(aisle_waypoints(FarmConfig(row_length=8.0)), aisle=1, serpentine=True)
    path = RoutePath(route)
    for s in np.linspace(0, path.length - 1e-6, 50):
        x, y, _ = path.pose_at(s)
        assert abs(path.project(x, y, path.segment_of(s)) - s) < 1e-6
    # 옆 통로 위 점을 지금 구간으로만 투영 → 다른 통로로 건너뛰지 않음
    i = path.segment_of(3.0)
    x, y, _ = path.pose_at(3.0)
    assert abs(path.project(x, y + 1.3, i) - 3.0) < 1e-6


def test_formation_single_aisle_keeps_gap():
    route = aisle_route(aisle_waypoints(FarmConfig(row_length=8.0)), aisle=1)
    fc, poses, t, worst, hits = _run_formation(route)
    print(f"  통로 1개: {t:.1f} s, 통로 안 간격 오차 최대 {worst * 100:.1f} cm, 충돌 {hits}")
    assert fc.done and hits == 0 and worst < 0.02  # 간격 10 ± 2 cm (파이프라인 문서 3단계 완료 기준)
    # 순서 유지: B < H < A (진행 방향 +X)
    assert poses["B"][0] < poses["H"][0] < poses["A"][0]


def test_formation_serpentine_no_collision():
    route = aisle_route(aisle_waypoints(FarmConfig(row_length=8.0)), aisle=1, serpentine=True)
    fc, poses, t, worst, hits = _run_formation(route)
    print(f"  지그재그 통로 5개: {t:.1f} s, 통로 안 간격 오차 최대 {worst * 100:.1f} cm, 충돌 {hits}")
    assert fc.done and hits == 0 and worst < 0.02


def test_turn_gap_is_needed():
    """회전 구간 간격을 넓히지 않으면 90° 모서리에서 차체가 겹친다 → turn_extra_gap 의 근거."""
    route = aisle_route(aisle_waypoints(FarmConfig(row_length=8.0)), aisle=1, serpentine=True)
    cfg = RobotAConfig()
    form = Formation()
    offsets = {"A": form.robot_center_x(Role.FRONT, cfg), "B": form.robot_center_x(Role.REAR, cfg)}
    fc = FormationCoordinator(route, FormationConfig(offsets=offsets, turn_extra_gap=0.0), FollowerConfig(v_max=0.4))
    size = {"H": NOVA, "A": (cfg.base_len, cfg.base_wid), "B": (cfg.base_len, cfg.base_wid)}
    poses = {n: list(p) for n, p in fc.start_poses().items()}
    hits, dt = 0, 1 / 60
    for _ in range(int(400 / dt)):
        if fc.done:
            break
        for n, (v, w) in fc.step({n: tuple(p) for n, p in poses.items()}).items():
            x, y, yaw = poses[n]
            poses[n] = [x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw + w * dt]
        rect = {n: _corners(*poses[n], *size[n]) for n in poses}
        hits += sum(_overlap(rect[a], rect[b]) for a, b in (("H", "A"), ("H", "B")))
    print(f"  회전 구간 간격 그대로: 겹친 스텝 {hits}")
    assert hits > 0


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            try:
                fn()
                print(f"PASS {name}")
            except Exception as e:  # noqa: BLE001
                fails += 1
                print(f"FAIL {name}: {type(e).__name__}: {e}")
    print(f"{'모두 통과' if fails == 0 else f'{fails}개 실패'}")
    sys.exit(1 if fails else 0)
