"""카메라-위 접근 자세 계획 테스트 (strawberry_motion_node 계획 방식과 동일 조건)."""

import numpy as np
import pytest
from strawberry_harvest.m0609_kinematics import M0609Kinematics
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat

from integration_rl.approach_planner import (
    camera_height_above_gripper,
    estimate_bed_wall_y_m,
    min_camera_height_on_path,
    path_link_corridor_metrics,
    plan_camera_up_approach,
)

MOTION = dict(pre_dist=0.10, retreat_dist=0.08, z_offset=0.025, steps=10)


@pytest.fixture(scope='module')
def kin():
    return M0609Kinematics()


@pytest.mark.parametrize('target', [
    (0.05, 0.50, 0.55), (-0.25, 0.45, 0.60), (0.25, 0.55, 0.50), (0.10, -0.50, 0.55),
])
def test_camera_up_quat_and_motion_node_path_feasible(kin, target) -> None:
    res = plan_camera_up_approach(kin, np.array(target), roll_deg=0.0, **MOTION)
    assert res is not None
    quat, yaw_off = res
    R = quat_xyzw_to_rotmat(quat)
    assert R[2, 1] == pytest.approx(1.0, abs=1e-6)      # 툴 +Y 위 -> 카메라·칼날(+Y) 모두 위
    assert R[2, 2] == pytest.approx(0.0, abs=1e-6)      # 접근축 수평
    assert R[1, 2] * target[1] > 0                      # 딸기 쪽으로 접근
    # 모션 노드의 첫 후보(받은 자세 그대로)가 성공해야 대체 후보로 넘어가지 않음
    adj = np.array(target) + np.array([0.0, 0.0, MOTION['z_offset']])
    _, ok = kin.plan_cartesian_line(adj - R[:, 2] * MOTION['pre_dist'], adj, quat,
                                    steps=MOTION['steps'])
    assert ok
    assert yaw_off in (0.0, 10.0, -10.0, 20.0, -20.0, 30.0, -30.0, 40.0, -40.0)


def test_unreachable_returns_none(kin) -> None:
    assert plan_camera_up_approach(kin, np.array([1.5, 0.0, 0.3]), roll_deg=0.0, **MOTION) is None


CAM = (-0.0115, 0.0450, 0.0526)        # zones_v2.yaml camera_offset_link6_m (+Y 상단 장착)
SCAN_LEFT = np.radians([73.35, -64.68, 96.39, 1.58, 80.30, 89.12])   # v2 첫 관측 자세 (아래 22°)
SCAN_RIGHT = SCAN_LEFT + np.radians([-180.0, 0, 0, 0, 0, 0])


def test_home_and_scan_poses_have_camera_above(kin) -> None:
    for q in (np.radians([0, 0, 90, 0, 90, 0]), SCAN_LEFT, SCAN_RIGHT):
        assert camera_height_above_gripper(kin, q, CAM) > 0.02


@pytest.mark.parametrize('target, scan', [
    ((0.0, 0.45, 0.60), SCAN_LEFT),
    ((0.25, 0.45, 0.50), SCAN_LEFT),
    ((-0.25, 0.45, 0.60), SCAN_LEFT),
    ((0.0, -0.50, 0.45), SCAN_RIGHT),
])
def test_whole_motion_keeps_camera_above_with_scan_start(kin, target, scan) -> None:
    res = plan_camera_up_approach(kin, np.array(target), roll_deg=0.0, **MOTION,
                                  start_q=scan, cam_offset_link6=CAM, min_camera_above_m=0.02)
    assert res is not None
    quat, _ = res
    R = quat_xyzw_to_rotmat(quat)
    adj = np.array(target) + np.array([0.0, 0.0, MOTION['z_offset']])
    path, ok = kin.plan_cartesian_line(adj - R[:, 2] * MOTION['pre_dist'], adj, quat,
                                       steps=MOTION['steps'], warm_start=scan)
    assert ok
    back, ok = kin.plan_cartesian_line(adj, adj - R[:, 2] * MOTION['retreat_dist'], quat,
                                       steps=MOTION['steps'], warm_start=path[-1])
    assert ok
    assert min_camera_height_on_path(kin, [scan] + path + back + [scan], CAM) >= 0.02


def test_v1_wrong_roll_dips_camera_below(kin) -> None:
    """회귀 확인: +Y 상단 장착 카메라에 구버전 roll=180°를 쓰면 접근 시 카메라가 그리퍼 아래로 내려간다."""
    target = np.array([0.05, 0.50, 0.55])
    res = plan_camera_up_approach(kin, target, roll_deg=180.0, **MOTION,
                                  start_q=SCAN_LEFT, cam_offset_link6=CAM, min_camera_above_m=0.02)
    assert res is None


def test_compact_yaw_selection_maximizes_bed_clearance(kin) -> None:
    """측면 오프셋 딸기에서 정면 0°보다 팔꿈치·손목 여유가 큰 비스듬한 접근각을 자동 선택한다."""
    scan = np.radians([90.0, -52.0, 118.0, 0.0, 36.0, 90.0])
    target = np.array([0.25, 0.56, 0.28])
    res = plan_camera_up_approach(
        kin, target, roll_deg=0.0, **MOTION,
        start_q=scan, cam_offset_link6=CAM, min_camera_above_m=0.02,
        bed_wall_y_m=0.52,
    )
    assert res is not None
    quat, chosen_yaw = res
    assert abs(chosen_yaw) >= 10.0  # 정면 대신 더 안전한 비스듬한 각도 선택
    R = quat_xyzw_to_rotmat(quat)
    adj = target + np.array([0.0, 0.0, MOTION['z_offset']])
    path, ok = kin.plan_cartesian_line(adj - R[:, 2] * MOTION['pre_dist'], adj, quat,
                                       steps=MOTION['steps'], warm_start=scan)
    assert ok
    m = path_link_corridor_metrics(kin, path, side_sign=1.0)
    assert m['max_arm_y'] <= 0.52 - 0.055 + 1e-6
    assert m['max_opp_y'] <= 0.56 - 0.055 + 1e-6


def test_estimate_bed_wall_y_m_ignores_sparse_leaves() -> None:
    """스캔 Depth에서 소수의 앞쪽 잎사귀를 무시하고 실제 베드 벽 거리(y=0.50 m)를 정확히 추정한다."""
    h, w = 120, 160
    K = np.array([[200.0, 0.0, 80.0], [0.0, 200.0, 60.0], [0.0, 0.0, 1.0]], dtype=float)
    # 카메라가 (0, 0.10, 0.30)에서 +Y 방향을 정면으로 바라봄 (cam +Z = base +Y, cam +X = base -X, cam +Y = base -Z)
    T = np.array([
        [-1.0,  0.0, 0.0, 0.00],
        [ 0.0,  0.0, 1.0, 0.10],
        [ 0.0, -1.0, 0.0, 0.30],
        [ 0.0,  0.0, 0.0, 1.00],
    ], dtype=float)
    # 베드 벽이 y = 0.50 m -> 깊이 d = 0.40 m, 소수 잎(5%)이 y = 0.38 m (d = 0.28 m)
    depth = np.full((h, w), 0.40, dtype=np.float32)
    depth[50:60, 70:85] = 0.28
    est = estimate_bed_wall_y_m(depth, K, T, side_sign=1.0, stride=2)
    assert est is not None
    assert abs(est - 0.50) < 0.02


def test_tuck_pose_fits_inside_safe_cylinder_at_all_j1(kin) -> None:
    """접힘 회전 자세 [-45, 115, 0, 60, 90]은 모든 J1 각도에서 반경 0.35 m 이내에 머문다."""
    for j1_deg in range(-180, 181, 30):
        q = np.radians([j1_deg, -45.0, 115.0, 0.0, 60.0, 90.0])
        pts = kin.link_positions(q)
        max_r = float(np.hypot(pts[:, 0], pts[:, 1]).max())
        assert max_r <= 0.35
        assert camera_height_above_gripper(kin, q, CAM) > 0.05
