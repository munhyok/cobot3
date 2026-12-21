"""카메라-위 접근 자세 계획 테스트 (strawberry_motion_node 계획 방식과 동일 조건)."""

import numpy as np
import pytest
from strawberry_harvest.m0609_kinematics import M0609Kinematics
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat

from strawberry_zone_harvest_v2.approach_planner import (
    camera_height_above_gripper,
    min_camera_height_on_path,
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
    res = plan_camera_up_approach(kin, np.array(target), roll_deg=180.0, **MOTION)
    assert res is not None
    quat, yaw_off = res
    R = quat_xyzw_to_rotmat(quat)
    assert R[2, 1] == pytest.approx(-1.0, abs=1e-6)     # 툴 +Y 아래 -> 카메라(툴 -Y 쪽) 위
    assert R[2, 2] == pytest.approx(0.0, abs=1e-6)      # 접근축 수평
    assert R[1, 2] * target[1] > 0                      # 딸기 쪽으로 접근
    # 모션 노드의 첫 후보(받은 자세 그대로)가 성공해야 roll 없는 대체 후보로 넘어가지 않음
    adj = np.array(target) + np.array([0.0, 0.0, MOTION['z_offset']])
    _, ok = kin.plan_cartesian_line(adj - R[:, 2] * MOTION['pre_dist'], adj, quat,
                                    steps=MOTION['steps'])
    assert ok
    assert yaw_off in (0.0, 10.0, -10.0, 20.0, -20.0)


def test_unreachable_returns_none(kin) -> None:
    assert plan_camera_up_approach(kin, np.array([1.5, 0.0, 0.3]), roll_deg=180.0, **MOTION) is None


CAM = (-0.0115, -0.0550, 0.0526)       # zones_v2.yaml camera_offset_link6_m (장착 기울기 0)
SCAN_LEFT = np.radians([72.92, -50.85, 79.78, 1.97, 83.08, 88.99])   # v2 첫 관측 자세 (아래 22°)
SCAN_RIGHT = SCAN_LEFT + np.radians([-180.0, 0, 0, 0, 0, 0])


def test_home_and_scan_poses_have_camera_above(kin) -> None:
    for q in (np.radians([0, 0, 90, 0, 90, 0]), SCAN_LEFT, SCAN_RIGHT):
        assert camera_height_above_gripper(kin, q, CAM) > 0.02


@pytest.mark.parametrize('target, scan', [
    ((0.0, 0.40, 0.60), SCAN_LEFT),      # v1 계획(기본 warm start)은 이동 중 카메라가 그리퍼 아래로 감
    ((0.25, 0.40, 0.50), SCAN_LEFT),
    ((-0.25, 0.45, 0.60), SCAN_LEFT),
    ((0.0, -0.50, 0.45), SCAN_RIGHT),
])
def test_whole_motion_keeps_camera_above_with_scan_start(kin, target, scan) -> None:
    res = plan_camera_up_approach(kin, np.array(target), roll_deg=180.0, **MOTION,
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


def test_v1_plan_dips_camera_below_for_some_target(kin) -> None:
    """회귀 확인: 출발 자세를 모르는 v1 계획은 관측 자세 복귀 중 카메라가 그리퍼 아래로 간다."""
    target = np.array([0.0, 0.40, 0.60])
    quat, _ = plan_camera_up_approach(kin, target, roll_deg=180.0, **MOTION)
    R = quat_xyzw_to_rotmat(quat)
    adj = target + np.array([0.0, 0.0, MOTION['z_offset']])
    path, _ = kin.plan_cartesian_line(adj - R[:, 2] * MOTION['pre_dist'], adj, quat,
                                      steps=MOTION['steps'])
    back, _ = kin.plan_cartesian_line(adj, adj - R[:, 2] * MOTION['retreat_dist'], quat,
                                      steps=MOTION['steps'], warm_start=path[-1])
    assert min_camera_height_on_path(kin, [SCAN_LEFT] + path + back + [SCAN_LEFT], CAM) < 0.0
