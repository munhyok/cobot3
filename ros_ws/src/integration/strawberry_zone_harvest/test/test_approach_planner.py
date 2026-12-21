"""카메라-위 접근 자세 계획 테스트 (strawberry_motion_node 계획 방식과 동일 조건)."""

import numpy as np
import pytest
from strawberry_harvest.m0609_kinematics import M0609Kinematics
from strawberry_harvest.unit_converter import quat_xyzw_to_rotmat

from strawberry_zone_harvest.approach_planner import plan_camera_up_approach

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
