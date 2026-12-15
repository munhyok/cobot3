"""place_path 단독 테스트.  python3 test/test_place_path.py"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

from _common import (ARM, CRATE_POSE, DEPTH, INNER_X, INNER_Y, LONG_SHOOT_EYES, Z_HOVER, Z_LOW, crate_pose_long,  # noqa: E402
                     harvest_q, run_all)
from strawberry_place.core.arm_kinematics import invert_pose  # noqa: E402
from strawberry_place.core.collision_world import CollisionWorld, crate_boxes  # noqa: E402
from strawberry_place.core.error_codes import ARM_IK_FAILED, PATH_BLOCKED  # noqa: E402
from strawberry_place.core.place_path import (  # noqa: E402
    ASCEND, DESCEND_FAST, DESCEND_SLOW, GRIP_OPEN, GRIP_RELEASE, OPEN_FULL, RELEASE, RETREAT, SETTLE, SHOOT_SETTLE,
    SHOOT_TURN, TO_SHOOT, TRANSFER, PlaceParams, PlanError, plan_approach, plan_place)
from strawberry_place.core.reachability import ShootParams, camera_height  # noqa: E402

WORLD = CollisionWorld(ARM, crate_boxes(CRATE_POSE, INNER_X, INNER_Y, DEPTH))
Q0 = harvest_q()
YAW = math.pi / 2
P = PlaceParams()
APPROACH = plan_approach(ARM, CRATE_POSE, Q0, world=WORLD)
QS = APPROACH.q_shoot  # 촬영 자세 (2단계 시작점)

LONG = crate_pose_long(0.05)  # 세로 배치
LONG_WORLD = CollisionWorld(ARM, crate_boxes(LONG, INNER_X, INNER_Y, DEPTH))
LONG_APPROACH = plan_approach(ARM, LONG, Q0, ShootParams(eyes=LONG_SHOOT_EYES), world=LONG_WORLD)
LQS = LONG_APPROACH.q_shoot
FAR, NEAR = (0.18, 0.09), (-0.18, 0.09)  # 팔에서 가장 먼 열 / 가장 가까운 열


def _in_long(q):
    return invert_pose(LONG) @ ARM.fk(q)


def _in_crate(q):
    return (invert_pose(CRATE_POSE) @ ARM.fk(q))[:3, 3]


def test_approach_goes_to_shoot_pose():
    assert [s.name for s in APPROACH.segments] == [RETREAT, TO_SHOOT, SHOOT_SETTLE]
    assert APPROACH.segment(SHOOT_SETTLE).duration == P.shoot_settle
    shoot = ShootParams()
    cam = invert_pose(CRATE_POSE) @ ARM.fk(QS) @ shoot.t_grasp_cam  # 촬영 자세에서 FK로 구한 카메라 자세
    assert np.allclose(cam, APPROACH.t_crate_cam, atol=1e-3)
    assert np.allclose(cam[:3, 3], shoot.eyes[APPROACH.info["candidate"] // len(shoot.rolls)], atol=1e-3)
    to_center = -cam[:3, 3] / np.linalg.norm(cam[:3, 3])
    assert cam[:3, 2] @ to_center > 0.9999  # 카메라가 상자 바닥 중심을 본다
    assert 1.0 < APPROACH.duration < 10.0, APPROACH.duration


def test_retreat_is_straight_along_tool_axis():
    start = ARM.fk(Q0)
    end = ARM.fk(APPROACH.segment(RETREAT).q_end)
    assert np.allclose(end[:3, 3], start[:3, 3] - 0.12 * start[:3, 2], atol=3e-4)
    for q in APPROACH.segment(RETREAT).q_path:  # 중간 점도 직선 위, 자세는 그대로
        t = ARM.fk(q)
        d = t[:3, 3] - start[:3, 3]
        assert np.linalg.norm(d - (d @ start[:3, 2]) * start[:3, 2]) < 3e-4
        assert np.allclose(t[:3, :3], start[:3, :3], atol=2e-3)


def test_unreachable_shoot_pose_is_reported():
    far = ShootParams(eyes=((0.0, -1.5, 0.5),))  # 팔에서 2 m 떨어진 촬영 위치
    try:
        plan_approach(ARM, CRATE_POSE, Q0, far)
    except PlanError as e:
        assert e.code == ARM_IK_FAILED
    else:
        raise AssertionError("닿지 않는 촬영 자세를 계획함")
    # 첫 후보가 안 되면 다음 후보를 쓴다
    ok = plan_approach(ARM, CRATE_POSE, Q0, ShootParams(eyes=((0.0, -1.5, 0.5), (0.0, 0.30, 0.50))))
    assert ok.info["candidate"] >= len(ShootParams().rolls)


def test_place_segment_order_and_heights():
    h = 0.012 + 0.042  # 구역 최고 높이 12 mm → 파지 높이
    plan = plan_place(ARM, CRATE_POSE, (0.0, 0.09), h, QS, YAW, world=WORLD)
    assert [s.name for s in plan.segments] == [TRANSFER, SETTLE, DESCEND_FAST, DESCEND_SLOW, RELEASE, ASCEND, OPEN_FULL]
    assert abs(plan.z_hover - Z_HOVER) < 1e-12 and abs(plan.z_release - h) < 1e-12
    assert np.allclose(_in_crate(plan.segment(TRANSFER).q_end), (0.0, 0.09, Z_HOVER), atol=3e-4)
    assert np.allclose(_in_crate(plan.segment(DESCEND_FAST).q_end), (0.0, 0.09, h + P.slow_zone), atol=3e-4)
    assert np.allclose(_in_crate(plan.segment(DESCEND_SLOW).q_end), (0.0, 0.09, h), atol=3e-4)
    assert np.allclose(_in_crate(plan.segment(ASCEND).q_end), (0.0, 0.09, Z_HOVER), atol=3e-4)
    rel, full = plan.segment(RELEASE), plan.segment(OPEN_FULL)
    assert rel.gripper == GRIP_RELEASE and rel.finger_joint == 0.99  # 놓을 때는 약 10°만 벌린다
    assert full.gripper == GRIP_OPEN and full.finger_joint is None  # 완전 개방은 상자 위로 올라온 뒤


def test_descent_is_vertical_and_tool_stays_down():
    plan = plan_place(ARM, CRATE_POSE, (-0.18, -0.09), Z_LOW, QS, YAW, world=WORLD)  # 먼 모서리 구역, 빈 칸
    for name in (DESCEND_FAST, DESCEND_SLOW, ASCEND):
        for q in plan.segment(name).q_path:
            t = ARM.fk(q)
            assert np.allclose(_in_crate(q)[:2], (-0.18, -0.09), atol=3e-4) and t[2, 2] < -0.9999
    assert abs(_in_crate(plan.segment(DESCEND_SLOW).q_end)[2] - Z_LOW) < 3e-4


def test_far_column_is_placed_tilted():
    """세로 배치: 가까운 열은 수직 그대로, 먼 열은 손끝을 팔에서 먼 쪽으로 기울여 놓는다."""
    near = plan_place(ARM, LONG, NEAR, Z_LOW, LQS, YAW, world=LONG_WORLD)
    assert near.tilt == 0.0 and near.info["pull"] == 0.0
    far = plan_place(ARM, LONG, FAR, Z_LOW, LQS, YAW, world=LONG_WORLD)
    assert [s.name for s in far.segments] == [s.name for s in near.segments]  # 구간 순서는 같다
    assert 0 < math.degrees(far.tilt) <= 30, math.degrees(far.tilt)
    pull = P.berry_bottom * P.berry_follow * math.sin(far.tilt)
    assert abs(far.info["pull"] - pull) < 1e-12 and 0.010 < pull < 0.020
    for name in (DESCEND_FAST, DESCEND_SLOW, ASCEND):
        for q in far.segment(name).q_path:
            t = _in_long(q)
            assert np.allclose(t[:2, 3], (FAR[0] - pull, FAR[1]), atol=4e-4)  # 하강·상승은 수직, 파지점은 팔 쪽으로 당김
            assert np.allclose(t[:3, 2], (math.sin(far.tilt), 0, -math.cos(far.tilt)), atol=2e-3)  # 기울기 그대로
            assert abs(abs(t[1, 0]) - 1) < 1e-4  # 손가락 축 = 상자 짧은 변
    assert abs(_in_long(far.segment(DESCEND_SLOW).q_end)[2, 3] - Z_LOW) < 3e-4
    assert far.info["camera_up"] > 0.15  # 손목 카메라가 위쪽
    hover = ARM.fk(far.info["q_hover"])
    assert abs(camera_height(LONG, hover) - far.info["camera_up"]) < 1e-3


def test_tilt_can_be_fixed_or_switched_off():
    table_tilt = math.radians(25)
    fixed = plan_place(ARM, LONG, FAR, Z_LOW, LQS, YAW, world=LONG_WORLD, tilt=table_tilt)
    assert fixed.tilt == table_tilt  # 도달 표가 정한 기울기를 그대로 쓴다
    for call in (lambda: plan_place(ARM, LONG, FAR, Z_LOW, LQS, YAW, tilt=0.0),  # 먼 열은 수직으로 닿지 않는다
                 lambda: plan_place(ARM, LONG, FAR, Z_LOW, LQS, YAW, params=PlaceParams(tilt_options=(0.0,))),
                 lambda: plan_place(ARM, CRATE_POSE, (0.0, 0.0), Z_LOW, QS, YAW, tilt=table_tilt)):  # 가로는 못 기울임
        try:
            call()
        except PlanError as e:
            assert e.code == ARM_IK_FAILED, e
        else:
            raise AssertionError("계획되면 안 되는 놓기가 계획됨")
    no_shift = plan_place(ARM, LONG, FAR, Z_LOW, LQS, YAW, params=PlaceParams(berry_follow=0.0))
    assert no_shift.info["pull"] == 0.0
    assert np.allclose(_in_long(no_shift.segment(DESCEND_SLOW).q_end)[:2, 3], FAR, atol=4e-4)


def test_speed_and_timing_limits():
    plan = plan_place(ARM, CRATE_POSE, (0.0, 0.0), Z_LOW, QS, YAW)
    tr = plan.segment(TRANSFER)
    assert np.all(np.abs(tr.q_end - QS) / tr.duration <= P.joint_speed_scale * ARM.velocity + 1e-9)
    assert max(np.max(np.abs(b - a)) for a, b in zip([QS, *tr.q_path], tr.q_path)) <= P.joint_step + 1e-9
    slow = plan.segment(DESCEND_SLOW)
    assert slow.tcp_speed == P.slow_speed and slow.duration >= P.slow_zone / P.slow_speed
    assert plan.segment(SETTLE).duration == P.settle and plan.segment(RELEASE).duration == P.release_wait
    total = APPROACH.duration + plan.duration
    assert 5.0 < total < 20.0, total


def test_unreachable_zone_and_bad_heights():
    far = CRATE_POSE.copy()
    far[0, 3] += 0.30
    try:
        plan_place(ARM, far, (0.0, -0.09), Z_LOW, QS, YAW)
    except PlanError as e:
        assert e.code == ARM_IK_FAILED
    else:
        raise AssertionError("닿지 않는 구역을 계획함")
    try:  # 벽 가까이에서는 벌린 손가락이 벽에 닿는다
        plan_place(ARM, CRATE_POSE, (0.0, INNER_Y / 2 - 0.030), Z_LOW, QS, YAW, world=WORLD, yaw=YAW)
    except PlanError as e:
        assert e.code == PATH_BLOCKED and ("RELEASE" in e.message or "ASCEND" in e.message), e
    else:
        raise AssertionError("벽에 닿는 놓기를 계획함")
    for bad in (0.0, Z_HOVER, 0.30):  # 파지 높이가 범위 밖
        try:
            plan_place(ARM, CRATE_POSE, (0.0, 0.0), bad, QS, YAW)
        except PlanError as e:
            assert e.code == PATH_BLOCKED
        else:
            raise AssertionError(f"파지 높이 {bad}를 받아들임")


def test_fixed_yaw_and_params_validation():
    a = plan_place(ARM, CRATE_POSE, (0.0, 0.0), Z_LOW, QS, YAW, yaw=YAW)
    b = plan_place(ARM, CRATE_POSE, (0.0, 0.0), Z_LOW, QS, YAW, yaw=YAW + math.pi)
    assert a.yaw == YAW and b.yaw == YAW + math.pi
    best = plan_place(ARM, CRATE_POSE, (0.0, 0.0), Z_LOW, QS, YAW)
    assert best.info["transfer_angle"] == min(a.info["transfer_angle"], b.info["transfer_angle"])
    assert abs(PlaceParams().z_hover - Z_HOVER) < 1e-12
    for bad in (lambda: PlaceParams(slow_speed=0.0), lambda: PlaceParams(berry_follow=1.5),
                lambda: PlaceParams(tilt_options=())):
        try:
            bad()
        except ValueError:
            continue
        raise AssertionError("잘못된 파라미터를 받아들임")


# 2026-12-14 Isaac 기록: 줄기 x = +0.07 / 0 / −0.07 에서 자른 직후 관절각 (도). 베드는 +y 쪽.
CUT_Q = {+0.07: (63, -24, 138, -51, -35, 135), 0.0: (88, -27, 140, -6, -23, 96), -0.07: (112, -24, 138, 45, -33, 50)}


def _max_into_plant(q_cut, plan):
    """후퇴 뒤 구간에서 손(딸기 구 제외)·팔이 자른 점의 면(자른 자세 z)을 넘어 들어간 최대 깊이. 음수 = 못 미침."""
    cut = ARM.fk(q_cut)
    world = CollisionWorld(ARM, [])
    tp, tr, _ = world.tool.spheres(False)
    deepest = -1.0
    for seg in plan.segments[1:]:
        for q in seg.q_path:
            tcp = ARM.fk(q)
            c, r = ARM.sphere_world(q)
            pts = np.vstack([c[world._keep], tp @ tcp[:3, :3].T + tcp[:3, 3]])
            rad = np.concatenate([r[world._keep], tr])
            deepest = max(deepest, float(((pts - cut[:3, 3]) @ cut[:3, 2] + rad).max()))
    return deepest


def test_plant_zone_forces_turn_first_behind_the_shoulder():
    shoot = ShootParams(eyes=LONG_SHOOT_EYES)
    for x, q in CUT_Q.items():
        q = np.radians(q)
        plan = plan_approach(ARM, LONG, q, shoot, world=LONG_WORLD)
        names = [s.name for s in plan.segments]
        depth = _max_into_plant(q, plan)
        assert depth < -P.plant_clearance, (x, depth)  # 금지 면(자른 점에서 5 cm 앞)을 넘지 않는다
        assert names[0] == RETREAT and names[-2:] == [TO_SHOOT, SHOOT_SETTLE]
        assert plan.info["turn_first"] == (SHOOT_TURN in names)
        if SHOOT_TURN in names:  # 1번 관절만 돈다
            turn = plan.segment(SHOOT_TURN)
            assert np.allclose(turn.q_end[1:], plan.segment(RETREAT).q_end[1:]) and np.isclose(turn.q_end[0], plan.q_shoot[0])
    # 팔 뒤쪽(x < 0)에서 딴 딸기: 바로 가면 식물 쪽으로 들어간다 → 먼저 돌아야 한다
    q = np.radians(CUT_Q[-0.07])
    free = plan_approach(ARM, LONG, q, shoot, PlaceParams(plant_clearance=None), world=LONG_WORLD)
    assert [s.name for s in free.segments] == [RETREAT, TO_SHOOT, SHOOT_SETTLE] and _max_into_plant(q, free) > 0.0
    assert plan_approach(ARM, LONG, q, shoot, world=LONG_WORLD).info["turn_first"]


def test_plant_zone_skipped_when_tool_points_down():
    plan = plan_approach(ARM, CRATE_POSE, QS, world=WORLD)  # 촬영 자세(손끝 아래)에서 다시 시작: 자른 자세가 아니다
    assert not plan.info["turn_first"]

if __name__ == "__main__":
    sys.exit(run_all(globals()))
