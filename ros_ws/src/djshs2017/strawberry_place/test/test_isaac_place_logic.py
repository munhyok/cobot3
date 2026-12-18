"""isaac/place_demo_logic.py 단독 테스트 (Isaac 없이). 자르는 자세에서 놓기 계획으로 넘어가는 것까지 확인한다.

    python3 test/test_isaac_place_logic.py
    python3 -m pytest test/test_isaac_place_logic.py -q
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

from _common import ARM, DEPTH, INNER_X, INNER_Y, ZONE_CENTERS, crate_pose_long, run_all

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "isaac"))

import place_demo_logic as L  # noqa: E402
from strawberry_place.core.arm_kinematics import ik_path, solve_ik  # noqa: E402
from strawberry_place.core.collision_world import CollisionWorld, crate_boxes  # noqa: E402
from strawberry_place.core.place_path import RETREAT, PlaceParams, plan_approach, plan_place  # noqa: E402
from strawberry_place.core.reachability import ShootParams  # noqa: E402

LAYOUT = L.DemoLayout()


def _cut_joints(stem) -> list[np.ndarray]:
    poses = L.harvest_poses(stem, LAYOUT)
    found = [r.q for r in (solve_ik(ARM, poses[0], [seed]) for seed in L.harvest_seeds(stem, LAYOUT.approach_yaw)) if r.success]
    assert found, "접근 시작 자세 IK 실패"
    first = L.least_wrist_twist(found)
    rest = ik_path(ARM, poses[1:], first)
    assert rest is not None, "접근 직선 경로 IK 실패"
    return [first] + rest


def test_layout_matches_test_layout():
    assert np.allclose(L.crate_seat_pose(LAYOUT), crate_pose_long(0.05))
    x, y, z = L.crate_bottom_xyz(LAYOUT)
    assert abs(z - (-0.0513 - 0.003)) < 1e-12 and abs(x - 0.6872) < 1e-12 and y == 0
    bottom = np.eye(4)
    bottom[:3, 3] = (x, y, z)
    assert np.allclose(L.seat_from_bottom(bottom, LAYOUT.floor_t), L.crate_seat_pose(LAYOUT))


def test_stems_in_a_row_on_the_side():
    one = L.stem_positions(LAYOUT, 1)
    assert np.allclose(one[0], (0.0, 0.5187, 0.3748), atol=1e-9)  # 팔의 왼쪽(+Y), 문혁 시험과 같은 높이
    # 자를 때 link_6은 문혁 수확 단독 시험과 같은 거리 (0.275) → 팔 자세가 같다
    assert abs(L.cut_grasp_pose(one[0], LAYOUT.approach_dir)[1, 3] - ARM.tcp[2, 3] - 0.2747) < 1e-9
    three = L.stem_positions(LAYOUT, 3)
    assert np.allclose(three[1], one[0])
    assert np.allclose(three[2] - three[1], -np.array([1, 0, 0]) * 0.07)  # 베드 방향(−X ~ +X)으로 7 cm 간격
    assert all(abs(p[1] - 0.5187) < 1e-9 for p in three)


def test_cut_pose_convention():
    """자를 때: 손끝이 접근 방향, 파지 y가 위(칼날이 패드 위), 손가락은 수평으로 벌어진다."""
    stem = L.stem_positions(LAYOUT, 1)[0]
    t = L.cut_grasp_pose(stem, LAYOUT.approach_dir)
    assert np.allclose(t[:3, 2], (0, 1, 0)) and np.allclose(t[:3, 1], (0, 0, 1))
    assert abs(t[2, 0]) < 1e-12 and abs(np.linalg.det(t[:3, :3]) - 1) < 1e-12
    assert np.allclose(t[:3, 3], stem - np.array([0, 0, L.BLADE_ABOVE_PAD]))  # 패드가 줄기의 자르는 점 바로 아래
    # 문혁 시험의 접근 자세(1번 관절만 돌리면 같은 자세): 접근 +X일 때 파지 x가 월드 +Y
    t0 = L.cut_grasp_pose((0.4947, 0.0, 0.3748), (1, 0, 0))
    assert np.allclose(t0[:3, 0], (0, 1, 0)) and np.allclose(t0[:3, 3], (0.4947, 0.0, 0.3583))
    try:
        L.cut_grasp_pose(stem, (0, 0.5, 0.5))
    except ValueError:
        return
    raise AssertionError("기울어진 접근 방향을 받아들임")


def test_harvest_path_is_straight_and_reachable():
    for stem in L.stem_positions(LAYOUT, 3):
        poses = L.harvest_poses(stem, LAYOUT)
        assert len(poses) == 11 and np.allclose(poses[0][:3, 3], poses[-1][:3, 3] - LAYOUT.approach_dir * 0.10)
        qs = _cut_joints(stem)
        for q, pose in zip(qs, poses):
            got = ARM.fk(q)
            assert np.linalg.norm(got[:3, 3] - pose[:3, 3]) < 3e-4 and np.allclose(got[:3, :3], pose[:3, :3], atol=2e-3)
        assert max(float(np.max(np.abs(b - a))) for a, b in zip(qs[:-1], qs[1:])) < 0.2  # 관절이 튀지 않는다
        assert abs(math.degrees(qs[-1][3])) < 60, np.degrees(qs[-1])  # 손목이 뒤집힌 해가 아니다


def test_swing_waypoints_fold_then_turn():
    q_from = np.radians([5.0, 10.0, 80.0, 0.0, 90.0, 0.0])
    q_to = _cut_joints(L.stem_positions(LAYOUT, 3)[2])[0]
    fold, end = L.swing_waypoints(q_from, q_to)
    assert fold[0] == q_from[0] and np.allclose(fold[1:], q_to[1:]) and np.allclose(end, q_to)
    # 도는 동안 손끝(파지점)은 팔 축에서 일정한 거리에 있고, 그 거리는 가장 가까운 줄기보다 안쪽이다
    radius = [float(np.hypot(*ARM.fk(q)[:2, 3])) for q in L.sample_joint_path(fold, [end], 1.0, 0.05)]
    assert max(radius) - min(radius) < 1e-9 and max(radius) < LAYOUT.stem_reach - 0.05, radius


def test_sample_joint_path():
    q0 = np.zeros(6)
    a, b = np.array([0.2, 0, 0, 0, 0, 0.0]), np.array([0.2, 0.6, 0, 0, 0, 0.0])
    out = L.sample_joint_path(q0, [a, b], 0.8, 0.01)
    assert len(out) == 80 and np.allclose(out[-1], b)
    assert np.allclose(out[19], a)  # 0.2 : 0.6 = 20 : 60 스텝
    steps = [float(np.max(np.abs(y - x))) for x, y in zip([q0] + out[:-1], out)]
    assert max(steps) < 0.0101 and min(steps) > 0.0099  # 일정한 속도
    assert L.sample_joint_path(q0, [], 1.0, 0.01) == []
    hold = L.sample_joint_path(a, [a], 0.1, 0.01)
    assert len(hold) == 10 and all(np.allclose(q, a) for q in hold)
    assert len(L.sample_joint_path(q0, [a], 0.0, 0.01)) == 1  # 시간이 0이어도 끝점은 준다


def test_zone_heights_from_berries():
    cells = [(c[0] - 0.045, c[0] + 0.045, c[1] - 0.045, c[1] + 0.045) for c in ZONE_CENTERS]
    empty = L.zone_heights([], 0.015, cells)
    assert max(empty[0]) == 0 and max(empty[1]) == 0
    cx, cy = ZONE_CENTERS[7]
    peak, mean = L.zone_heights([(cx, cy, 0.015)], 0.015, cells)
    assert abs(peak[7] - 0.030) < 0.001 and all(p == 0 for i, p in enumerate(peak) if i != 7)
    # 반구(위쪽 절반) + 원기둥(아래쪽) 부피 ÷ 칸 넓이: (2/3 + 1) π r³ / 0.09²
    want = (5 / 3) * math.pi * 0.015**3 / 0.09**2
    assert abs(mean[7] - want) < 0.0003, (mean[7], want)
    stacked = L.zone_heights([(cx, cy, 0.015), (cx, cy, 0.043)], 0.015, cells)[0]
    assert abs(stacked[7] - 0.058) < 0.001  # 위에 쌓인 딸기의 윗면
    edge = L.zone_heights([(cx + 0.045, cy, 0.015)], 0.015, cells)[0]  # 칸 경계 위의 딸기는 두 칸에 걸친다
    assert edge[7] > 0.02 and edge[8] > 0.02


def test_berry_shape_raises_heights():
    """높이는 지름 30 mm 공이 아니라 실제 모양(길이 40 mm 캡슐 + 줄기 21 mm)으로 만든다."""
    cells = [(c[0] - 0.045, c[0] + 0.045, c[1] - 0.045, c[1] + 0.045) for c in ZONE_CENTERS]
    cx, cy = ZONE_CENTERS[7]
    ball = L.zone_heights([(cx, cy, 0.015)], 0.015, cells)

    up = np.eye(4)  # 서 있는 딸기: 캡슐 아래 끝이 바닥, 줄기는 위로
    up[:3, 3] = (cx, cy, 0.020)
    sp = L.berry_spheres(up)
    assert len(sp) > 10 and abs(max(z + r for _, _, z, r in sp) - (0.020 + 0.020 + 0.021 + 0.0016)) < 1e-9
    peak, mean = L.zone_heights(sp, 0.015, cells)
    assert abs(peak[7] - 0.0626) < 0.001  # 줄기 끝 (가는 줄기도 격자에서 빠지지 않는다)
    assert mean[7] > ball[1][7] * 1.3  # 공으로 볼 때보다 평균 높이가 높다

    lying = np.eye(4)  # 누운 딸기: 축이 상자 x 방향
    lying[:3, :3] = [[0, 0, 1], [0, 1, 0], [-1, 0, 0]]
    lying[:3, 3] = (cx - 0.010, cy, 0.015)
    peak, mean = L.zone_heights(L.berry_spheres(lying), 0.015, cells)
    assert abs(peak[7] - 0.030) < 0.001  # 최고 높이는 공과 같고
    assert mean[7] > ball[1][7] * 1.25  # 덮는 면적이 넓어 평균은 높다
    # 캡슐 부피 = 구 + 원기둥. 아래쪽을 채워서 본 평균: (구 5/3 π r³ + 원기둥 부분 길이 × (π r²/2 + 2 r²)) ÷ 칸 넓이
    want = ((5 / 3) * math.pi * 0.015**3 + 0.010 * (math.pi * 0.015**2 / 2 + 2 * 0.015**2)) / 0.09**2
    stemless = L.zone_heights(L.berry_spheres(lying, stem_len=1e-6, stem_radius=1e-7), 0.015, cells)[1][7]
    assert abs(stemless - want) < 0.0005, (stemless, want)

    # 평균을 낼 때 8 mm보다 낮은 칸은 0으로 친다 (높이맵과 같은 규칙). 바닥에 반쯤 묻힌 구의 가장자리가 그렇다
    half = [(cx, cy, 0.0)]
    assert 0 < L.zone_heights(half, 0.015, cells, min_fill_height=0.008)[1][7] < L.zone_heights(half, 0.015, cells)[1][7]
    assert L.zone_heights([(cx, cy, 0.015)], 0.015, cells, min_fill_height=0.008)[1][7] == ball[1][7]  # 바닥 위의 구는 그대로


def test_robots_layout():
    """두 로봇 배치: 로봇 사이 간격과 상자가 덱 안쪽으로 들어간 거리를 더한 것이 놓기 계산의 간격이다."""
    r = L.RobotsLayout()
    assert abs(r.crate_inset - 0.1375) < 1e-12 and abs(r.crate_gap - 0.1875) < 1e-12  # 덱 가운데 상자, 로봇 간격 5 cm
    assert abs(r.crate_drop - (0.5543 - 0.504)) < 1e-12 and r.ground_z == -0.5543
    lay = r.demo_layout(approach_yaw=0.0)
    x, y, z = L.crate_bottom_xyz(lay)
    # 상자 중심 = 팔 → 앞 끝 0.3747 + 로봇 간격 0.05 + 차체 앞 끝 → 상자 중심 0.40, 바닥 아랫면 = 벨트 윗면 + 1 mm
    assert abs(x - (0.3747 + 0.05 + 0.40)) < 1e-12 and y == 0 and abs(z - (-0.5543 + 0.501)) < 1e-12
    # 적재 로봇을 180° 돌려 놓았을 때 덱 좌표의 상자 자리(−crate_rest, 0)가 같은 점이어야 한다
    dx, dy, dz = r.loader_dock_xyz
    assert abs((dx - (-r.crate_rest)) - x) < 1e-12 and dz == r.ground_z and r.loader_yaw_deg == 180.0
    assert r.harvester_xyz == (0.234, 0.0, -0.5543)  # 차체 기준점. 팔 베이스(−0.234, +0.5543)가 원점에 온다
    near = L.RobotsLayout(crate_rest=0.2725)  # 상자를 덱 앞 끝까지 당겨도 교환대와의 틈 1 cm는 남는다
    assert abs(near.crate_gap - near.robot_gap - 0.01) < 1e-12
    for bad in (dict(crate_rest=0.2625), dict(crate_rest=0.54), dict(robot_gap=-0.01)):
        try:
            L.RobotsLayout(**bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_robots_layout_front_and_rear():
    """적재 로봇 2대: A는 앞, B는 뒤. 둘 다 수확 로봇을 등지면 스토퍼 쪽 끝이 수확 로봇을 향한다."""
    a = L.RobotsLayout(side=1, facing_out=True)
    b = L.RobotsLayout(side=-1, facing_out=True)
    assert a.loader_yaw_deg == 0.0 and b.loader_yaw_deg == 180.0  # 서로 반대 방향으로 빠져나간다
    assert L.RobotsLayout(side=1).loader_yaw_deg == 180.0 and L.RobotsLayout(side=-1).loader_yaw_deg == 0.0  # 마주 보는 배치
    assert abs(a.crate_inset - 0.1375) < 1e-12 and abs(b.crate_inset - 0.1375) < 1e-12  # 덱 가운데면 어느 쪽 끝에서든 같다
    xa = L.crate_bottom_xyz(a.demo_layout())[0]
    xb = L.crate_bottom_xyz(b.demo_layout())[0]
    assert abs(xa - (0.3747 + 0.05 + 0.40)) < 1e-12 and abs(xb + (0.3534 + 0.05 + 0.40)) < 1e-12  # 뒤는 차체 끝이 2 cm 가깝다
    for r, x in ((a, xa), (b, xb)):  # 덱 좌표의 상자 자리(−crate_rest, 0)를 월드로 옮기면 상자 중심과 같아야 한다
        c = math.cos(math.radians(r.loader_yaw_deg))
        assert abs(r.loader_dock_xyz[0] + c * (-r.crate_rest) - x) < 1e-12, (r.side, r.loader_dock_xyz, x)
    # 차체는 겹치지 않는다: 가까운 끝이 수확 로봇 차체 끝에서 robot_gap만큼 떨어져 있다
    assert abs((a.loader_dock_xyz[0] - a.loader_len) - (0.3747 + 0.05)) < 1e-12
    assert abs((b.loader_dock_xyz[0] + b.loader_len) + (0.3534 + 0.05)) < 1e-12
    # 스토퍼 쪽으로 상자를 붙이면(crate_rest 큼) 등진 배치에서는 수확 로봇에 가까워진다
    near = L.RobotsLayout(side=-1, facing_out=True, crate_rest=0.5295)
    assert abs(near.crate_inset - 0.008) < 1e-9 and near.crate_gap < b.crate_gap
    assert b.demo_layout().crate_side == -1 and abs(b.demo_layout().arm_front - 0.3534) < 1e-12


def test_zone_of_and_inside_crate():
    cells = [(c[0] - 0.045, c[0] + 0.045, c[1] - 0.045, c[1] + 0.045) for c in ZONE_CENTERS]
    assert L.zone_of(cells, *ZONE_CENTERS[4]) == 4 and L.zone_of(cells, 0.5, 0.0) == -1
    assert L.inside_crate((0.18, 0.09, 0.015), INNER_X, INNER_Y, DEPTH)
    assert not L.inside_crate((0.30, 0.0, 0.015), INNER_X, INNER_Y, DEPTH)  # 벽 밖
    assert not L.inside_crate((0.0, 0.0, 0.15), INNER_X, INNER_Y, DEPTH)  # 아직 손에 있음


def test_to_frame_and_hang_report():
    t = L.cut_grasp_pose((0.0, 0.5187, 0.3748), (0, 1, 0))
    below = t[:3, 3] + np.array([0, 0, -0.04])  # 자른 직후: 패드 아래 40 mm
    p = L.to_frame(t, below)
    assert np.allclose(p, (0, -0.04, 0))  # 파지 좌표의 −y 쪽
    r = L.hang_report(p)
    assert abs(r["angle_deg"] - 90) < 1e-9 and abs(r["side"] - 0.04) < 1e-12 and r["side_y"] < 0
    assumed = L.hang_report((0, 0, 0.04))  # 놓기 로직의 가정: 손끝 방향으로 매달림
    assert assumed["angle_deg"] == 0 and assumed["along_tool"] == 0.04


def test_place_plan_continues_from_cut_pose():
    """자른 직후의 관절각에서 후퇴 → 촬영 자세 → 15구역 놓기가 모두 계획된다 (시험 배치, 벽·카메라 충돌 검사 포함)."""
    pose = L.crate_seat_pose(LAYOUT)
    world = CollisionWorld(ARM, crate_boxes(pose, INNER_X, INNER_Y, DEPTH))
    shoot = ShootParams(eyes=L.LONG_SHOOT_EYES)
    params = PlaceParams()
    for stem in L.stem_positions(LAYOUT, 3):
        q_cut = _cut_joints(stem)[-1]
        approach = plan_approach(ARM, pose, q_cut, shoot, params, world)
        retreat = approach.segment(RETREAT)
        back = ARM.fk(retreat.q_end)[:3, 3] - ARM.fk(q_cut)[:3, 3]
        assert np.allclose(back, -LAYOUT.approach_dir * params.retreat, atol=1e-3)  # 손끝 반대 방향으로 12 cm
        assert np.allclose(ARM.fk(retreat.q_end)[:3, :3], ARM.fk(q_cut)[:3, :3], atol=2e-3)  # 자세는 그대로
    tilts = []
    for c in ZONE_CENTERS:
        plan = plan_place(ARM, pose, c, 0.042, approach.q_shoot, math.pi / 2, params, world)
        tilts.append(round(math.degrees(plan.tilt)))
    assert tilts == [0, 0, 0, 15, 25] * 3, tilts


if __name__ == "__main__":
    raise SystemExit(run_all(globals()))
