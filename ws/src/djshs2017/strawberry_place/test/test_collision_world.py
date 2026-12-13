"""collision_world 단독 테스트.  python3 test/test_collision_world.py"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import numpy as np  # noqa: E402

from _common import ARM, CRATE_POSE, DEPTH, INNER_X, INNER_Y, Z_HOVER, Z_LOW, run_all  # noqa: E402
from strawberry_place.core.arm_kinematics import solve_ik  # noqa: E402
from strawberry_place.core.collision_world import (  # noqa: E402
    CAMERA_OFFSET, Box, CollisionWorld, ToolShape, crate_boxes, zone_pile_boxes)
from strawberry_place.core.reachability import default_seeds, tool_down_pose  # noqa: E402

WORLD = CollisionWorld(ARM, crate_boxes(CRATE_POSE, INNER_X, INNER_Y, DEPTH))
ALONG_Y, ALONG_X = np.pi / 2, 0.0  # 손가락이 벌어지는 상자 축


def _q(xy, z, yaw=ALONG_Y):
    pose = tool_down_pose(CRATE_POSE, xy, z, yaw)
    r = solve_ik(ARM, pose, default_seeds(pose))
    assert r.success, (xy, z)
    return r.q


def test_camera_spheres_cover_the_d455_body():
    pts, rad, names = ToolShape().spheres(with_berry=False)
    cam = pts[[n == "camera" for n in names]]
    r = rad[[n == "camera" for n in names]]
    assert len(cam) >= 4 and np.allclose(cam[:, 2], CAMERA_OFFSET[2])  # 패드 중심에서 뒤로 0.15 m (가정값)
    body = cam[np.isclose(cam[:, 1], CAMERA_OFFSET[1])]
    assert abs((body[:, 0] + r[0]).max() - 0.062) < 1e-9 and abs((body[:, 0] - r[0]).min() + 0.062) < 1e-9  # 폭 124 mm
    assert np.max(np.diff(np.sort(body[:, 0]))) <= 2 * r[0]  # 구 사이에 빈틈 없음
    assert len(cam) == len(body) + 1  # 브래킷 구 1개
    none = ToolShape(camera_center=None).spheres(with_berry=False)[2]
    assert "camera" not in none


def test_camera_hit_is_reported():
    q = _q((0.0, 0.0), Z_LOW)
    cam = ARM.fk(q) @ np.array([*CAMERA_OFFSET, 1.0])
    world = CollisionWorld(ARM, [Box("shelf", cam[:3], np.array([0.01, 0.01, 0.01]))])
    assert any(h.part == "camera" and h.box == "shelf" for h in world.check(q, with_berry=False))
    bare = CollisionWorld(ARM, world.boxes, ToolShape(camera_center=None))
    assert not any(h.part == "camera" for h in bare.check(q, with_berry=False))


def test_zone_pile_boxes():
    centers = [(-0.09, 0.0), (0.0, 0.0), (0.09, 0.0)]
    boxes = zone_pile_boxes(np.eye(4), centers, (0.09, 0.09), 0.04, skip=1)
    assert [b.name for b in boxes] == ["pile_0", "pile_2"]
    assert np.allclose(boxes[0].center, (-0.09, 0.0, 0.02)) and np.allclose(boxes[0].half, (0.045, 0.045, 0.02))
    varied = zone_pile_boxes(np.eye(4), centers, (0.09, 0.09), [0.0, 0.03, float("nan")])
    assert [b.name for b in varied] == ["pile_1"]  # 빈 구역·측정 없는 구역은 뺀다
    try:
        zone_pile_boxes(np.eye(4), centers, (0.09, 0.09), [0.01])
    except ValueError:
        return
    raise AssertionError("높이 개수가 다른데 받아들임")


def test_box_distance():
    b = Box("b", np.zeros(3), np.array([0.1, 0.2, 0.3]))
    d = b.distance(np.array([[0.2, 0, 0], [0, 0, 0], [0.1, 0.2, 0.3], [0.2, 0.3, 0.3]]))
    assert np.allclose(d, [0.1, -0.1, 0.0, np.hypot(0.1, 0.1)])
    rot = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])  # z축 90°
    assert abs(Box("r", np.zeros(3), np.array([0.1, 0.2, 0.3]), rot).distance(np.array([[0.25, 0, 0]]))[0] - 0.05) < 1e-12


def test_hover_and_release_at_center_are_free():
    assert WORLD.check(_q((0.0, 0.0), Z_HOVER)) == []  # 딸기를 매단 채 대기
    assert WORLD.check(_q((0.0, 0.0), Z_LOW), with_berry=False, tool_margin=0.003, released=True) == []


def test_berry_hits_wall_and_floor():
    edge = (0.0, INNER_Y / 2 + 0.007)  # 벽 바로 위
    hits = WORLD.check(_q(edge, 0.11))
    assert any(h.part == "berry" and h.box == "crate_wall_y+" for h in hits), hits
    assert not any(h.part == "berry" for h in WORLD.check(_q(edge, 0.11), with_berry=False))
    # 빈 구역의 놓는 높이에서는 매달린 딸기가 바닥에 닿는다 (설계상 딸기가 먼저 닿아 눕는다 → 하강 검사에서 딸기는 뺀다)
    hits = WORLD.check(_q((0.0, 0.0), Z_LOW), tool_margin=0.003)
    assert any(h.part == "berry" and h.box == "crate_floor" for h in hits), hits


def test_tool_tip_hits_floor_only_below_release_height():
    q = _q((0.0, 0.0), 0.030)  # 니퍼 팁 끝이 바닥 2 mm 아래
    assert any(h.part == "fingertip" and h.box == "crate_floor"
               for h in WORLD.check(q, with_berry=False, tool_margin=0.003))
    assert WORLD.check(_q((0.0, 0.0), Z_LOW), with_berry=False, tool_margin=0.003) == []  # 팁이 바닥 위 10 mm


def test_released_fingers_fit_in_edge_zone_but_not_at_the_wall():
    edge_zone = (0.18, 0.09)  # 모서리 구역 중심: 벽까지 x 47.5 mm, y 50 mm
    for yaw in (ALONG_Y, ALONG_X):
        assert WORLD.check(_q(edge_zone, Z_LOW, yaw), with_berry=False, tool_margin=0.003, released=True) == []
    near_wall = (0.0, INNER_Y / 2 - 0.030)  # 벽에서 30 mm: 벌린 손가락(반폭 34.7 mm)이 벽에 닿는다
    hits = WORLD.check(_q(near_wall, Z_LOW, ALONG_Y), with_berry=False, tool_margin=0.003, released=True)
    assert any(h.part == "finger" and h.box == "crate_wall_y+" for h in hits), hits
    # 닫힌 손가락(반폭 25.2 mm)이나 벽과 나란히 벌린 손가락은 닿지 않는다
    assert WORLD.check(_q(near_wall, Z_LOW, ALONG_Y), with_berry=False, tool_margin=0.003) == []
    assert WORLD.check(_q(near_wall, Z_LOW, ALONG_X), with_berry=False, tool_margin=0.003, released=True) == []


def test_path_free_reports_first_hit():
    free = [_q((0.0, 0.0), z) for z in (Z_HOVER, 0.12, 0.08, Z_LOW)]
    assert WORLD.path_free(free, with_berry=False, tool_margin=0.003) == (True, [])
    ok, hits = WORLD.path_free([*free, _q((0.0, 0.0), 0.028)], with_berry=False, tool_margin=0.003)
    assert not ok and hits


def test_tool_shape_spheres():
    tool = ToolShape()
    pts, rad, names = tool.spheres(True)
    assert names.count("fingertip") == 2 and names.count("blade") == 2 and names.count("berry") >= 2
    berry = pts[[n == "berry" for n in names]]
    assert abs((berry[:, 2] + 0.018).max() - 0.065) < 1e-9 and abs((berry[:, 2] - 0.018).min() - 0.015) < 1e-9
    tip = pts[[n == "fingertip" for n in names]]
    assert abs((tip[:, 2] + tool.tip_radius).max() - tool.lowest) < 1e-12 and tool.lowest == 0.032

    def half_width(released):
        p, r, n = tool.spheres(False, released)
        f = [k == "finger" for k in n]
        return float((np.abs(p[f, 0]) + r[f]).max())

    assert abs(half_width(False) - 0.0252) < 1e-9 and abs(half_width(True) - 0.0347) < 1e-9
    assert "berry" not in tool.spheres(False)[2]


if __name__ == "__main__":
    sys.exit(run_all(globals()))
