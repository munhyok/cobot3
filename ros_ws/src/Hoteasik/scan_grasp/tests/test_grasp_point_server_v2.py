"""grasp_point_server_v2: 파지 이미지에 줄기 점·꼭지와 그 사이 선을 그리는지 (ROS 노드 없이)."""
import importlib

import numpy as np
import pytest

pytest.importorskip('rclpy')
gps = pytest.importorskip('grasp_point_server')

import pipeline  # noqa: E402


@pytest.fixture
def v2(monkeypatch):
    # 테스트가 끝나면 v1 의 add_grasps·_draw 로 되돌린다 (다른 테스트에 영향 없게)
    monkeypatch.setattr(gps, 'add_grasps', pipeline.add_grasps)
    monkeypatch.setattr(gps.GraspPointServer, '_draw', gps.GraspPointServer._draw)
    import grasp_point_server_v2
    return importlib.reload(grasp_point_server_v2)


def _target(stem=(20, 10), calyx=(20, 50)):
    kpts = np.array([stem, calyx, (20, 80)], float)
    return {'kpts': kpts}


def test_draw_stem_calyx_marks_both_points_and_line(v2):
    img = np.zeros((100, 60, 3), np.uint8)
    v2.draw_stem_calyx(img, [_target()])
    assert tuple(img[10, 20]) == v2.STEM_COLOR
    assert tuple(img[50, 20]) == v2.CALYX_COLOR
    assert img[30, 20].any()  # 두 점 사이 선


def test_draw_stem_calyx_skips_berry_without_keypoints(v2):
    img = np.zeros((100, 60, 3), np.uint8)
    v2.draw_stem_calyx(img, [{'kpts': None}])
    assert not img.any()


def test_server_v2_swaps_draw(v2):
    assert gps.GraspPointServer._draw is v2.draw_v2
