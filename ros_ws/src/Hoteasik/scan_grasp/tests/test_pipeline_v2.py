"""pipeline_v2.add_grasps 와 grasp_point_server_v2 의 add_grasps 교체 테스트 (ROS 노드 없이)."""
import importlib

import numpy as np
import pytest

import grasp_v2
import pipeline
import pipeline_v2

K = np.array([[100.0, 0, 50], [0, 100.0, 50], [0, 0, 1]])
FLAT = np.full((100, 100), 0.5, np.float32)


def _berry(kpts):
    return {'cls': 0, 'conf': 0.9, 'box': [0] * 4,
            'kpts': None if kpts is None else np.array(kpts, float)}


def test_add_grasps_fixed_distance_and_uv():
    berries = [_berry([[50, 40], [50, 60], [50, 80]]),   # 줄기 점이 꼭지 위 10 cm
               _berry(None)]
    pipeline_v2.add_grasps(berries, FLAT, K, 1.0)
    g = berries[0]['grasp']
    assert g['ok']
    np.testing.assert_allclose(g['xyz'], [0.0, 0.05 - grasp_v2.GRASP_DIST_M, 0.5], atol=1e-9)
    np.testing.assert_allclose(berries[0]['grasp_uv'], [50, 57])   # 1.5 cm = 3 px
    assert berries[1]['grasp'] is None and berries[1]['grasp_uv'] is None


def test_add_grasps_no_depth_gives_no_uv():
    berries = [_berry([[50, 40], [50, 60], [50, 80]])]
    pipeline_v2.add_grasps(berries, np.zeros((100, 100), np.float32), K, 1.0)
    assert berries[0]['grasp']['reason'] == 'no_depth'
    assert berries[0]['grasp_uv'] is None


def test_pipeline_v2_reexports_v1_helpers():
    for name in ['unpack_detections', 'select_targets', 'make_berry_id', 'frame_is_after',
                 'pack_detections', 'MSG_OK', 'MSG_NO_TARGET']:
        assert getattr(pipeline_v2, name) is getattr(pipeline, name)


def test_server_v2_swaps_add_grasps(monkeypatch):
    pytest.importorskip('rclpy')
    gps = pytest.importorskip('grasp_point_server')
    # 테스트가 끝나면 v1 의 add_grasps 로 되돌린다 (다른 테스트에 영향 없게)
    monkeypatch.setattr(gps, 'add_grasps', pipeline.add_grasps)
    import grasp_point_server_v2
    importlib.reload(grasp_point_server_v2)
    assert gps.add_grasps is pipeline_v2.add_grasps
