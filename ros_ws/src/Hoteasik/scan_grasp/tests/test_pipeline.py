"""pipeline.py 순수 함수 테스트 (ROS 노드 없이)."""
from types import SimpleNamespace

import numpy as np
import pytest

from pipeline import (add_grasps, frame_is_after, make_berry_id, pack_detections, select_targets,
                      unpack_detections)
from ros_image import ripeness_of

NAN = float('nan')


class _T:
    """Ultralytics 텐서 흉내: .cpu().numpy() 만 된다."""

    def __init__(self, a):
        self._a = np.asarray(a)

    def cpu(self):
        return self

    def numpy(self):
        return self._a

    def __len__(self):
        return len(self._a)


class _Boxes:
    def __init__(self, boxes, cls, conf):
        self.xyxy, self.cls, self.conf = _T(boxes), _T(cls), _T(conf)

    def __len__(self):
        return len(self.xyxy)


def _result(boxes, cls, conf, kpts):
    keypoints = None if kpts is None else SimpleNamespace(data=_T(kpts))
    return SimpleNamespace(boxes=_Boxes(boxes, cls, conf), keypoints=keypoints)


FAKE_KPTS = np.array([[[10, 20, 0.9], [11, 30, 0.9], [12, 40, 0.9]],
                      [[50, 60, 0.8], [51, 70, 0.8], [52, 80, 0.8]]], float)
FAKE = _result([[0, 0, 5, 5], [6, 6, 9, 9]], [0, 1], [0.9, 0.4], FAKE_KPTS)
EMPTY = _result(np.zeros((0, 4)), np.zeros(0), np.zeros(0), np.zeros((0, 3, 3)))


def test_pack_unpack_roundtrip():
    packed = pack_detections(FAKE)
    assert packed['class_ids'] == [0, 1]
    assert len(packed['boxes_xyxy']) == 8 and len(packed['keypoints_xy']) == 12
    berries = unpack_detections(**packed)
    assert berries[0]['cls'] == 0 and berries[0]['conf'] == pytest.approx(0.9)
    np.testing.assert_allclose(berries[1]['kpts'], FAKE_KPTS[1][:, :2])
    assert berries[1]['box'] == pytest.approx([6, 6, 9, 9])


def test_pack_empty_result():
    assert pack_detections(EMPTY) == {'class_ids': [], 'confidences': [],
                                      'boxes_xyxy': [], 'keypoints_xy': []}


def test_pack_without_keypoints_gives_nan():
    packed = pack_detections(_result([[0, 0, 5, 5]], [0], [0.9], None))
    assert len(packed['keypoints_xy']) == 6 and all(np.isnan(packed['keypoints_xy']))
    assert unpack_detections(**packed)[0]['kpts'] is None


def test_unpack_missing_keypoint_gives_none():
    kp = [10, 20, 11, 30, 12, 40,
          50, 60, NAN, 70, 52, 80]  # 두 번째 딸기의 꼭지(인덱스 1) x 가 nan
    berries = unpack_detections([0, 0], [0.9, 0.8], [0.0] * 8, kp)
    assert berries[0]['kpts'] is not None and berries[1]['kpts'] is None


def test_unpack_length_mismatch_raises():
    with pytest.raises(ValueError):
        unpack_detections([0], [0.9], [0.0] * 4, [0.0] * 5)


def test_ripeness_of():
    assert ripeness_of({'cls': 0, 'conf': 0.9}) == pytest.approx(0.9)
    assert ripeness_of({'cls': 1, 'conf': 0.9}) == pytest.approx(0.1)


K = np.array([[100.0, 0, 50], [0, 100.0, 50], [0, 0, 1]])


def test_frame_is_after_same_or_later():
    assert frame_is_after(10, 0, 10 * 10**9)
    assert frame_is_after(10, 1, 10 * 10**9)


def test_frame_is_after_earlier_is_false():
    assert not frame_is_after(9, 999_999_999, 10 * 10**9)


def test_add_grasps_flat_depth():
    berries = [{'cls': 0, 'conf': 0.9, 'box': [0] * 4,
                'kpts': np.array([[50, 40], [50, 60], [50, 80]], float)},
               {'cls': 0, 'conf': 0.8, 'box': [0] * 4, 'kpts': None}]
    add_grasps(berries, np.full((100, 100), 0.5, np.float32), K, 1.0)
    np.testing.assert_allclose(berries[0]['grasp']['xyz'], [0.0, 0.0, 0.5], atol=1e-6)
    np.testing.assert_allclose(berries[0]['grasp_uv'], [50, 50])
    assert berries[1]['grasp'] is None and berries[1]['grasp_uv'] is None


def test_select_targets_filters_and_sorts():
    berries = [{'cls': 0, 'conf': 0.85, 'base_xyz': (1, 2, 3)},
               {'cls': 0, 'conf': 0.95, 'base_xyz': (4, 5, 6)},
               {'cls': 0, 'conf': 0.70, 'base_xyz': (7, 8, 9)},   # 숙도 0.70 < 0.8
               {'cls': 0, 'conf': 0.99, 'base_xyz': None}]        # 파지점 없음
    out = select_targets(berries, 0.8)
    assert [d['conf'] for d in out] == [0.95, 0.85]
    assert out[0]['ripeness'] == pytest.approx(0.95)


def test_select_targets_empty_when_all_unripe():
    assert select_targets([{'cls': 1, 'conf': 0.9, 'base_xyz': (0, 0, 0)}], 0.8) == []


def test_make_berry_id():
    assert make_berry_id(12, 34, 0) == '12_34_0'
