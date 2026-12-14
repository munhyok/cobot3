"""grasp_v2.py 테스트: 꼭지에서 줄기 점 방향 고정 거리 파지점.

K: 초점 100 px, 중심 (50, 50). 깊이 0.5 m 에서 1 px = 5 mm.
"""
import numpy as np
import pytest

import grasp
import grasp_v2

K = np.array([[100.0, 0, 50], [0, 100.0, 50], [0, 0, 1]])
Z = 0.5
FLAT = np.full((100, 100), Z, np.float32)
CALYX = (50, 60)            # 카메라 좌표 (0, 0.05, 0.5)
STEM_FAR = (50, 40)         # 꼭지 위 20 px = 10 cm (분기점에 찍힌 경우)
STEM_NEAR = (50, 59)        # 꼭지 위 1 px = 5 mm (고정 거리보다 가까움)
CALYX_XYZ = np.array([0.0, 0.05, Z])


def test_far_stem_gives_fixed_distance_toward_stem():
    r = grasp_v2.grasp3d(STEM_FAR, CALYX, FLAT, K)
    assert r['ok'] and r['reason'] == ''
    assert np.linalg.norm(r['xyz'] - CALYX_XYZ) == pytest.approx(grasp_v2.GRASP_DIST_M)
    np.testing.assert_allclose(r['xyz'], [0.0, 0.05 - grasp_v2.GRASP_DIST_M, Z], atol=1e-9)


def test_far_stem_v2_stays_closer_to_calyx_than_v1():
    v1 = grasp.grasp3d(STEM_FAR, CALYX, FLAT, K)['xyz']
    v2 = grasp_v2.grasp3d(STEM_FAR, CALYX, FLAT, K)['xyz']
    assert np.linalg.norm(v1 - CALYX_XYZ) == pytest.approx(0.05)   # v1: 10 cm 의 절반
    assert np.linalg.norm(v2 - CALYX_XYZ) < np.linalg.norm(v1 - CALYX_XYZ)


def test_distance_does_not_depend_on_stem_point_distance():
    for stem in [(50, 50), (50, 40), (50, 20)]:   # 5, 10, 20 cm
        xyz = grasp_v2.grasp3d(stem, CALYX, FLAT, K)['xyz']
        assert np.linalg.norm(xyz - CALYX_XYZ) == pytest.approx(grasp_v2.GRASP_DIST_M)


def test_custom_distance():
    xyz = grasp_v2.grasp3d(STEM_FAR, CALYX, FLAT, K, dist_m=0.03)['xyz']
    assert np.linalg.norm(xyz - CALYX_XYZ) == pytest.approx(0.03)


def test_near_stem_stops_at_stem_point():
    r = grasp_v2.grasp3d(STEM_NEAR, CALYX, FLAT, K)
    assert r['ok']
    np.testing.assert_allclose(r['xyz'], r['stem_xyz'])


def test_diagonal_stem_keeps_direction():
    stem = (70, 40)  # 오른쪽 위 대각선
    r = grasp_v2.grasp3d(stem, CALYX, FLAT, K)
    axis = (r['stem_xyz'] - r['calyx_xyz']) / np.linalg.norm(r['stem_xyz'] - r['calyx_xyz'])
    step = r['xyz'] - r['calyx_xyz']
    np.testing.assert_allclose(step / np.linalg.norm(step), axis, atol=1e-9)
    assert np.linalg.norm(step) == pytest.approx(grasp_v2.GRASP_DIST_M)


def test_stem_depth_used_when_close_to_calyx():
    depth = FLAT.copy()
    depth[35:46, 45:56] = Z - 0.01  # 줄기 점이 1 cm 앞 (허용 3 cm 안)
    r = grasp_v2.grasp3d(STEM_FAR, CALYX, depth, K)
    assert r['stem_depth'] == 'stem'
    assert r['stem_xyz'][2] == pytest.approx(Z - 0.01)
    assert np.linalg.norm(r['xyz'] - r['calyx_xyz']) == pytest.approx(grasp_v2.GRASP_DIST_M)


def test_stem_depth_jump_falls_back_to_calyx_depth():
    depth = FLAT.copy()
    depth[35:46, 45:56] = Z + 0.2  # 줄기 점 깊이가 뒤 배경에 걸림
    r = grasp_v2.grasp3d(STEM_FAR, CALYX, depth, K)
    assert r['ok'] and r['stem_depth'] == 'calyx'
    assert r['stem_xyz'][2] == pytest.approx(Z) and r['xyz'][2] == pytest.approx(Z)


def test_missing_stem_depth_falls_back_to_calyx_depth():
    depth = FLAT.copy()
    depth[35:46, 45:56] = 0.0
    r = grasp_v2.grasp3d(STEM_FAR, CALYX, depth, K)
    assert r['ok'] and r['stem_depth'] == 'calyx'


def test_no_calyx_depth():
    r = grasp_v2.grasp3d(STEM_FAR, CALYX, np.zeros((100, 100), np.float32), K)
    assert not r['ok'] and r['reason'] == 'no_depth' and r['xyz'] is None


def test_zero_axis():
    r = grasp_v2.grasp3d(CALYX, CALYX, FLAT, K)
    assert not r['ok'] and r['reason'] == 'zero_axis' and r['xyz'] is None


def test_depth_scale_mm():
    depth_mm = np.full((100, 100), 500, np.uint16)  # D455 원시 깊이 (mm)
    a = grasp_v2.grasp3d(STEM_FAR, CALYX, depth_mm, K, depth_scale=0.001)['xyz']
    b = grasp_v2.grasp3d(STEM_FAR, CALYX, FLAT, K)['xyz']
    np.testing.assert_allclose(a, b, atol=1e-9)


def test_project_uv_inverts_backproject():
    xyz = grasp.backproject(37.0, 71.0, Z, K)
    np.testing.assert_allclose(grasp_v2.project_uv(xyz, K), [37.0, 71.0])
