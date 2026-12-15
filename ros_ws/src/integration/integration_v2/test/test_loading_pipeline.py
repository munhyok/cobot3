"""적재 슬롯 관리(CrateSlotManager) 및 MiR250 4베드 설정 단위 테스트."""

from pathlib import Path

import numpy as np

from integration_v2.crate_depth_finder import (
    decode_depth_image_m,
    decode_rgb_image_bgr,
    detect_green_crate_pose_3d,
    find_emptiest_crate_slot,
    measure_slot_surface_z,
)
from integration_v2.crate_slot_logic import CrateSlotManager, DualCrateSlotManager
from integration_v2.loader_route_planner import (
    build_loader_return_route,
    build_loader_to_station_route,
    build_robot_a_return_route,
    build_robot_a_to_station_route,
    build_robot_b_return_route,
    build_robot_b_to_station_route,
    follow_waypoint_cmd,
    route_clears_point,
)
from integration_v2.zone_config import load_zone_plan


def test_crate_slot_manager_reserve_commit_full_reset() -> None:
    mgr = CrateSlotManager(exchange_threshold=3)
    assert mgr.state == 'EMPTY' and not mgr.is_full

    xs = []
    for k in range(3):
        ok, info = mgr.reserve_next()
        assert ok and info['slot_index'] == k
        xs.append(info['xyz_base'][0])
        ok_c, c_info = mgr.commit()
        assert ok_c and c_info['count'] == k + 1

    # 가까운 열부터 배치되는지 확인
    assert xs == sorted(xs)
    assert mgr.state == 'FULL' and mgr.is_full

    ok_full, full_info = mgr.reserve_next()
    assert not ok_full and full_info['full'] is True

    mgr.reset()
    assert mgr.state == 'EMPTY' and mgr.count == 0


def test_mir250_4bed_zones_config_loads_cleanly() -> None:
    cfg_path = Path(__file__).resolve().parents[1] / 'config' / 'zones_mir250_4bed.yaml'
    plan = load_zone_plan(str(cfg_path))
    assert len(plan.zones) == 12  # 2 aisles x 6 zones
    assert plan.zones[0].aisle_id == 'aisle1'
    assert plan.zones[-1].aisle_id == 'aisle2'
    assert plan.arm.harvest_tool_roll_deg == 0.0


def test_depth_empty_crate_finder_picks_lowest_cell() -> None:
    # Camera mounted at (0.94, 0.0, 0.46) looking straight down (-Z in base frame):
    # cam +X -> base +X, cam +Y -> base -Y, cam +Z -> base -Z
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = np.diag([1.0, -1.0, -1.0])
    T[:3, 3] = [0.94, 0.0, 0.46]

    h, w = 120, 160
    fx = fy = 200.0
    cx, cy = w / 2.0, h / 2.0

    # All cells occupied by berries at z_base = 0.10 m (depth = 0.36 m)
    # EXCEPT cell (2, 1) (x=+0.075, y=0.0) which is empty floor at z_base = 0.06 m (depth = 0.40 m)
    depth = np.full((h, w), 0.36, dtype=np.float32)
    us = np.arange(w, dtype=np.float32)
    vs = np.arange(h, dtype=np.float32)
    uu, vv = np.meshgrid(us, vs)
    x_at_36 = 0.94 + (uu - cx) * 0.36 / fx
    y_at_36 = 0.0 - (vv - cy) * 0.36 / fy
    empty_mask = (x_at_36 >= 0.94 + 0.0375) & (x_at_36 <= 0.94 + 0.1125) & (np.abs(y_at_36) <= 0.0375)
    depth[empty_mask] = 0.40

    decoded = decode_depth_image_m(h, w, '32FC1', depth.tobytes())
    assert decoded is not None and decoded.shape == (h, w)

    res = find_emptiest_crate_slot(
        decoded, fx, fy, cx, cy, T,
        crate_center_xyz=(0.94, 0.0, 0.06),
        rows=3, cols=3, spacing_x_m=0.075, spacing_y_m=0.075,
        release_height_m=0.060, stride=2,
    )
    assert res is not None
    target, diag = res
    assert diag['cell'] == (2, 1)
    assert abs(target[0] - (0.94 + 0.075)) < 1e-6
    assert abs(target[1] - 0.0) < 1e-6
    assert abs(target[2] - 0.12) < 0.01


def test_robot_a_east_bypass_loop_never_collides_with_harvester() -> None:
    harvester = (0.58, 1.92)
    loader_a_start = (1.56, 1.92)
    dock = (-4.80, 2.32, -1.5707963)
    form_a = (1.56, 1.92, 0.0)

    to_st = build_robot_a_to_station_route(harvester, dock)
    assert to_st[0].x > loader_a_start[0]  # 반드시 +X(동쪽)로 먼저 탈출
    assert route_clears_point(loader_a_start, to_st, harvester, min_clearance_m=0.80)
    # Y-스테이션 동측 분기(b_store/b_feed 근방 x=-3.8, y=0.5)도 직각 경로로 회피
    assert route_clears_point(loader_a_start, to_st, (-3.80, 0.50), min_clearance_m=1.20)

    ret = build_robot_a_return_route(harvester, form_a, dock)
    assert route_clears_point((dock[0], dock[1]), ret, harvester, min_clearance_m=0.80)
    assert route_clears_point((dock[0], dock[1]), ret, (-3.80, 0.50), min_clearance_m=1.20)

    # 90도 코너에서는 전진(v=0) 없이 제자리 선회 먼저 수행
    v, w, arrived = follow_waypoint_cmd(5.85, 1.92, 0.0, to_st[1])
    assert not arrived and v == 0.0 and w < 0.0


def test_robot_b_west_direct_route_never_collides_with_harvester() -> None:
    harvester = (0.58, 1.92)
    loader_b_start = (-0.40, 1.92)
    dock = (-4.80, 2.32, -1.5707963)
    form_b = (-0.40, 1.92, 0.0)

    to_st = build_robot_b_to_station_route(harvester, dock)
    assert to_st[0].x < loader_b_start[0]  # 뒤쪽 B는 -X(서쪽)로 직행
    assert route_clears_point(loader_b_start, to_st, harvester, min_clearance_m=0.80)
    assert route_clears_point(loader_b_start, to_st, (-3.80, 0.50), min_clearance_m=1.20)

    ret = build_robot_b_return_route(harvester, form_b, dock)
    assert route_clears_point((dock[0], dock[1]), ret, harvester, min_clearance_m=0.80)
    assert route_clears_point((dock[0], dock[1]), ret, (-3.80, 0.50), min_clearance_m=1.20)


def test_dual_crate_slot_manager_front_back_handoff() -> None:
    dm = DualCrateSlotManager(
        front_center_base_m=(0.94, 0.0, 0.06),
        back_center_base_m=(-0.94, 0.0, 0.06),
        exchange_threshold=2,
    )
    # 1~2번째 딸기는 front(+X) 적재
    for k in range(2):
        ok, res = dm.reserve_next()
        assert ok and res['loader_id'] == 'front' and res['xyz_base'][0] > 0.5
        ok_c, cres = dm.commit()
        assert ok_c and cres['loader_id'] == 'front'
        assert cres['loader_just_filled'] == (k == 1)

    # front가 FULL 되어 백그라운드 교환 출발 -> 3번째 딸기는 무정지로 back(-X) 즉시 전환!
    dm.mark_exchanging('front', True)
    ok3, res3 = dm.reserve_next()
    assert ok3 and res3['loader_id'] == 'back' and res3['xyz_base'][0] < -0.5
    ok3c, cres3 = dm.commit()
    assert ok3c and not cres3['loader_just_filled']

    # 4번째 딸기도 back(-X) 적재 -> back도 FULL
    ok4, res4 = dm.reserve_next()
    assert ok4 and res4['loader_id'] == 'back'
    ok4c, cres4 = dm.commit()
    assert ok4c and cres4['loader_just_filled']
    dm.mark_exchanging('back', True)

    # 양쪽 다 교환 중이면 ALL_LOADERS_BUSY
    ok5, res5 = dm.reserve_next()
    assert not ok5 and res5['full'] and res5['reason'] == 'ALL_LOADERS_BUSY'

    # front 복귀(reset) -> 즉시 front로 재개
    dm.reset('front')
    ok6, res6 = dm.reserve_next()
    assert ok6 and res6['loader_id'] == 'front'


def test_side_aware_route_selection_in_both_aisles() -> None:
    dock = (-4.80, 2.32, -1.5707963)
    # aisle2 (y=-1.92, yaw=180°): front가 서쪽(-X), back이 동쪽(+X)에 위치
    harvester = (2.00, -1.92)
    front_xy = (1.02, -1.92)   # 서쪽 -> -X 직행해야 함
    back_xy = (2.98, -1.92)    # 동쪽 -> +X 동측 우회해야 함

    r_front = build_loader_to_station_route(front_xy, harvester, dock)
    r_back = build_loader_to_station_route(back_xy, harvester, dock)
    assert r_front[0].x < front_xy[0]
    assert r_back[0].x > back_xy[0]
    assert route_clears_point(front_xy, r_front, harvester, min_clearance_m=0.80)
    assert route_clears_point(back_xy, r_back, harvester, min_clearance_m=0.80)

    ret_front = build_loader_return_route(harvester, (1.02, -1.92, 3.14159), dock)
    ret_back = build_loader_return_route(harvester, (2.98, -1.92, 3.14159), dock)
    assert route_clears_point((dock[0], dock[1]), ret_front, harvester, min_clearance_m=0.80)
    assert route_clears_point((dock[0], dock[1]), ret_back, harvester, min_clearance_m=0.80)


def test_live_depth_surface_probe_detects_berry_below_slot() -> None:
    # 카메라가 상자 위 (0.94, 0, 0.46)에서 바닥(z=0.06)과 기존 딸기(z=0.11)를 수직 하향 관측
    h, w = 120, 160
    fx = fy = 200.0
    cx, cy = 80.0, 60.0
    T_base_cam = np.array([
        [0.0, -1.0, 0.0, 0.94],
        [-1.0, 0.0, 0.0, 0.00],
        [0.0, 0.0, -1.0, 0.46],
        [0.0, 0.0, 0.0, 1.00],
    ], dtype=np.float64)
    # 기본 상자 바닥 z=0.06 (깊이 0.40 m), 중앙 슬롯에 이미 놓인 딸기 z=0.11 (깊이 0.35 m)
    depth = np.full((h, w), 0.40, dtype=np.float32)
    depth[50:70, 70:90] = 0.35

    # 빈 옆 슬롯 (y=+0.075): 바닥 z=0.06 측정
    res_empty = measure_slot_surface_z(depth, fx, fy, cx, cy, T_base_cam, (0.94, 0.075), stride=2)
    assert res_empty is not None
    assert abs(res_empty[0] - 0.06) < 0.01

    # 딸기가 있는 중앙 슬롯 (y=0.0): 딸기 상단 z=0.11 감지 -> 손상 방지 정지
    res_berry = measure_slot_surface_z(depth, fx, fy, cx, cy, T_base_cam, (0.94, 0.0), stride=2)
    assert res_berry is not None
    assert abs(res_berry[0] - 0.11) < 0.01


def test_opencv_green_crate_tracks_shifted_and_rotated_crate() -> None:
    import cv2

    # 카트가 정상 위치 (0.94, 0.00) 에서 (1.04, +0.08)로 밀리고 +12° 회전한 상황을 합성
    h, w = 240, 320
    fx = fy = 260.0
    cx, cy = 160.0, 120.0
    cam_pos = np.array([0.98, 0.04, 0.66], dtype=np.float64)
    # 카메라가 수직 하향(-Z)으로 상자를 촬영: cam +X -> base -Y, cam +Y -> base -X, cam +Z -> base -Z
    T_base_cam = np.array([
        [0.0, -1.0, 0.0, cam_pos[0]],
        [-1.0, 0.0, 0.0, cam_pos[1]],
        [0.0, 0.0, -1.0, cam_pos[2]],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=np.float64)

    bgr = np.full((h, w, 3), 235, dtype=np.uint8)  # 밝은 회색 바닥
    depth = np.full((h, w), 0.66, dtype=np.float32)  # 바닥 z=0.00

    true_cx, true_cy, true_z = 1.04, 0.08, 0.06
    true_yaw = np.radians(12.0)
    # 0.52 x 0.33 m 형광 초록 상자 (BGR=(55, 220, 60) -> HSV H≈60, S≈191, V≈220)
    corners_local = np.array([[-0.26, -0.165], [0.26, -0.165], [0.26, 0.165], [-0.26, 0.165]])
    c, s = np.cos(true_yaw), np.sin(true_yaw)
    R2 = np.array([[c, -s], [s, c]])
    corners_base = corners_local @ R2.T + np.array([true_cx, true_cy])
    # base -> cam pixel
    pts_pix = []
    for bx, by in corners_base:
        # cam_x = -(by - cam_y), cam_y = -(bx - cam_x), cam_z = cam_z - true_z
        zc = cam_pos[2] - true_z
        u = int(round(cx + fx * (-(by - cam_pos[1])) / zc))
        v = int(round(cy + fy * (-(bx - cam_pos[0])) / zc))
        pts_pix.append([u, v])
    poly = np.array(pts_pix, dtype=np.int32)
    cv2.fillPoly(bgr, [poly], (55, 220, 60))
    crate_mask = np.zeros((h, w), dtype=np.uint8)
    cv2.fillPoly(crate_mask, [poly], 255)
    depth[crate_mask > 0] = float(cam_pos[2] - true_z)

    # RGB 디코더 왕복 검증
    rgb_bytes = bgr[:, :, ::-1].tobytes()
    decoded = decode_rgb_image_bgr(h, w, w * 3, 'rgb8', rgb_bytes)
    assert decoded is not None and np.array_equal(decoded, bgr)

    det = detect_green_crate_pose_3d(
        bgr=decoded, depth_m=depth, fx=fx, fy=fy, cx=cx, cy=cy,
        T_base_cam=T_base_cam, expected_center_xyz=(0.94, 0.0, 0.06), draw_debug=True,
    )
    assert det is not None
    det_cx, det_cy, det_cz = det['center_xyz']
    assert abs(det_cx - true_cx) < 0.025
    assert abs(det_cy - true_cy) < 0.025
    assert abs(det_cz - true_z) < 0.01
    assert abs(np.degrees(det['yaw_rad']) - 12.0) < 3.5

    # 검출된 실시간 상자 내부에서만 빈 셀 선택되는지 검증
    found = find_emptiest_crate_slot(
        depth_m=depth, fx=fx, fy=fy, cx=cx, cy=cy, T_base_cam=T_base_cam,
        crate_center_xyz=det['center_xyz'], crate_yaw_rad=det['yaw_rad'],
        inner_size_xy=det['inner_size_xy'], stride=2,
    )
    assert found is not None
    target, _diag = found
    # 선택된 목표가 실제 상자 중심(1.04, 0.08) 안쪽에 안전하게 위치
    assert abs(target[0] - true_cx) < 0.18
    assert abs(target[1] - true_cy) < 0.11
