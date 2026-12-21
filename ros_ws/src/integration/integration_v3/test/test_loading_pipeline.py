"""적재 슬롯 관리(CrateSlotManager) 및 MiR250 4베드 설정 단위 테스트."""

from pathlib import Path

import numpy as np

from integration_v3.crate_depth_finder import (
    decode_depth_image_m,
    decode_rgb_image_bgr,
    detect_green_crate_pose_3d,
    find_emptiest_crate_slot,
    measure_slot_surface_z,
)
from integration_v3.crate_slot_logic import CrateSlotManager, DualCrateSlotManager
from integration_v3.loader_route_planner import (
    STATION_LOCK_RELEASE_LABELS,
    STATION_LOCK_WAIT_LABELS,
    apply_loader_traffic_control,
    build_loader_return_route,
    build_loader_to_station_route,
    build_robot_a_return_route,
    build_robot_a_to_station_route,
    build_robot_b_return_route,
    build_robot_b_to_station_route,
    compute_station_loop_points,
    direct_station_segment_from_inbound,
    follow_waypoint_cmd,
    make_station_wait_park_waypoint,
    pick_bypass_aisle_y,
    pick_nearest_free_slot,
    route_clears_point,
    slot_formation_pose,
    station_wait_bay_pose,
)
from integration_v3.zone_config import load_zone_plan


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
    assert len(plan.zones) == 33  # 3 aisles x 11 zones
    assert plan.zones[0].aisle_id == 'aisle1'
    assert plan.zones[-1].aisle_id == 'aisle3'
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
    # Y-스테이션 실제 가지 B(b_feed=(-4.55, 0.50), b_store=(-4.05, -0.37))도 여유 있게 회피
    assert route_clears_point(loader_a_start, to_st, (-4.55, 0.50), min_clearance_m=1.20)
    assert route_clears_point(loader_a_start, to_st, (-4.05, -0.37), min_clearance_m=1.20)

    ret = build_robot_a_return_route(harvester, form_a, dock)
    assert route_clears_point((dock[0], dock[1]), ret, harvester, min_clearance_m=0.80)
    assert route_clears_point((dock[0], dock[1]), ret, (-4.55, 0.50), min_clearance_m=1.20)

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
    assert route_clears_point(loader_b_start, to_st, (-4.55, 0.50), min_clearance_m=1.20)
    assert route_clears_point(loader_b_start, to_st, (-4.05, -0.37), min_clearance_m=1.20)

    ret = build_robot_b_return_route(harvester, form_b, dock)
    assert route_clears_point((dock[0], dock[1]), ret, harvester, min_clearance_m=0.80)
    assert route_clears_point((dock[0], dock[1]), ret, (-4.55, 0.50), min_clearance_m=1.20)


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


def test_dynamic_bypass_aisle_avoids_other_loader() -> None:
    """상대 적재 로봇이 중앙 우회로(y=0.0)를 점유 중이면 비어 있는 남측 통로(y=-1.92)로 우회한다."""
    # 기본: 수확 로봇이 aisle1(+1.92)이면 중앙(0.0) 선택
    assert pick_bypass_aisle_y(1.92) == 0.0
    # 상대 로더가 중앙(0.0)을 쓰고 있으면 남측(-1.92)으로 동적 우회
    assert pick_bypass_aisle_y(1.92, avoid_ys=(0.0,)) == -1.92
    # 수확 로봇이 aisle2(-1.92)이고 상대 로더가 중앙(0.0)에 있으면 북측(+1.92)으로 동적 우회
    assert pick_bypass_aisle_y(-1.92, avoid_ys=(0.0,)) == 1.92

    dock = (-4.80, 2.3155, -1.5707963)
    harvester = (0.58, 1.92)
    route_avoid = build_loader_to_station_route(
        (1.56, 1.92), harvester, dock, other_loader_xy=(2.0, 0.05)
    )
    bypass_wp = next(w for w in route_avoid if w.label == 'east_turn_to_bypass')
    assert abs(bypass_wp.y - (-1.92)) < 1e-6


def test_one_way_station_wait_and_exit_lanes_separated() -> None:
    """피벗/줄기 동측 노란 대기 구역(station_wait)과 북측 탈출 차선(station_exit_lane)이 충분히 분리된다."""
    import math

    dock = (-4.80, 2.3155, -1.5707963)
    pts = compute_station_loop_points(dock)
    wait_xy = pts['station_wait']
    exit_xy = pts['station_exit_lane']
    # 북측 탈출 차선은 북측 온실 벽(y=3.85)에서 0.75 m 이상 여유 확보
    assert exit_xy[1] <= 3.10 + 1e-6
    # 노란 대기 구역은 피벗/줄기 동측 포켓(x≈-3.15, y≈1.27)에 위치하며 탈출 차선과 Y 1.7 m+ 분리
    assert abs(wait_xy[1] - exit_xy[1]) >= 1.70
    assert math.hypot(wait_xy[0] - exit_xy[0], wait_xy[1] - exit_xy[1]) >= 2.00
    # Y-스테이션 피벗(-4.80, 0.93) 및 가지 B와도 충분한 여유
    assert math.hypot(wait_xy[0] - (-4.80), wait_xy[1] - 0.93) >= 1.65


def test_priority_yield_stops_lower_priority_loader_no_deadlock() -> None:
    """교차로에서 TO_STATION(하위)은 RETURNING(상위)에게 양보 정지하고, RETURNING은 그대로 통과한다."""
    ret_pose = (-1.80, 1.92, 0.0)       # 동진(+X) 중인 RETURNING
    to_pose = (-1.35, 0.95, 1.5707963)  # 북진(+Y) 중인 TO_STATION (거리 ~1.07 m, 전방 원뿔 안)

    # TO_STATION은 정지 양보
    td_to = apply_loader_traffic_control(
        'front', 'TO_STATION', 'west_to_wait', to_pose, 0.50, 0.0,
        other_loaders=[('back', 'RETURNING', 'west_enter_aisle', ret_pose)],
        station_dock_owner=None,
    )
    assert td_to.action == 'YIELD_STOP' and td_to.v_cmd == 0.0 and td_to.blocker_id == 'back'

    # RETURNING은 우선권이 높아 감속/정지 없이 통과 (데드락 없음)
    td_ret = apply_loader_traffic_control(
        'back', 'RETURNING', 'west_enter_aisle', ret_pose, 0.50, 0.0,
        other_loaders=[('front', 'TO_STATION', 'west_to_wait', to_pose)],
        station_dock_owner=None,
    )
    assert td_ret.action == 'GO' and td_ret.v_cmd == 0.50


def test_dual_loaders_simultaneous_station_shuttle_zero_collision() -> None:
    """front와 back 2대가 다양한 시차(4s, 28s)로 동시 Y-스테이션 왕복 교환을 수행해도 충돌·데드락 0건."""
    import math

    harvester = (0.58, 1.92, 0.0)
    dock = (-4.80, 2.3155, -1.5707963)
    form_poses = {
        'front': (1.56, 1.92, 0.0),
        'back': (-0.40, 1.92, 0.0),
    }

    for back_delay_s in (4.0, 28.0):
        sim = {
            'front': {
                'pose': [1.56, 1.92, 0.0],
                'mode': 'TO_STATION',
                'route': build_loader_to_station_route((1.56, 1.92), harvester[:2], dock),
                'wp_idx': 0,
                'exch_t': 0.0,
                'done': False,
            },
            'back': {
                'pose': [-0.40, 1.92, 0.0],
                'mode': 'FORMATION',
                'route': [],
                'wp_idx': 0,
                'exch_t': 0.0,
                'done': False,
            },
        }

        dock_owner = None
        dt = 0.05
        min_pair_dist = float('inf')

        for step in range(5000):
            t = step * dt
            if sim['back']['mode'] == 'FORMATION' and t >= back_delay_s:
                sim['back']['mode'] = 'TO_STATION'
                sim['back']['route'] = build_loader_to_station_route(
                    (sim['back']['pose'][0], sim['back']['pose'][1]),
                    harvester[:2], dock,
                    other_loader_xy=(sim['front']['pose'][0], sim['front']['pose'][1]),
                )
                sim['back']['wp_idx'] = 0

            poses_snap = {k: tuple(v['pose']) for k, v in sim.items()}
            d_pair = math.hypot(
                poses_snap['front'][0] - poses_snap['back'][0],
                poses_snap['front'][1] - poses_snap['back'][1],
            )
            if d_pair < min_pair_dist:
                min_pair_dist = d_pair

            def _wp_lbl(s: dict) -> str:
                return s['route'][s['wp_idx']].label if s['route'] and s['wp_idx'] < len(s['route']) else ''

            for lid in ('front', 'back'):
                st = sim[lid]
                if st['done'] or st['mode'] == 'FORMATION':
                    continue
                lx, ly, lyaw = st['pose']
                if st['mode'] == 'EXCHANGING':
                    st['exch_t'] += dt
                    if st['exch_t'] >= 2.0:
                        oid = 'back' if lid == 'front' else 'front'
                        other_xy = (
                            (poses_snap[oid][0], poses_snap[oid][1])
                            if sim[oid]['mode'] in ('TO_STATION', 'RETURNING')
                            else None
                        )
                        st['mode'] = 'RETURNING'
                        st['route'] = build_loader_return_route(
                            harvester[:2], form_poses[lid], dock, other_loader_xy=other_xy
                        )
                        st['wp_idx'] = 0
                    continue

                wp = st['route'][st['wp_idx']]
                busy = dock_owner not in (None, lid)
                if st['mode'] == 'TO_STATION' and wp.label == 'west_to_wait' and not busy:
                    dock_owner = lid
                    st['route'] = list(st['route'][:st['wp_idx']]) + direct_station_segment_from_inbound(dock)
                    wp = st['route'][st['wp_idx']]
                if st['mode'] == 'TO_STATION' and wp.label in STATION_LOCK_WAIT_LABELS and dock_owner not in (None, lid):
                    v_cmd, w_cmd, arrived = 0.0, 0.0, False
                else:
                    if st['mode'] == 'TO_STATION' and wp.label in STATION_LOCK_WAIT_LABELS:
                        dock_owner = lid
                    v_cmd, w_cmd, arrived = follow_waypoint_cmd(lx, ly, lyaw, wp, max_v=0.50, max_w=0.60)

                others = [
                    (oid, sim[oid]['mode'], _wp_lbl(sim[oid]), poses_snap[oid])
                    for oid in ('front', 'back')
                    if oid != lid
                ]
                td = apply_loader_traffic_control(
                    lid, st['mode'], wp.label, (lx, ly, lyaw), v_cmd, w_cmd,
                    others, harvester_pose=harvester, station_dock_owner=dock_owner,
                )
                v_cmd, w_cmd = td.v_cmd, td.w_cmd

                st['pose'][0] += v_cmd * math.cos(lyaw) * dt
                st['pose'][1] += v_cmd * math.sin(lyaw) * dt
                st['pose'][2] = (lyaw + w_cmd * dt + math.pi) % (2.0 * math.pi) - math.pi

                if arrived:
                    if st['mode'] == 'RETURNING' and wp.label in STATION_LOCK_RELEASE_LABELS and dock_owner == lid:
                        dock_owner = None
                    st['wp_idx'] += 1
                    if st['wp_idx'] >= len(st['route']):
                        if st['mode'] == 'TO_STATION':
                            st['mode'] = 'EXCHANGING'
                            st['exch_t'] = 0.0
                        else:
                            st['mode'] = 'FORMATION'
                            st['done'] = True
                            if dock_owner == lid:
                                dock_owner = None

            if sim['front']['done'] and sim['back']['done']:
                break

        assert sim['front']['done'] and sim['back']['done'], f'delay={back_delay_s}s 데드락 발생: {sim}'
        assert min_pair_dist >= 0.85, f'delay={back_delay_s}s 근접/충돌 발생: min_dist={min_pair_dist:.3f}m'


def test_dynamic_slot_assignment_picks_nearest_west_slot_in_both_aisles() -> None:
    """양쪽 슬롯이 모두 비어 있을 때 Y-스테이션 직행 가능한 서쪽 슬롯을 우선 배정한다."""
    import math

    dock = (-4.80, 2.3155, -1.5707963)

    # aisle1 (heading 0°): back이 서쪽(x=-0.40), front가 동쪽(x=+1.56) -> front가 출발했더라도 back 우선!
    harv_a1 = (0.58, 1.92, 0.0)
    assert pick_nearest_free_slot(harv_a1, {'front': None, 'back': None}, dock, preferred_slot='front') == 'back'
    # back이 점유 중이면 비어 있는 front 배정
    assert pick_nearest_free_slot(harv_a1, {'front': None, 'back': 'back'}, dock, preferred_slot='front') == 'front'

    # aisle2 (heading 180°): front가 서쪽(x=1.02), back이 동쪽(x=2.98) -> front 우선!
    harv_a2 = (2.00, -1.92, math.pi)
    assert pick_nearest_free_slot(harv_a2, {'front': None, 'back': None}, dock, preferred_slot='back') == 'front'
    fx, fy, _ = slot_formation_pose(harv_a2, 'front')
    assert fx < harv_a2[0] and abs(fy - (-1.92)) < 1e-6


def test_t_intersection_pre_stop_line_and_narrow_emergency_cone() -> None:
    """서측 T자 교차로에서 TO_STATION은 남측 사전 정지선에서 미리 양보하고, RETURNING은 옆구리 로봇에 막히지 않고 통과한다."""
    # 1) RETURNING이 station_exit_lane -> aisle1 진입 중일 때, 남측(y=0.60) 북진 TO_STATION은 사전 정지선 대기
    ret_pose = (-2.30, 1.95, 0.0)
    to_south = (-1.55, 0.60, 1.5707963)
    td_pre = apply_loader_traffic_control(
        'front', 'TO_STATION', 'west_to_wait', to_south, 0.50, 0.0,
        other_loaders=[('back', 'RETURNING', 'west_enter_aisle', ret_pose)],
    )
    assert td_pre.action == 'YIELD_STOP' and td_pre.v_cmd == 0.0

    # 2) 만약 TO_STATION이 옆쪽(약 50° 사선, 거리 0.88 m)에 서 있더라도, RETURNING의 정면 ±35° 범퍼가 비어 있으면 통과
    ret_east = (-2.10, 1.92, 0.0)
    to_side = (-1.55, 1.24, 1.5707963)  # dx=+0.55, dy=-0.68 -> bearing=-51°, dist=0.87 m
    td_ret = apply_loader_traffic_control(
        'back', 'RETURNING', 'west_enter_aisle', ret_east, 0.50, 0.0,
        other_loaders=[('front', 'TO_STATION', 'west_to_wait', to_side)],
    )
    assert td_ret.action == 'GO' and td_ret.v_cmd == 0.50


def test_loader_a_passes_z1_parked_loader_b_without_waiting() -> None:
    """z1(hx=0.58)에서 B가 후방 편대(-0.40, 1.92)에 주차돼 있어도 A가 서측 상행 차선으로 멈추지 않고 통과한다."""
    import math
    b_parked = (-0.40, 1.92, 0.0)
    harv = (0.58, 1.92, 0.0)
    for ay in (1.00, 1.40, 1.75, 1.92, 2.20):
        td = apply_loader_traffic_control(
            'front', 'TO_STATION', 'west_to_wait', (-1.55, ay, math.pi / 2.0), 0.50, 0.0,
            other_loaders=[('back', 'FORMATION', '', b_parked)],
            harvester_pose=harv,
        )
        assert td.action == 'GO' and td.v_cmd == 0.50, f'A stalled at y={ay}: {td}'


def test_yellow_wait_bay_parking_and_departure_on_station_release() -> None:
    """앞 로봇이 Y-스테이션 교체 중이면 뒤 로봇은 노란 대기 구역에 정위치 주차하고, 락 해제 직후 출발한다."""
    import math

    harvester = (0.58, 1.92, 0.0)
    dock = (-4.80, 2.3155, -1.5707963)
    wx, wy, wyaw = station_wait_bay_pose(dock)
    pts = compute_station_loop_points(dock)
    assert abs(wx - pts['station_wait'][0]) < 1e-6
    assert abs(wy - pts['station_wait'][1]) < 1e-6
    # 출발 방향(북측 회전점, +Y)을 정면으로 바라보는 주차 방향 (+90°)
    assert abs(wyaw - math.pi / 2.0) < 0.05

    # back이 교환 중(front가 노란 대기 구역으로 접근) 시나리오 시뮬레이션
    sim = {
        'back': {
            'pose': [-4.80, 2.3155, -1.5707963],
            'mode': 'EXCHANGING',
            'route': [],
            'wp_idx': 0,
            'exch_t': 0.0,
            'waiting': False,
            'done': False,
        },
        'front': {
            'pose': [-2.55, 0.20, math.pi / 2.0],
            'mode': 'TO_STATION',
            'route': build_loader_to_station_route((1.56, 1.92), harvester[:2], dock)[3:],
            'wp_idx': 0,
            'exch_t': 0.0,
            'waiting': False,
            'done': False,
        },
    }
    form_poses = {'front': (1.56, 1.92, 0.0), 'back': (-0.40, 1.92, 0.0)}
    dock_owner = 'back'
    parked_in_yellow = False
    parked_err_xy = float('inf')
    parked_err_yaw = float('inf')
    min_pair_dist = float('inf')
    dt = 0.05

    for _ in range(3000):
        poses_snap = {k: tuple(v['pose']) for k, v in sim.items()}
        d_pair = math.hypot(
            poses_snap['front'][0] - poses_snap['back'][0],
            poses_snap['front'][1] - poses_snap['back'][1],
        )
        min_pair_dist = min(min_pair_dist, d_pair)

        def _wp_lbl(s: dict) -> str:
            return s['route'][s['wp_idx']].label if s['route'] and s['wp_idx'] < len(s['route']) else ''

        for lid in ('back', 'front'):
            st = sim[lid]
            if st['done'] or st['mode'] == 'FORMATION':
                continue
            lx, ly, lyaw = st['pose']
            if st['mode'] == 'EXCHANGING':
                st['exch_t'] += dt
                if st['exch_t'] >= 8.0:
                    st['mode'] = 'RETURNING'
                    st['route'] = build_loader_return_route(harvester[:2], form_poses[lid], dock)
                    st['wp_idx'] = 0
                continue

            wp = st['route'][st['wp_idx']]
            station_busy = dock_owner not in (None, lid)
            if st['mode'] == 'TO_STATION' and wp.label == 'station_wait' and station_busy:
                park_wp = make_station_wait_park_waypoint(wp)
                v_cmd, w_cmd, parked_ok = follow_waypoint_cmd(lx, ly, lyaw, park_wp, max_v=0.28, max_w=0.55)
                arrived = False
                if parked_ok:
                    v_cmd, w_cmd = 0.0, 0.0
                    st['waiting'] = True
                    parked_in_yellow = True
                    parked_err_xy = min(parked_err_xy, math.hypot(lx - wx, ly - wy))
                    ey = abs((wyaw - lyaw + math.pi) % (2.0 * math.pi) - math.pi)
                    parked_err_yaw = min(parked_err_yaw, ey)
            elif st['mode'] == 'TO_STATION' and wp.label == 'station_wait' and st['waiting']:
                dock_owner = lid
                st['waiting'] = False
                v_cmd, w_cmd, arrived = 0.0, 0.0, True
            else:
                if st['mode'] == 'TO_STATION' and wp.label in STATION_LOCK_WAIT_LABELS:
                    dock_owner = lid
                v_cmd, w_cmd, arrived = follow_waypoint_cmd(lx, ly, lyaw, wp, max_v=0.50, max_w=0.60)

            others = [
                (oid, sim[oid]['mode'], _wp_lbl(sim[oid]), poses_snap[oid])
                for oid in ('back', 'front')
                if oid != lid
            ]
            td = apply_loader_traffic_control(
                lid, st['mode'], wp.label, (lx, ly, lyaw), v_cmd, w_cmd,
                others, harvester_pose=harvester, station_dock_owner=dock_owner,
            )
            st['pose'][0] += td.v_cmd * math.cos(lyaw) * dt
            st['pose'][1] += td.v_cmd * math.sin(lyaw) * dt
            st['pose'][2] = (lyaw + td.w_cmd * dt + math.pi) % (2.0 * math.pi) - math.pi

            if arrived:
                if st['mode'] == 'RETURNING' and wp.label in STATION_LOCK_RELEASE_LABELS and dock_owner == lid:
                    dock_owner = None
                st['wp_idx'] += 1
                if st['wp_idx'] >= len(st['route']):
                    if st['mode'] == 'TO_STATION':
                        st['mode'] = 'EXCHANGING'
                        st['exch_t'] = 0.0
                    else:
                        st['mode'] = 'FORMATION'
                        st['done'] = True
                        if dock_owner == lid:
                            dock_owner = None

        if sim['front']['done'] and sim['back']['done']:
            break

    assert parked_in_yellow, 'front가 노란 대기 구역에 주차하지 않음'
    assert parked_err_xy <= 0.045, f'주차 위치 오차 초과: {parked_err_xy:.3f}m'
    assert parked_err_yaw <= 0.06, f'주차 각도 오차 초과: {math.degrees(parked_err_yaw):.2f}°'
    assert sim['front']['done'] and sim['back']['done'], f'교대 완료 실패: {sim}'
    assert min_pair_dist >= 0.90, f'이격 부족: {min_pair_dist:.3f}m'

    # Y-스테이션이 비어 있을 때는 노란 대기 구역을 거치지 않고 west_to_north로 직행하는지 검증
    r_free = build_loader_to_station_route((-0.40, 1.92), harvester[:2], dock)
    idx_wait = next(k for k, w in enumerate(r_free) if w.label == 'west_to_wait')
    r_direct = list(r_free[:idx_wait]) + direct_station_segment_from_inbound(dock)
    labels = [w.label for w in r_direct]
    assert 'station_wait' not in labels and 'west_to_north' in labels




