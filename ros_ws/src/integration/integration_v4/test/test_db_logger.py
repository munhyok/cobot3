"""integration_v4 db_logger_node 페이로드 <-> backend Pydantic DTO 정합성 단위 테스트."""

from __future__ import annotations

from pathlib import Path
import sys

from integration_v4.db_logger_node import (
    build_arm_log_payload,
    build_crate_create_payload,
    build_exchange_result_payload,
    build_harvest_payloads,
    build_nav_log_payload,
    build_perception_bundle_payload,
    build_robot_status_payload,
    build_session_payload,
    build_world_reference_payload,
    build_zone_event_payload,
    encode_multipart_form,
)

REPO_ROOT = Path(__file__).resolve().parents[5]
BACKEND_DIR = REPO_ROOT / 'backend'


def _import_backend_schemas():
    if str(BACKEND_DIR) not in sys.path:
        sys.path.insert(0, str(BACKEND_DIR))
    from app.schema.harvest import (
        CrateCreate,
        CutDoneEventRequest,
        ExchangeResultEventRequest,
        HarvestLogCreate,
        PlaceResultEventRequest,
        RobotStatusUpsert,
    )
    from app.schema.navigation import ArmLogCreate, NavLogCreate, SimSessionCreate, ZoneEventCreate
    from app.schema.perception import (
        DetectionCreate,
        PerceptionBundleCreate,
        WorldReferenceCreate,
    )

    return {
        'SimSessionCreate': SimSessionCreate,
        'ArmLogCreate': ArmLogCreate,
        'NavLogCreate': NavLogCreate,
        'ZoneEventCreate': ZoneEventCreate,
        'CrateCreate': CrateCreate,
        'HarvestLogCreate': HarvestLogCreate,
        'CutDoneEventRequest': CutDoneEventRequest,
        'PlaceResultEventRequest': PlaceResultEventRequest,
        'RobotStatusUpsert': RobotStatusUpsert,
        'ExchangeResultEventRequest': ExchangeResultEventRequest,
        'DetectionCreate': DetectionCreate,
        'WorldReferenceCreate': WorldReferenceCreate,
        'PerceptionBundleCreate': PerceptionBundleCreate,
    }


def test_session_nav_zone_crate_payloads_match_backend_schemas() -> None:
    s = _import_backend_schemas()
    sid = 'v4_20261216_104000_abcdef'

    sess = s['SimSessionCreate'](**build_session_payload(sid, 'final_test_v3.usd'))
    assert sess.session_id == sid and sess.status == 'RUNNING'

    nav = s['NavLogCreate'](**build_nav_log_payload(sid, 0.58, 1.92, 0.0, 0.25, 'MOVING'))
    assert nav.robot_x == 0.58 and nav.nav_state_code == 'MOVING' and nav.robot_id == 'harvester'

    nav_l = s['NavLogCreate'](
        **build_nav_log_payload(sid, -3.15, 1.27, 1.57, 0.0, 'LOADER_WAIT_STATION', robot_id='loader_back')
    )
    assert nav_l.robot_id == 'loader_back' and nav_l.nav_state_code == 'LOADER_WAIT_STATION'

    arm_doc = build_arm_log_payload(
        sid,
        ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6', 'finger_joint'],
        [1.36, -0.44, 1.66, 0.0, 0.87, 1.57, 0.55],
        zone_id='aisle1_z1',
    )
    assert arm_doc is not None
    arm = s['ArmLogCreate'](**arm_doc)
    assert len(arm.joint_positions) == 6 and arm.gripper_rad == 0.55 and arm.zone_id == 'aisle1_z1'

    ze = s['ZoneEventCreate'](**build_zone_event_payload(sid, 'aisle1_z1', 1000, 2000))
    assert ze.zone_id == 'aisle1_z1' and ze.exit_time == 2000

    cr = s['CrateCreate'](**build_crate_create_payload('empty_0', 'loader_front', capacity=9, session_id=sid))
    assert cr.capacity == 9 and cr.robot_id == 'loader_front' and cr.session_id == sid

    # 7단계 best.pt 실수 숙성도 점수(0.95) 호환 검증
    det = s['DetectionCreate'](
        detection_id='det_1',
        capture_id='cap_1',
        confidence=0.91,
        ripeness=0.95,
        **{'class': 'c90'},
    )
    assert det.ripeness == 0.95


def test_harvest_success_and_drop_payloads_match_backend_schemas() -> None:
    s = _import_backend_schemas()
    sid = 'v4_20261216_104000_abcdef'
    active_crates = {'front': 'crate_f0', 'back': 'crate_b0'}
    slot_to_robot = {'front': 'loader_front', 'back': 'loader_back'}

    # 1) 정상 수확 + 적재 성공
    ev_ok = {
        'event': 'HARVEST_CYCLE',
        'zone_id': 'aisle1_z1',
        'order': 1,
        'berry_id': 'berry_0',
        'ripeness': 0.95,
        'confidence': 0.93,
        'stem_pose_base': {'x': 0.12, 'y': 0.44, 'z': 0.31, 'yaw_deg': 0.0},
        'cut_success': True,
        'place_success': True,
        'in_transit_dropped': False,
        'success': True,
        'fail_reason': None,
        'cycle_time_sec': 7.42,
        'loader_slot': 'front',
        'slot_index': 0,
        'bed_wall_y_m': 0.48,
        'stamp_ns': 1700000000000,
    }
    _bid, hlog, cut_req, place_req, seq = build_harvest_payloads(
        session_id=sid,
        ev=ev_ok,
        source_seq_start=10,
        active_crates=active_crates,
        slot_to_robot=slot_to_robot,
        approach_mode='wedge',
    )
    assert seq == 12
    hl = s['HarvestLogCreate'](**hlog)
    assert hl.approach_mode == 'wedge' and hl.loader_slot == 'front' and hl.bed_wall_y_m == 0.48
    assert hl.zone_id == 'aisle1_z1' and hl.ripeness == 0.95 and hl.confidence == 0.93
    cd = s['CutDoneEventRequest'](**cut_req)
    assert cd.cut_success is True
    assert cd.event.source_id == f'integration_v4.harvest_coordinator:{sid}'
    assert place_req is not None
    pr = s['PlaceResultEventRequest'](**place_req)
    assert pr.success is True and pr.inside_crate is True and pr.slot_state.value == 'OCCUPIED'
    assert pr.event.source_id == f'integration_v4.place_controller:{sid}'

    # 2) 이송 중 탈락 -> DAMAGED / DROP / PLACE 자동 태깅
    ev_drop = dict(ev_ok, order=2, place_success=False, in_transit_dropped=True, success=False, fail_reason='DROPPED_IN_TRANSIT')
    _bid2, hlog2, _cut2, place_req2, _seq2 = build_harvest_payloads(
        session_id=sid,
        ev=ev_drop,
        source_seq_start=seq,
        active_crates=active_crates,
        slot_to_robot=slot_to_robot,
    )
    hl2 = s['HarvestLogCreate'](**hlog2)
    assert hl2.in_transit_dropped is True and hl2.damage_type.value == 'DROP'
    pr2 = s['PlaceResultEventRequest'](**place_req2)
    assert pr2.success is False and pr2.damage_type.value == 'DROP' and pr2.slot_state.value == 'FREE'


def test_dynamic_slot_swap_exchange_and_robot_status_match_backend_schemas() -> None:
    s = _import_backend_schemas()
    sid = 'v4_20261216_104000_abcdef'

    # 노란 대기 구역(WAIT_STATION) 상태 스냅샷
    rid, r_payload = build_robot_status_payload(
        {
            'robot_id': 'loader_back',
            'assigned_slot': None,
            'formation_position': None,
            'state': 'WAIT_STATION',
            'pose': {'x': -3.15, 'y': 1.27, 'yaw': 1.57},
            'stopped': True,
            'active_crate_id': 'full_1',
        },
        state_version=1700000001,
        session_id=sid,
    )
    assert rid == 'loader_back'
    rs = s['RobotStatusUpsert'](**r_payload)
    assert rs.state.value == 'WAIT_STATION' and rs.session_id == sid

    # 동적 슬롯 재배정: front 출발(+1 동측 우회) -> back 복귀(REAR) 조합이 에러 없이 통과해야 함
    ex_payload = build_exchange_result_payload(
        session_id=sid,
        ev={
            'robot_id': 'loader_front',
            'departed_slot': 'front',
            'assigned_slot': 'back',
            'formation_position': 'REAR',
            'exit_direction': 1,
            'crate_id': 'full_0',
            'new_crate_id': 'empty_0',
            'station_id': 'y_station_01',
            'success': True,
            'status': 'SUCCESS',
            'duration_sec': 24.5,
            'travel_distance_m': 12.0,
            'docking_error_x_m': 0.002,
            'docking_error_y_m': -0.001,
            'docking_error_yaw_rad': 0.004,
            'final_transfer_phase': 'EMPTY_LOCKED',
            'stamp_ns': 1700000005000,
        },
        source_seq=20,
    )
    ex = s['ExchangeResultEventRequest'](**ex_payload)
    assert ex.departed_slot == 'front' and ex.assigned_slot == 'back' and ex.exit_direction == 1
    assert ex.event.source_id == f'integration_v4.y_station_sim:{sid}'


def test_phase2_world_reference_perception_bundle_and_multipart_upload() -> None:
    s = _import_backend_schemas()
    sid = 'v4_20261216_104500_abcdef'

    wr_payload = build_world_reference_payload(
        sid,
        {
            'zone_id': 'aisle1_z1',
            'world_pose': {'x': 0.58, 'y': 1.92, 'z': 0.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0, 'qw': 1.0},
            'stamp_ns': 1700000100000,
        },
    )
    wr = s['WorldReferenceCreate'](**wr_payload)
    assert wr.zone_id == 'aisle1_z1' and wr.T_world_base['translation'] == [0.58, 1.92, 0.0]

    fake_oid = '507f1f77bcf86cd799439011'
    bundle_payload = build_perception_bundle_payload(
        session_id=sid,
        ev={
            'zone_id': 'aisle1_z1',
            'joint_state': [1.36, -0.44, 1.66, 0.0, 0.87, 1.57],
            'detections': [
                {'berry_id': 'berry_0', 'xyz_base': [0.12, 0.44, 0.31], 'confidence': 0.93, 'ripeness': 0.95},
                {'berry_id': 'berry_1', 'xyz_base': [0.18, 0.47, 0.29], 'confidence': 0.82, 'ripeness': 0.75},
            ],
            'stamp_ns': 1700000100500,
        },
        capture_seq=3,
        image_file_id=fake_oid,
    )
    bundle = s['PerceptionBundleCreate'](**bundle_payload)
    assert bundle.capture.image_file_id == fake_oid
    assert len(bundle.detections) == 2 and bundle.detections[0].ripeness == 0.95
    assert len(bundle.strawberries) == 2 and len(bundle.stem_targets) == 2
    assert bundle.strawberries[0].detection_id == bundle.detections[0].detection_id
    assert bundle.strawberries[0].capture_id == bundle.capture.capture_id

    h_bid, _hlog, _cut, _place, _seq = build_harvest_payloads(
        session_id=sid,
        ev={'zone_id': 'aisle1_z1', 'order': 1, 'berry_id': 'berry_0', 'cut_success': True, 'success': True},
        source_seq_start=1,
        active_crates={},
        slot_to_robot={},
    )
    assert h_bid == bundle.strawberries[0].berry_id

    body, ctype = encode_multipart_form(
        {'kind': 'RGB', 'session_id': sid, 'capture_id': bundle.capture.capture_id, 'berry_id': None},
        'file',
        'cap.png',
        b'\x89PNG\r\n\x1a\nfakedata',
        'image/png',
    )
    assert ctype.startswith('multipart/form-data; boundary=')
    assert b'name="kind"\r\n\r\nRGB' in body
    assert b'filename="cap.png"' in body
    assert b'\x89PNG\r\n\x1a\nfakedata' in body


# ---------------------------------------------------------------------------
# v4: 사진을 /tmp 파일이 아니라 토픽으로 받아 stamp 로 이벤트와 짝을 맞춘다
# ---------------------------------------------------------------------------
def test_stamped_image_cache_matches_by_stamp_and_drops_oldest():
    from integration_v4.db_logger_node import StampedImageCache

    cache = StampedImageCache(max_items=2)
    cache.put(10, (b'a', 1, 1, 'bgr8'))
    cache.put(20, (b'b', 1, 1, 'bgr8'))
    assert cache.wait(20, 0.0)[0] == b'b'
    assert cache.wait(999, 0.0) is None       # 다른 stamp 의 사진을 대신 주지 않는다
    assert cache.wait(None, 0.0) is None      # 이벤트에 stamp 가 없으면 사진 없이 기록한다
    cache.put(30, (b'c', 1, 1, 'bgr8'))
    assert cache.wait(10, 0.0) is None        # 가장 오래된 것부터 버린다
    assert cache.wait(30, 0.0)[0] == b'c'


def test_stamped_image_cache_waits_for_late_image():
    """이벤트가 사진보다 먼저 와도, 기다리는 동안 사진이 오면 그 사진을 쓴다."""
    import threading

    from integration_v4.db_logger_node import StampedImageCache

    cache = StampedImageCache()
    threading.Timer(0.1, cache.put, args=(42, (b'late', 1, 1, 'bgr8'))).start()
    got = cache.wait(42, 2.0)
    assert got is not None and got[0] == b'late'
    assert cache.wait(43, 0.05) is None       # 끝내 오지 않으면 None


def test_encode_raw_image_to_png_keeps_colors():
    import cv2
    import numpy as np

    from integration_v4.db_logger_node import encode_raw_image_to_png, stamp_ns_or_none

    rgb = np.zeros((2, 3, 3), dtype=np.uint8)
    rgb[:, :, 0] = 200                                    # 빨강 (rgb8)
    png = encode_raw_image_to_png(rgb.tobytes(), 3, 2, 'rgb8')
    assert png[:8] == b'\x89PNG\r\n\x1a\n'
    bgr = cv2.imdecode(np.frombuffer(png, dtype=np.uint8), cv2.IMREAD_COLOR)
    assert bgr.shape == (2, 3, 3) and int(bgr[0, 0, 2]) == 200 and int(bgr[0, 0, 0]) == 0
    assert encode_raw_image_to_png(b'short', 3, 2, 'rgb8') is None
    assert stamp_ns_or_none('12') == 12 and stamp_ns_or_none(None) is None and stamp_ns_or_none('x') is None
