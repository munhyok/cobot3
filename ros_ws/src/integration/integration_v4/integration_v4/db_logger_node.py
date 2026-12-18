"""integration_v4 비동기 MongoDB(FastAPI DB Gateway) 연동 로거 노드.

제어 루프(수확·적재·주행·시뮬)에 0 ms 지연만 주도록 경량 ROS 2 토픽만 구독하고,
백그라운드 큐 스레드에서 `backend` FastAPI(`/api/v1/*`)로 비동기 전송한다.
백엔드/MongoDB가 꺼져 있어도 시뮬레이션과 수확은 영향 없이 정상 동작한다.

1단계 연동 컬렉션 (10+1개):
  - sim_sessions, zone_events, nav_logs
  - robots, crates, crate_slots
  - harvest_logs, harvest_results, exchange_missions, processed_events, error_logs
"""

from __future__ import annotations

import hashlib
import json
import math
import queue
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple
import urllib.error
import urllib.request
import uuid

try:
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image as RosImage, JointState
    from std_msgs.msg import String
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


# ---------------------------------------------------------------------------
# 순수 Python 페이로드 빌더 (단위 테스트에서 backend Pydantic DTO와 직접 검증 가능)
# ---------------------------------------------------------------------------
def compute_payload_hash(payload: Dict[str, Any]) -> str:
    """정규화된 JSON의 SHA-256 해시(64자 hex)를 계산한다."""
    raw = json.dumps(payload, sort_keys=True, separators=(',', ':'), ensure_ascii=False).encode('utf-8')
    return hashlib.sha256(raw).hexdigest()


def build_event_envelope(
    *,
    session_id: str,
    event_type: str,
    source_id: str,
    source_seq: int,
    payload: Dict[str, Any],
    stamp_ns: Optional[int] = None,
    task_id: Optional[str] = None,
    mission_id: Optional[str] = None,
    simulated_time: bool = True,
) -> Dict[str, Any]:
    """backend `EventEnvelope` 규격 도큐먼트를 생성한다."""
    ev_id = f'{event_type.lower()}_{source_seq}_{uuid.uuid4().hex[:10]}'[:64]
    return {
        'event_id': ev_id,
        'schema_version': 1,
        'event_type': str(event_type)[:64],
        'session_id': str(session_id)[:64],
        'source_id': str(source_id)[:128],
        'source_seq': int(source_seq),
        'event_stamp_ns': int(stamp_ns if stamp_ns is not None else time.time_ns()),
        'simulated_time': bool(simulated_time),
        'task_id': str(task_id)[:64] if task_id else None,
        'mission_id': str(mission_id)[:64] if mission_id else None,
        'payload_hash': compute_payload_hash(payload),
        'payload': payload,
    }


def build_session_payload(session_id: str, world_file: str) -> Dict[str, Any]:
    return {
        'session_id': str(session_id)[:64],
        'world_file': str(world_file),
        'start_time': time.time_ns(),
        'status': 'RUNNING',
    }


def build_nav_log_payload(
    session_id: str,
    x: float,
    y: float,
    yaw: float,
    linear_vel: float,
    nav_state_code: str,
    timestamp_ns: Optional[int] = None,
    robot_id: str = 'harvester',
) -> Dict[str, Any]:
    return {
        'session_id': str(session_id)[:64],
        'robot_id': str(robot_id)[:64] if robot_id else None,
        'timestamp': int(timestamp_ns if timestamp_ns is not None else time.time_ns()),
        'robot_x': round(float(x), 4),
        'robot_y': round(float(y), 4),
        'yaw': round(float(yaw), 4),
        'linear_vel': round(float(linear_vel), 4),
        'cte_m': None,
        'nav_state_code': str(nav_state_code),
    }


def build_arm_log_payload(
    session_id: str,
    names: List[str],
    positions: List[float],
    velocities: Optional[List[float]] = None,
    zone_id: Optional[str] = None,
    timestamp_ns: Optional[int] = None,
    robot_id: str = 'm0609',
) -> Optional[Dict[str, Any]]:
    """`/joint_states`에서 M0609 6축 관절각 + 그리퍼(finger_joint) `ArmLogCreate` 페이로드 생성."""
    name_to_idx = {str(n): i for i, n in enumerate(names)}
    arm_names = ['joint_1', 'joint_2', 'joint_3', 'joint_4', 'joint_5', 'joint_6']
    if all(n in name_to_idx for n in arm_names):
        idxs = [name_to_idx[n] for n in arm_names]
        jpos = [round(float(positions[i]), 5) for i in idxs]
        jvel = (
            [round(float(velocities[i]), 5) for i in idxs]
            if velocities is not None and len(velocities) > max(idxs)
            else None
        )
        out_names = arm_names
    elif len(positions) >= 6:
        jpos = [round(float(v), 5) for v in positions[:6]]
        jvel = [round(float(v), 5) for v in velocities[:6]] if velocities is not None and len(velocities) >= 6 else None
        out_names = [str(n) for n in names[:6]] if len(names) >= 6 else arm_names
    else:
        return None
    grip_rad = None
    if 'finger_joint' in name_to_idx and name_to_idx['finger_joint'] < len(positions):
        grip_rad = round(float(positions[name_to_idx['finger_joint']]), 5)
    return {
        'session_id': str(session_id)[:64],
        'robot_id': str(robot_id)[:64],
        'timestamp': int(timestamp_ns if timestamp_ns is not None else time.time_ns()),
        'joint_names': out_names,
        'joint_positions': jpos,
        'joint_velocities': jvel,
        'gripper_rad': grip_rad,
        'zone_id': str(zone_id)[:64] if zone_id else None,
    }


def build_zone_event_payload(
    session_id: str,
    zone_id: str,
    enter_time_ns: int,
    exit_time_ns: Optional[int] = None,
) -> Dict[str, Any]:
    return {
        'session_id': str(session_id)[:64],
        'zone_id': str(zone_id)[:64],
        'enter_time': int(enter_time_ns),
        'exit_time': int(exit_time_ns) if exit_time_ns is not None else None,
    }


def build_crate_create_payload(
    crate_id: str,
    robot_id: Optional[str],
    capacity: int = 9,
    status: str = 'EMPTY',
    session_id: Optional[str] = None,
) -> Dict[str, Any]:
    return {
        'crate_id': str(crate_id)[:64],
        'session_id': str(session_id)[:64] if session_id else None,
        'robot_id': str(robot_id) if robot_id else None,
        'status': status,
        'capacity': int(max(1, capacity)),
        'is_locked': bool(robot_id is not None),
        'state_version': 0,
    }


def format_berry_id(session_id: str, zone_id: str, raw_berry: str) -> str:
    """perception(`strawberry`)과 harvest(`harvest_logs`, `crate_slot_items`)가 동일하게 쓰는 berry_id 생성."""
    return f'{str(session_id)[-10:]}_{str(zone_id)[:16]}_{str(raw_berry)}'[:64]


def build_harvest_payloads(
    *,
    session_id: str,
    ev: Dict[str, Any],
    source_seq_start: int,
    active_crates: Dict[str, str],
    slot_to_robot: Dict[str, str],
    approach_mode: str = 'wedge',
) -> Tuple[str, Dict[str, Any], Dict[str, Any], Optional[Dict[str, Any]], int]:
    """`/db/harvest_event` 1건에서 `harvest_logs`, `cut-done`, `place-result` 페이로드를 생성한다."""
    zone_id = str(ev.get('zone_id') or 'zone')
    order = int(ev.get('order', 0))
    raw_berry = str(ev.get('berry_id') or f'b{order}')
    berry_id = format_berry_id(session_id, zone_id, raw_berry)
    stamp_ns = int(ev.get('stamp_ns') or time.time_ns())
    cut_ok = bool(ev.get('cut_success', False))
    place_ok = ev.get('place_success')
    dropped = bool(ev.get('in_transit_dropped', False))
    overall_ok = bool(ev.get('success', False))
    loader_slot = ev.get('loader_slot') if ev.get('loader_slot') in ('front', 'back') else None
    slot_index = ev.get('slot_index')
    cycle_sec = max(0.0, float(ev.get('cycle_time_sec', 0.0)))

    if overall_ok:
        quality = 'OK'
        dmg_type = 'NONE'
        dmg_src = None
        dmg_by = 'SENSOR'
    elif dropped:
        quality = 'DAMAGED'
        dmg_type = 'DROP'
        dmg_src = 'PLACE'
        dmg_by = 'SENSOR'
    else:
        quality = 'UNKNOWN'
        dmg_type = None
        dmg_src = 'CUT' if not cut_ok else 'PLACE'
        dmg_by = None

    harvest_log = {
        'session_id': str(session_id)[:64],
        'berry_id': berry_id,
        'zone_id': zone_id[:64],
        'ripeness': float(ev['ripeness']) if ev.get('ripeness') is not None else None,
        'confidence': float(ev['confidence']) if ev.get('confidence') is not None else None,
        'bbox': [float(v) for v in ev['bbox']] if isinstance(ev.get('bbox'), list) and len(ev['bbox']) == 4 else None,
        'stem_pose_cam': None,
        'stem_pose_base': ev.get('stem_pose_base'),
        'planned_joints': None,
        'bbox_offset_px': None,
        'reapproach_count': int(ev.get('reapproach_count', 0)) if ev.get('reapproach_count') is not None else 0,
        'shake_retry_count': int(ev.get('shake_retry_count', 0)) if ev.get('shake_retry_count') is not None else 0,
        'recompute_count': 0,
        'status': 'SUCCESS' if overall_ok else 'FAIL',
        'fail_reason': ev.get('fail_reason'),
        'cycle_time_sec': cycle_sec,
        'cut_success': cut_ok,
        'place_success': place_ok if isinstance(place_ok, bool) else None,
        'quality_status': quality,
        'damage_type': dmg_type,
        'damage_source': dmg_src,
        'grip_force_n': None,
        'grip_force_valid': False,
        'damage_label_by': dmg_by,
        'approach_mode': approach_mode if approach_mode in ('wedge', 'bottom_up', 'straight') else None,
        'cut_retry_count': int(ev.get('cut_retry_count', 0)) if ev.get('cut_retry_count') is not None else 0,
        'in_transit_dropped': dropped,
        'loader_slot': loader_slot,
        'place_surface_z_m': ev.get('place_surface_z_m'),
        'bed_wall_y_m': ev.get('bed_wall_y_m'),
    }

    seq = source_seq_start
    cut_body = {'berry_id': berry_id, 'cut_success': cut_ok}
    cut_done_req = {
        'event': build_event_envelope(
            session_id=session_id,
            event_type='CUT_DONE',
            source_id=f'integration_v4.harvest_coordinator:{session_id}'[:128],
            source_seq=seq,
            payload=cut_body,
            stamp_ns=stamp_ns,
        ),
        'berry_id': berry_id,
        'cut_success': cut_ok,
    }
    seq += 1

    place_req: Optional[Dict[str, Any]] = None
    if place_ok is not None or dropped:
        task_id = f'place_{berry_id}'[:64]
        crate_id = active_crates.get(loader_slot or 'front') if loader_slot else None
        robot_id = slot_to_robot.get(loader_slot or 'front') if loader_slot else None
        p_ok = bool(place_ok) and not dropped
        inside = bool(p_ok and crate_id is not None)
        slot_state = 'OCCUPIED' if inside else ('FREE' if slot_index is not None else 'NOT_RESERVED')
        place_body = {
            'task_id': task_id,
            'berry_id': berry_id,
            'robot_id': robot_id,
            'crate_id': crate_id,
            'slot_index': int(slot_index) if (slot_index is not None and crate_id is not None) else None,
            'success': p_ok,
            'status': 'SUCCESS' if p_ok else 'FAILED',
            'error_code': 'DROPPED_IN_TRANSIT' if dropped else (None if p_ok else 'PLACE_FAILED'),
            'inside_crate': inside,
            'quality_status': quality,
            'damage_type': dmg_type,
            'damage_source': dmg_src,
            'drop_height_m': None,
            'contact_force_n': None,
            'grip_force_n': None,
            'drop_height_valid': False,
            'contact_force_valid': False,
            'grip_force_valid': False,
            'damage_label_by': dmg_by,
            'post_place_image_ref': None,
            'arm_clear': True,
            'slot_state': slot_state,
            'duration_sec': cycle_sec,
            'completed_stamp_ns': stamp_ns,
        }
        place_req = {
            'event': build_event_envelope(
                session_id=session_id,
                event_type='PLACE_RESULT',
                source_id=f'integration_v4.place_controller:{session_id}'[:128],
                source_seq=seq,
                payload=place_body,
                stamp_ns=stamp_ns,
                task_id=task_id,
            ),
            **place_body,
        }
        seq += 1

    return berry_id, harvest_log, cut_done_req, place_req, seq


def build_robot_status_payload(
    ev: Dict[str, Any],
    state_version: int,
    session_id: Optional[str] = None,
) -> Tuple[str, Dict[str, Any]]:
    robot_id = str(ev.get('robot_id') or 'loader_front')[:64]
    return robot_id, {
        'robot_id': robot_id,
        'session_id': str(session_id)[:64] if session_id else None,
        'robot_type': ev.get('robot_type') or 'MiR250_LOADER',
        'formation_position': ev.get('formation_position'),
        'assigned_slot': ev.get('assigned_slot'),
        'state': str(ev.get('state') or 'FOLLOW'),
        'pose': ev.get('pose'),
        'twist': ev.get('twist'),
        'stopped': bool(ev.get('stopped', False)),
        'motion_locked': bool(ev.get('motion_locked', False)),
        'lock_owner': ev.get('lock_owner'),
        'arm_clear': bool(ev.get('arm_clear', True)),
        'healthy': bool(ev.get('healthy', True)),
        'comm_ok': bool(ev.get('comm_ok', True)),
        'active_crate_id': ev.get('active_crate_id'),
        'state_version': int(state_version),
    }


def build_exchange_result_payload(
    *,
    session_id: str,
    ev: Dict[str, Any],
    source_seq: int,
) -> Dict[str, Any]:
    stamp_ns = int(ev.get('stamp_ns') or time.time_ns())
    robot_id = str(ev.get('robot_id') or 'loader_front')[:64]
    mission_id = f'exch_{robot_id}_{source_seq}_{uuid.uuid4().hex[:6]}'[:64]
    old_crate = str(ev.get('crate_id') or f'{robot_id}_old')[:64]
    new_crate = str(ev.get('new_crate_id') or f'{robot_id}_new_{source_seq}')[:64]
    if new_crate == old_crate:
        new_crate = f'{old_crate}_s{source_seq}'[:64]
    body = {
        'mission_id': mission_id,
        'robot_id': robot_id,
        'crate_id': old_crate,
        'new_crate_id': new_crate,
        'station_id': str(ev.get('station_id') or 'y_station_01'),
        'formation_position': str(ev.get('formation_position') or 'FRONT'),
        'departed_slot': ev.get('departed_slot'),
        'assigned_slot': ev.get('assigned_slot'),
        'exit_direction': 1 if int(ev.get('exit_direction', 1)) >= 0 else -1,
        'success': bool(ev.get('success', True)),
        'status': str(ev.get('status') or 'SUCCESS'),
        'error_code': ev.get('error_code'),
        'retry_count': max(0, min(3, int(ev.get('retry_count', 0)))),
        'duration_sec': max(0.0, float(ev.get('duration_sec', 0.0))),
        'travel_distance_m': max(0.0, float(ev.get('travel_distance_m', 0.0))),
        'docking_error_x_m': ev.get('docking_error_x_m'),
        'docking_error_y_m': ev.get('docking_error_y_m'),
        'docking_error_yaw_rad': ev.get('docking_error_yaw_rad'),
        'final_transfer_phase': str(ev.get('final_transfer_phase') or 'EMPTY_LOCKED'),
        'completed_stamp_ns': stamp_ns,
    }
    return {
        'event': build_event_envelope(
            session_id=session_id,
            event_type='EXCHANGE_RESULT',
            source_id=f'integration_v4.y_station_sim:{session_id}'[:128],
            source_seq=source_seq,
            payload=body,
            stamp_ns=stamp_ns,
            mission_id=mission_id,
        ),
        **body,
    }


def build_world_reference_payload(session_id: str, ev: Dict[str, Any]) -> Dict[str, Any]:
    """backend `WorldReferenceCreate` 규격 페이로드를 생성한다."""
    wp = dict(ev.get('world_pose') or {})
    return {
        'session_id': str(session_id)[:64],
        'zone_id': str(ev.get('zone_id') or 'zone')[:64],
        'stamp': int(ev.get('stamp_ns') or time.time_ns()),
        'T_world_base': {
            'translation': [float(wp.get('x', 0.0)), float(wp.get('y', 0.0)), float(wp.get('z', 0.0))],
            'quaternion': [
                float(wp.get('qx', 0.0)),
                float(wp.get('qy', 0.0)),
                float(wp.get('qz', 0.0)),
                float(wp.get('qw', 1.0)),
            ],
        },
        'world_pose': wp,
        'rosbag_uri': None,
        'bag_time_ns': None,
    }


def build_perception_bundle_payload(
    *,
    session_id: str,
    ev: Dict[str, Any],
    capture_seq: int,
    image_file_id: Optional[str] = None,
    depth_file_id: Optional[str] = None,
) -> Dict[str, Any]:
    """backend `PerceptionBundleCreate` (`capture` + `detections` + `strawberries` + `stem_targets`) 생성."""
    zone_id = str(ev.get('zone_id') or 'zone')[:64]
    stamp_ns = int(ev.get('stamp_ns') or time.time_ns())
    cap_id = f'cap_{session_id[-8:]}_{zone_id}_{capture_seq}'[:64]

    capture = {
        'capture_id': cap_id,
        'session_id': str(session_id)[:64],
        'zone_id': zone_id,
        'image_file_id': image_file_id,
        'depth_file_id': depth_file_id,
        'joint_state': ev.get('joint_state'),
        'T_base_cam': None,
        'pose_valid': True,
        'rosbag_uri': None,
        'bag_time_ns': None,
        'stamp': stamp_ns,
    }

    detections: List[Dict[str, Any]] = []
    strawberries: List[Dict[str, Any]] = []
    stem_targets: List[Dict[str, Any]] = []
    for idx, d in enumerate(ev.get('detections') or []):
        raw_bid = str(d.get('berry_id') or f'b{idx}')
        berry_id = format_berry_id(session_id, zone_id, raw_bid)
        det_id = f'det_{cap_id[-24:]}_{idx}'[:64]
        xyz = d.get('xyz_base')
        xyz_3 = [float(xyz[0]), float(xyz[1]), float(xyz[2])] if isinstance(xyz, list) and len(xyz) == 3 else None
        conf = max(0.0, min(1.0, float(d.get('confidence', 0.9))))
        ripe = d.get('ripeness')
        detections.append({
            'detection_id': det_id,
            'capture_id': cap_id,
            'model_versions': {'detail': 'best.pt'},
            'bbox': None,
            'class': 'ripe' if (isinstance(ripe, (int, float)) and ripe >= 0.7) else 'unripe',
            'confidence': conf,
            'ripeness': float(ripe) if isinstance(ripe, (int, float)) else ripe,
            'cut_uv_A': None,
            'cut_uv_B': None,
            'stem_valid': True,
            'mask_file_id': None,
            'reject_reason': None,
        })
        strawberries.append({
            'berry_id': berry_id,
            'session_id': str(session_id)[:64],
            'zone_id': zone_id,
            'detection_id': det_id,
            'capture_id': cap_id,
            'n_frames': 1,
            'sigma_mm': None,
            'xyz_cam': None,
            'xyz_base': xyz_3,
            'xyz_world': None,
            'status': 'DETECTED',
        })
        if xyz_3 is not None:
            stem_targets.append({
                'berry_id': berry_id,
                'attempt': 0,
                'target_pose': {'frame_id': 'm0609_base', 'xyz': xyz_3},
                'confidence': conf,
                'stamp': stamp_ns,
            })

    return {
        'capture': capture,
        'detections': detections,
        'strawberries': strawberries,
        'stem_targets': stem_targets,
    }


def encode_multipart_form(
    fields: Dict[str, Any],
    file_field: str,
    filename: str,
    file_bytes: bytes,
    content_type: str = 'image/png',
) -> Tuple[bytes, str]:
    """표준 라이브러리만으로 `multipart/form-data` 바디와 Content-Type 헤더를 생성한다."""
    boundary = f'----cobot3_{uuid.uuid4().hex}'
    parts: List[bytes] = []
    for k, v in fields.items():
        if v is None:
            continue
        parts.append(
            f'--{boundary}\r\n'
            f'Content-Disposition: form-data; name="{k}"\r\n\r\n'
            f'{v}\r\n'.encode('utf-8')
        )
    parts.append(
        f'--{boundary}\r\n'
        f'Content-Disposition: form-data; name="{file_field}"; filename="{filename}"\r\n'
        f'Content-Type: {content_type}\r\n\r\n'.encode('utf-8')
    )
    parts.append(file_bytes)
    parts.append(f'\r\n--{boundary}--\r\n'.encode('utf-8'))
    return b''.join(parts), f'multipart/form-data; boundary={boundary}'


def _encode_raw_image(
    data: bytes, width: int, height: int, encoding: str, ext: str, params: Optional[List[int]] = None,
) -> Optional[bytes]:
    """ROS `sensor_msgs/Image` 원본 바이트를 ext('.jpg'·'.png') 형식으로 인코딩한다(cv2 없으면 None)."""
    try:
        import cv2
        import numpy as np

        enc = encoding.lower()
        channels = 3 if enc in ('rgb8', 'bgr8') else (4 if enc in ('rgba8', 'bgra8') else (1 if enc == 'mono8' else 0))
        if channels == 0:
            return None
        need = width * height * channels
        if len(data) < need:
            return None
        if channels == 1:
            arr = np.frombuffer(data, dtype=np.uint8, count=need).reshape(height, width)
        else:
            arr = np.frombuffer(data, dtype=np.uint8, count=need).reshape(height, width, channels)
            if enc == 'rgb8':
                arr = arr[:, :, ::-1]
            elif enc == 'rgba8':
                arr = cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
            elif enc == 'bgra8':
                arr = cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)
        ok, buf = cv2.imencode(ext, arr, params or [])
        return buf.tobytes() if ok else None
    except Exception:
        return None


def encode_raw_image_to_jpg(
    data: bytes,
    width: int,
    height: int,
    encoding: str,
    quality: int = 80,
) -> Optional[bytes]:
    """ROS `sensor_msgs/Image` 원본 바이트를 JPEG로 인코딩한다(cv2 없으면 None)."""
    try:
        import cv2
        params = [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)]
    except Exception:
        return None
    return _encode_raw_image(data, width, height, encoding, '.jpg', params)


def encode_raw_image_to_png(data: bytes, width: int, height: int, encoding: str) -> Optional[bytes]:
    """ROS `sensor_msgs/Image` 원본 바이트를 PNG로 인코딩한다(cv2 없으면 None)."""
    return _encode_raw_image(data, width, height, encoding, '.png')


RawImage = Tuple[bytes, int, int, str]  # (원본 바이트, width, height, encoding)


class StampedImageCache:
    """토픽으로 받은 사진을 stamp[ns] 별로 잠깐 보관한다.

    사진과 그 사진을 가리키는 이벤트는 서로 다른 토픽으로 오므로 어느 쪽이 먼저 올지 모른다.
    wait() 는 그 stamp 의 사진이 올 때까지 timeout_sec 만큼 기다린다.
    """

    def __init__(self, max_items: int = 12) -> None:
        self._max = max(1, int(max_items))
        self._items: Dict[int, RawImage] = {}
        self._cond = threading.Condition()

    def put(self, stamp_ns: int, image: RawImage) -> None:
        with self._cond:
            self._items.pop(int(stamp_ns), None)
            self._items[int(stamp_ns)] = image
            while len(self._items) > self._max:
                self._items.pop(next(iter(self._items)))
            self._cond.notify_all()

    def wait(self, stamp_ns: Optional[int], timeout_sec: float = 2.0) -> Optional[RawImage]:
        """그 stamp 의 사진. stamp_ns 가 None 이거나 시간 안에 오지 않으면 None."""
        if stamp_ns is None:
            return None
        key = int(stamp_ns)
        deadline = time.monotonic() + max(0.0, float(timeout_sec))
        with self._cond:
            while key not in self._items:
                left = deadline - time.monotonic()
                if left <= 0:
                    return None
                self._cond.wait(left)
            return self._items[key]


def stamp_ns_or_none(value: Any) -> Optional[int]:
    """이벤트의 *_stamp_ns 값. 숫자가 아니면 None."""
    try:
        return int(value) if value is not None else None
    except (TypeError, ValueError):
        return None


# ---------------------------------------------------------------------------
# 경량 HTTP 전송 워커 (표준 라이브러리 urllib만 사용)
# ---------------------------------------------------------------------------
class AsyncDbHttpWorker:
    """ROS 콜백을 블로킹하지 않고 백그라운드 스레드에서 FastAPI DB 게이트웨이로 전송한다."""

    def __init__(
        self,
        base_url: str,
        timeout_sec: float = 3.0,
        max_queue: int = 500,
        logger_fn=None,
    ) -> None:
        self._base_url = base_url.rstrip('/')
        self._timeout = float(timeout_sec)
        self._q: queue.Queue = queue.Queue(maxsize=max_queue)
        self._stop_evt = threading.Event()
        self._logger = logger_fn or (lambda msg: None)
        self._last_warn_t = 0.0
        self._sent_ok = 0
        self._sent_err = 0
        self._thread = threading.Thread(target=self._run, name='db_http_worker', daemon=True)
        self._thread.start()

    def enqueue(self, method: str, path: str, body: Any, ignore_409: bool = False) -> bool:
        return self.enqueue_task(lambda: self.send_json(method, path, body, ignore_409=ignore_409))

    def enqueue_task(self, fn: Callable[[], Any]) -> bool:
        try:
            self._q.put_nowait(fn)
            return True
        except queue.Full:
            self._warn_throttled('DB 전송 큐 가득 참 -> 오래된 텔레메트리 건너뜀')
            return False

    def stop(self, drain_sec: float = 1.5) -> None:
        deadline = time.monotonic() + drain_sec
        while not self._q.empty() and time.monotonic() < deadline:
            time.sleep(0.05)
        self._stop_evt.set()
        self._thread.join(timeout=1.0)

    def _warn_throttled(self, msg: str) -> None:
        now = time.monotonic()
        if now - self._last_warn_t >= 30.0:
            self._last_warn_t = now
            self._logger(f'[db_logger] {msg}')

    def _run(self) -> None:
        while not self._stop_evt.is_set() or not self._q.empty():
            try:
                task_fn = self._q.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                task_fn()
            except Exception as exc:
                self._warn_throttled(f'워커 작업 예외: {exc}')
            self._q.task_done()

    def send_json(
        self, method: str, path: str, body: Any, ignore_409: bool = False
    ) -> Optional[Dict[str, Any]]:
        url = f'{self._base_url}{path}'
        data = json.dumps(body, ensure_ascii=False).encode('utf-8')
        req = urllib.request.Request(
            url,
            data=data,
            headers={'Content-Type': 'application/json'},
            method=method.upper(),
        )
        try:
            with urllib.request.urlopen(req, timeout=self._timeout) as resp:
                if 200 <= resp.status < 300:
                    self._sent_ok += 1
                    raw = resp.read().decode('utf-8', errors='ignore')
                    return json.loads(raw) if raw else {}
        except urllib.error.HTTPError as exc:
            if ignore_409 and exc.code in (409, 422):
                return None
            self._sent_err += 1
            detail = ''
            try:
                detail = exc.read().decode('utf-8', errors='ignore')[:200]
            except Exception:
                pass
            self._warn_throttled(f'HTTP {exc.code} {method} {path}: {detail}')
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            self._sent_err += 1
            self._warn_throttled(f'백엔드 연결 불가({self._base_url}, 시뮬은 계속 진행): {exc}')
        return None

    def upload_image(
        self,
        *,
        filename: str,
        file_bytes: bytes,
        kind: str,
        content_type: str = 'image/png',
        session_id: Optional[str] = None,
        capture_id: Optional[str] = None,
        berry_id: Optional[str] = None,
        encoding: Optional[str] = None,
        width: Optional[int] = None,
        height: Optional[int] = None,
        stamp_ns: Optional[int] = None,
    ) -> Optional[str]:
        """GridFS(`/api/v1/images`)에 이미지를 업로드하고 `file_id`(ObjectId hex)를 반환한다."""
        fields = {
            'kind': kind,
            'session_id': session_id,
            'capture_id': capture_id,
            'berry_id': berry_id,
            'encoding': encoding,
            'width': width,
            'height': height,
            'stamp_ns': stamp_ns,
        }
        body, ctype = encode_multipart_form(fields, 'file', filename, file_bytes, content_type)
        req = urllib.request.Request(
            f'{self._base_url}/images',
            data=body,
            headers={'Content-Type': ctype},
            method='POST',
        )
        try:
            with urllib.request.urlopen(req, timeout=max(self._timeout, 5.0)) as resp:
                if 200 <= resp.status < 300:
                    self._sent_ok += 1
                    parsed = json.loads(resp.read().decode('utf-8', errors='ignore') or '{}')
                    data = parsed.get('data') or {}
                    return data.get('file_id')
        except (urllib.error.HTTPError, urllib.error.URLError, TimeoutError, OSError, ValueError) as exc:
            self._sent_err += 1
            self._warn_throttled(f'GridFS 이미지 업로드 실패({kind}): {exc}')
        return None


if ROS_AVAILABLE:
    class DbLoggerNode(Node):
        """integration_v4 이벤트를 MongoDB FastAPI 게이트웨이로 비동기 기록하는 ROS 2 노드."""

        def __init__(self) -> None:
            super().__init__('db_logger_node')
            self.declare_parameter('backend_url', 'http://localhost:8000/api/v1')
            self.declare_parameter('world_file', 'final_test_v3.usd')
            self.declare_parameter('nav_log_hz', 1.0)
            self.declare_parameter('nav_batch_size', 5)
            self.declare_parameter('arm_log_hz', 2.0)
            self.declare_parameter('arm_batch_size', 10)
            self.declare_parameter('crate_capacity', 9)
            self.declare_parameter('approach_mode', 'wedge')
            self.declare_parameter('service_image_topic', '/grasp_service_image')
            self.declare_parameter('target_image_topic', '/zone/harvest_target_image')
            self.declare_parameter('image_wait_sec', 2.0)

            self._backend_url = str(self.get_parameter('backend_url').value)
            self._world_file = str(self.get_parameter('world_file').value)
            self._nav_period = 1.0 / max(0.2, float(self.get_parameter('nav_log_hz').value))
            self._nav_batch_size = max(1, int(self.get_parameter('nav_batch_size').value))
            self._arm_period = 1.0 / max(0.2, float(self.get_parameter('arm_log_hz').value))
            self._arm_batch_size = max(1, int(self.get_parameter('arm_batch_size').value))
            self._crate_capacity = max(1, int(self.get_parameter('crate_capacity').value))
            self._approach_mode = str(self.get_parameter('approach_mode').value)

            self._session_id = f'v4_{time.strftime("%Y%m%d_%H%M%S")}_{uuid.uuid4().hex[:6]}'[:64]
            self._seq = 0
            self._capture_seq = 0
            self._robot_state_ver: Dict[str, int] = {}
            self._known_crates: set[str] = set()
            self._active_crates: Dict[str, str] = {
                'front': f'{self._session_id[-8:]}_crate_front_0',
                'back': f'{self._session_id[-8:]}_crate_back_0',
            }
            self._slot_to_robot: Dict[str, str] = {'front': 'loader_front', 'back': 'loader_back'}
            self._last_nav_t = 0.0
            self._nav_buf: List[Dict[str, Any]] = []
            self._last_arm_t = 0.0
            self._arm_buf: List[Dict[str, Any]] = []
            self._cur_zone_id: Optional[str] = None
            self._cur_zone_enter_ns: Optional[int] = None
            self._last_place_img: Optional[Tuple[bytes, int, int, str, int]] = None
            # 스캔 사진·수확 대상 사진은 /tmp 파일이 아니라 토픽으로 받는다 (노드가 다른 PC 에 있어도 된다)
            self._scan_images = StampedImageCache()
            self._target_images = StampedImageCache()
            self._image_wait_sec = max(0.0, float(self.get_parameter('image_wait_sec').value))

            self._worker = AsyncDbHttpWorker(
                self._backend_url,
                logger_fn=lambda m: self.get_logger().warn(m),
            )

            # 세션 시작 + 초기 상자 등록 (robot_id는 교환 시점에만 바인딩해 재시작 충돌 방지)
            self._worker.enqueue('POST', '/sessions', build_session_payload(self._session_id, self._world_file))
            for _slot, cid in self._active_crates.items():
                self._ensure_crate(cid, None)

            latched = QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            self.create_subscription(Odometry, '/odom', self._on_odom, 10)
            self.create_subscription(JointState, '/joint_states', self._on_joint_states, 10)
            self.create_subscription(String, '/zone/active_id', self._on_zone_id, latched)
            self.create_subscription(String, '/db/harvest_event', self._on_harvest_event, 20)
            self.create_subscription(String, '/db/exchange_event', self._on_exchange_event, 20)
            self.create_subscription(String, '/db/capture_event', self._on_capture_event, 20)
            self.create_subscription(RosImage, '/place/crate_debug_image', self._on_place_debug_image, latched)
            self.create_subscription(
                RosImage, str(self.get_parameter('service_image_topic').value),
                lambda msg: self._cache_image(self._scan_images, msg), 10)
            self.create_subscription(
                RosImage, str(self.get_parameter('target_image_topic').value),
                lambda msg: self._cache_image(self._target_images, msg), 10)
            self.get_logger().info(
                f'db_logger_node 시작 (1+2단계, session_id={self._session_id}, backend={self._backend_url})'
            )

        def _next_seq(self) -> int:
            s = self._seq
            self._seq += 1
            return s

        def _next_state_ver(self, robot_id: str) -> int:
            now_ms = int(time.time() * 1000)
            prev = self._robot_state_ver.get(robot_id, -1)
            ver = max(prev + 1, now_ms)
            self._robot_state_ver[robot_id] = ver
            return ver

        def _session_crate_id(self, raw_crate_id: str) -> str:
            """시뮬레이션 재시작 시에도 상자 ID(full_0, empty_0 등)가 겹치지 않도록 세션 접두어를 붙인다."""
            prefix = f'{self._session_id[-8:]}_'
            return raw_crate_id[:64] if raw_crate_id.startswith(prefix) else f'{prefix}{raw_crate_id}'[:64]

        def _ensure_crate(self, crate_id: str, robot_id: Optional[str]) -> None:
            if not crate_id or crate_id in self._known_crates:
                return
            self._known_crates.add(crate_id)
            self._worker.enqueue(
                'POST',
                '/crates',
                build_crate_create_payload(
                    crate_id, None, capacity=self._crate_capacity, session_id=self._session_id
                ),
                ignore_409=True,
            )

        def _on_odom(self, msg: Odometry) -> None:
            now = time.monotonic()
            if (now - self._last_nav_t) < self._nav_period:
                return
            self._last_nav_t = now
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            vel = float(msg.twist.twist.linear.x)
            state_code = 'HARVESTING' if self._cur_zone_id else ('MOVING' if abs(vel) > 0.02 else 'IDLE')
            self._nav_buf.append(
                build_nav_log_payload(self._session_id, p.x, p.y, yaw, vel, state_code, robot_id='harvester')
            )
            if len(self._nav_buf) >= self._nav_batch_size:
                batch = list(self._nav_buf)
                self._nav_buf.clear()
                self._worker.enqueue('POST', '/nav-logs', batch)

        def _on_joint_states(self, msg: JointState) -> None:
            now = time.monotonic()
            if now - self._last_arm_t < self._arm_period:
                return
            doc = build_arm_log_payload(
                self._session_id,
                list(msg.name),
                list(msg.position),
                list(msg.velocity) if msg.velocity else None,
                zone_id=self._cur_zone_id,
            )
            if doc is None:
                return
            self._last_arm_t = now
            self._arm_buf.append(doc)
            if len(self._arm_buf) >= self._arm_batch_size:
                batch = list(self._arm_buf)
                self._arm_buf.clear()
                self._worker.enqueue('POST', '/arm-logs', batch)

        def _on_zone_id(self, msg: String) -> None:
            new_zone = msg.data.strip() or None
            now_ns = time.time_ns()
            if new_zone == self._cur_zone_id:
                return
            if self._cur_zone_id is not None and self._cur_zone_enter_ns is not None:
                self._worker.enqueue(
                    'POST',
                    '/zone-events',
                    build_zone_event_payload(
                        self._session_id, self._cur_zone_id, self._cur_zone_enter_ns, now_ns
                    ),
                    ignore_409=True,
                )
            self._cur_zone_id = new_zone
            if new_zone is not None:
                self._cur_zone_enter_ns = now_ns
                self._worker.enqueue(
                    'POST',
                    '/zone-events',
                    build_zone_event_payload(self._session_id, new_zone, now_ns, None),
                    ignore_409=True,
                )
            else:
                self._cur_zone_enter_ns = None

        @staticmethod
        def _cache_image(cache: StampedImageCache, msg: RosImage) -> None:
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            cache.put(stamp_ns, (bytes(msg.data), int(msg.width), int(msg.height), str(msg.encoding)))

        def _on_place_debug_image(self, msg: RosImage) -> None:
            self._last_place_img = (
                bytes(msg.data),
                int(msg.width),
                int(msg.height),
                str(msg.encoding),
                time.time_ns(),
            )

        def _on_capture_event(self, msg: String) -> None:
            try:
                ev = json.loads(msg.data)
            except ValueError:
                return
            kind = ev.get('event')
            if kind == 'WORLD_REFERENCE':
                self._worker.enqueue(
                    'POST',
                    '/world-references',
                    build_world_reference_payload(self._session_id, ev),
                    ignore_409=True,
                )
            elif kind == 'CAPTURE_BUNDLE':
                cap_seq = self._capture_seq
                self._capture_seq += 1
                img_stamp_ns = stamp_ns_or_none(ev.get('image_stamp_ns'))
                sid = self._session_id

                def _upload_and_save_bundle() -> None:
                    raw = self._scan_images.wait(img_stamp_ns, self._image_wait_sec)
                    img_bytes = encode_raw_image_to_png(*raw) if raw else None
                    bundle = build_perception_bundle_payload(
                        session_id=sid,
                        ev=ev,
                        capture_seq=cap_seq,
                    )
                    cap_id = bundle['capture']['capture_id']
                    if img_bytes:
                        fid = self._worker.upload_image(
                            filename=f'{cap_id}.png',
                            file_bytes=img_bytes,
                            kind='RGB',
                            content_type='image/png',
                            session_id=sid,
                            capture_id=cap_id,
                            encoding='png',
                            stamp_ns=bundle['capture']['stamp'],
                        )
                        bundle['capture']['image_file_id'] = fid
                    self._worker.send_json('POST', '/perception/bundle', bundle)

                self._worker.enqueue_task(_upload_and_save_bundle)

        def _on_harvest_event(self, msg: String) -> None:
            try:
                ev = json.loads(msg.data)
            except ValueError:
                return
            ev_kind = ev.get('event')
            if ev_kind == 'HARVEST_START':
                zone_id = str(ev.get('zone_id') or 'zone')
                order = int(ev.get('order', 0))
                raw_berry = str(ev.get('berry_id') or f'b{order}')
                berry_id = format_berry_id(self._session_id, zone_id, raw_berry)
                target_stamp_ns = stamp_ns_or_none(ev.get('target_image_stamp_ns'))
                sid = self._session_id
                stamp_ns = int(ev.get('stamp_ns') or time.time_ns())
                bbox_val = ev.get('bbox')
                hlog_start = {
                    'session_id': str(sid)[:64],
                    'berry_id': berry_id,
                    'zone_id': zone_id[:64],
                    'ripeness': float(ev['ripeness']) if ev.get('ripeness') is not None else None,
                    'confidence': float(ev['confidence']) if ev.get('confidence') is not None else None,
                    'bbox': [float(v) for v in bbox_val] if isinstance(bbox_val, list) and len(bbox_val) == 4 else None,
                    'stem_pose_base': ev.get('stem_pose_base'),
                    'reapproach_count': 0,
                    'shake_retry_count': 0,
                    'recompute_count': 0,
                    'status': None,
                    'quality_status': 'UNKNOWN',
                    'approach_mode': self._approach_mode if self._approach_mode in ('wedge', 'bottom_up', 'straight') else None,
                    'target_image_ref': None,
                }

                def _upload_target_and_start() -> None:
                    raw = self._target_images.wait(target_stamp_ns, self._image_wait_sec)
                    img_bytes = encode_raw_image_to_png(*raw) if raw else None
                    if img_bytes:
                        fid = self._worker.upload_image(
                            filename=f'{berry_id}_target.png',
                            file_bytes=img_bytes,
                            kind='RGB',
                            content_type='image/png',
                            session_id=sid,
                            berry_id=berry_id,
                            encoding='png',
                            stamp_ns=stamp_ns,
                        )
                        hlog_start['target_image_ref'] = fid
                    self._worker.send_json('POST', '/harvest-logs', hlog_start)

                self._worker.enqueue_task(_upload_target_and_start)
                return

            if ev_kind != 'HARVEST_CYCLE':
                return
            berry_id, hlog, cut_req, place_req, next_seq = build_harvest_payloads(
                session_id=self._session_id,
                ev=ev,
                source_seq_start=self._seq,
                active_crates=self._active_crates,
                slot_to_robot=self._slot_to_robot,
                approach_mode=self._approach_mode,
            )
            self._seq = next_seq
            self._worker.enqueue('POST', '/harvest-logs', hlog)
            self._worker.enqueue('POST', '/events/cut-done', cut_req)
            if place_req is not None:
                place_img_snap = self._last_place_img
                sid = self._session_id

                def _upload_place_and_commit() -> None:
                    if place_img_snap is not None:
                        raw, w, h, enc, ts_ns = place_img_snap
                        jpg = encode_raw_image_to_jpg(raw, w, h, enc, quality=80)
                        if jpg:
                            fid = self._worker.upload_image(
                                filename=f'{berry_id}_place.jpg',
                                file_bytes=jpg,
                                kind='POST_PLACE',
                                content_type='image/jpeg',
                                session_id=sid,
                                berry_id=berry_id,
                                encoding='jpeg',
                                width=w,
                                height=h,
                                stamp_ns=ts_ns,
                            )
                            if fid:
                                place_req['post_place_image_ref'] = fid
                                place_req['event']['payload']['post_place_image_ref'] = fid
                                place_req['event']['payload_hash'] = compute_payload_hash(
                                    place_req['event']['payload']
                                )
                    self._worker.send_json('POST', '/events/place-result', place_req)

                self._worker.enqueue_task(_upload_place_and_commit)

        def _on_exchange_event(self, msg: String) -> None:
            try:
                ev = json.loads(msg.data)
            except ValueError:
                return
            kind = ev.get('event')
            if kind == 'ROBOT_STATUS':
                ev_scoped = dict(ev)
                if ev.get('active_crate_id'):
                    ev_scoped['active_crate_id'] = self._session_crate_id(str(ev['active_crate_id']))
                robot_id, payload = build_robot_status_payload(
                    ev_scoped,
                    self._next_state_ver(str(ev.get('robot_id') or 'loader_front')),
                    session_id=self._session_id,
                )
                cid = payload.get('active_crate_id')
                slot = payload.get('assigned_slot')
                if cid:
                    self._ensure_crate(str(cid), None)
                    if slot in ('front', 'back'):
                        self._active_crates[slot] = str(cid)
                        self._slot_to_robot[slot] = robot_id
                self._worker.enqueue('PUT', f'/robots/{robot_id}/status', payload)
            elif kind == 'EXCHANGE_RESULT':
                ev_scoped = dict(ev)
                old_cid = self._session_crate_id(str(ev.get('crate_id') or 'old')) if ev.get('crate_id') else ''
                new_cid = self._session_crate_id(str(ev.get('new_crate_id') or 'new')) if ev.get('new_crate_id') else ''
                if old_cid:
                    ev_scoped['crate_id'] = old_cid
                    self._ensure_crate(old_cid, None)
                if new_cid:
                    ev_scoped['new_crate_id'] = new_cid
                    self._ensure_crate(new_cid, None)
                robot_id = str(ev.get('robot_id') or 'loader_front')
                req = build_exchange_result_payload(
                    session_id=self._session_id,
                    ev=ev_scoped,
                    source_seq=self._next_seq(),
                )
                self._worker.enqueue('POST', '/events/exchange-result', req)
                assigned = ev.get('assigned_slot')
                if assigned in ('front', 'back') and new_cid:
                    self._active_crates[assigned] = new_cid
                    self._slot_to_robot[assigned] = robot_id
            elif kind == 'LOADER_NAV':
                self._nav_buf.append(
                    build_nav_log_payload(
                        self._session_id,
                        float(ev.get('x', 0.0)),
                        float(ev.get('y', 0.0)),
                        float(ev.get('yaw', 0.0)),
                        float(ev.get('linear_vel', 0.0)),
                        str(ev.get('nav_state_code') or 'LOADER_FORMATION'),
                        timestamp_ns=ev.get('stamp_ns'),
                        robot_id=str(ev.get('robot_id') or 'loader_front'),
                    )
                )
                if len(self._nav_buf) >= self._nav_batch_size:
                    batch = list(self._nav_buf)
                    self._nav_buf.clear()
                    self._worker.enqueue('POST', '/nav-logs', batch)

        def shutdown(self) -> None:
            if self._nav_buf:
                self._worker.enqueue('POST', '/nav-logs', list(self._nav_buf))
                self._nav_buf.clear()
            if self._arm_buf:
                self._worker.enqueue('POST', '/arm-logs', list(self._arm_buf))
                self._arm_buf.clear()
            self._worker.enqueue('PATCH', f'/sessions/{self._session_id}', {'status': 'STOPPED'})
            self._worker.stop()


def main(args=None) -> None:
    if not ROS_AVAILABLE:
        raise SystemExit('rclpy를 찾을 수 없습니다. ROS 2 환경을 source한 뒤 실행하세요.')
    rclpy.init(args=args)
    node = DbLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
