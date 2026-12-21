"""scan_grasp 의 ROS 와 무관한 계산 (pytest 로 검증).

- 탐지 결과 <-> DetectStrawberries 응답 배열
- 파지점 계산 (grasp.py), 숙도 필터·정렬, berry_id, 촬영 시각 판정
"""
from __future__ import annotations

import numpy as np

from grasp import grasp2d, grasp3d
from ros_image import ripeness_of

# 응답 message (설계 4.3)
MSG_OK = 'OK'
MSG_NO_TARGET = 'NO_TARGET'
MSG_CAPTURE_FAILED = 'CAPTURE_FAILED'
MSG_DETECT_FAILED = 'DETECT_FAILED'
MSG_TF_FAILED = 'TF_FAILED'
SINGLE_FRAME_SIGMA_MM = 0.0  # 사진 한 장만 쓰므로 프레임 간 표준편차 없음

N_KPTS = 3  # 키포인트 순서: 0 줄기 점, 1 꼭지, 2 끝점
STEM, CALYX = 0, 1


def pack_detections(result) -> dict:
    """Ultralytics Results 한 장 -> DetectStrawberries 응답 필드 dict (평평한 목록).

    keypoints_xy 는 딸기마다 (줄기 x, y, 꼭지 x, y, 끝점 x, y). 키포인트가 없으면 nan.
    """
    out = {'class_ids': [], 'confidences': [], 'boxes_xyxy': [], 'keypoints_xy': []}
    if result.boxes is None or len(result.boxes) == 0:
        return out
    boxes = result.boxes.xyxy.cpu().numpy().reshape(-1, 4)
    n = len(boxes)
    if result.keypoints is not None:
        kpts = result.keypoints.data.cpu().numpy()[:, :N_KPTS, :2]
    else:
        kpts = np.full((n, N_KPTS, 2), np.nan)
    out['class_ids'] = [int(c) for c in result.boxes.cls.cpu().numpy()]
    out['confidences'] = [float(c) for c in result.boxes.conf.cpu().numpy()]
    out['boxes_xyxy'] = [float(v) for v in boxes.ravel()]
    out['keypoints_xy'] = [float(v) for v in np.asarray(kpts, float).ravel()]
    return out


def unpack_detections(class_ids, confidences, boxes_xyxy, keypoints_xy) -> list[dict]:
    """DetectStrawberries 응답 배열 -> 딸기 dict 목록 {cls, conf, box, kpts}.

    줄기 점이나 꼭지에 nan 이 있으면 kpts = None (파지점을 구할 수 없음).
    길이가 N, N, 4N, 6N 이 아니면 ValueError.
    """
    n = len(class_ids)
    if len(confidences) != n or len(boxes_xyxy) != 4 * n or len(keypoints_xy) != 2 * N_KPTS * n:
        raise ValueError(
            f'배열 길이 불일치: class {n}, conf {len(confidences)},'
            f' box {len(boxes_xyxy)}, kpts {len(keypoints_xy)}')
    boxes = np.asarray(boxes_xyxy, float).reshape(n, 4)
    kpts = np.asarray(keypoints_xy, float).reshape(n, N_KPTS, 2)
    out = []
    for i in range(n):
        k = kpts[i]
        usable = np.isfinite(k[[STEM, CALYX]]).all()
        out.append({'cls': int(class_ids[i]), 'conf': float(confidences[i]),
                    'box': boxes[i].tolist(), 'kpts': k.copy() if usable else None})
    return out


def frame_is_after(stamp_sec: int, stamp_nanosec: int, request_ns: int) -> bool:
    """프레임 stamp 가 촬영 요청 시각(ns) 이후인지. 팔 이동 전에 찍힌 프레임을 버리기 위함."""
    return stamp_sec * 10**9 + stamp_nanosec >= request_ns


def add_grasps(berries: list[dict], depth: np.ndarray, k: np.ndarray, depth_scale: float) -> None:
    """각 딸기에 grasp_uv (2D 근사) 와 grasp (grasp3d 결과, 카메라 광학 프레임 m) 를 넣는다."""
    for d in berries:
        kp = d['kpts']
        if kp is None:
            d['grasp_uv'], d['grasp'] = None, None
            continue
        d['grasp_uv'] = grasp2d(kp[STEM], kp[CALYX])
        d['grasp'] = grasp3d(kp[STEM], kp[CALYX], depth, k, depth_scale=depth_scale)


def select_targets(berries: list[dict], min_ripeness: float) -> list[dict]:
    """base_xyz 가 있고 숙도 >= min_ripeness 인 딸기만 confidence 내림차순으로. 각 dict 에 ripeness 추가."""
    out = []
    for d in berries:
        if d.get('base_xyz') is None:
            continue
        ripeness = ripeness_of(d)
        if ripeness >= min_ripeness:
            out.append({**d, 'ripeness': ripeness})
    return sorted(out, key=lambda d: d['conf'], reverse=True)


def make_berry_id(stamp_sec: int, stamp_nanosec: int, index: int) -> str:
    """berry_id = 촬영 stamp + 응답 순번 (기존 노드 형식)."""
    return f'{stamp_sec}_{stamp_nanosec}_{index}'
