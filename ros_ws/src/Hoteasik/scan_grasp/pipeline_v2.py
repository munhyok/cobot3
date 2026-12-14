"""pipeline.py 의 v2: 파지점 계산만 grasp_v2 (꼭지에서 고정 거리) 로 바꾼다.

나머지 (탐지 결과 변환, 숙도 필터·정렬, berry_id, 응답 message) 는 pipeline.py 를 그대로 쓴다.
"""
from __future__ import annotations

import numpy as np

from grasp_v2 import grasp3d, project_uv
from pipeline import (CALYX, MSG_CAPTURE_FAILED, MSG_DETECT_FAILED, MSG_NO_TARGET,  # noqa: F401
                      MSG_OK, MSG_TF_FAILED, SINGLE_FRAME_SIGMA_MM, STEM, frame_is_after,
                      make_berry_id, pack_detections, select_targets, unpack_detections)


def add_grasps(berries: list[dict], depth: np.ndarray, k: np.ndarray, depth_scale: float) -> None:
    """각 딸기에 grasp (grasp_v2.grasp3d 결과, 카메라 광학 프레임 m) 와 grasp_uv (그 투영) 를 넣는다."""
    for d in berries:
        kp = d['kpts']
        if kp is None:
            d['grasp_uv'], d['grasp'] = None, None
            continue
        d['grasp'] = grasp3d(kp[STEM], kp[CALYX], depth, k, depth_scale=depth_scale)
        d['grasp_uv'] = project_uv(d['grasp']['xyz'], k) if d['grasp']['ok'] else None
