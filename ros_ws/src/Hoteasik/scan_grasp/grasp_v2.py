"""파지점 계산 v2: 꼭지에서 줄기 점 방향으로 고정 거리 (grasp.py 는 그대로 둔다).

v1 (grasp.py): G = C + r (S - C), r = 0.5. 줄기가 3개 이상 갈라진 송이의 가운데 과육은
  줄기 점이 분기점에 찍히는 일이 있어, 파지점이 분기점 쪽으로 끌려간다.
v2: 줄기 점은 방향으로만 쓰고 거리는 미터로 고정한다.
  3D (카메라 좌표, m): G = C + min(d, |S - C|) · (S - C) / |S - C|
  줄기 점이 d 보다 가까우면 줄기 점을 넘지 않는다 (G = S).
  2D (이미지): 3D 결과를 K 로 투영. 깊이가 없으면 None.

깊이 처리 (줄기 점 깊이가 없거나 튀면 꼭지 깊이로 대신)는 v1 과 같다.
"""
from __future__ import annotations

import math

import numpy as np

from grasp import STEM_MAX_DEPTH_GAP_M, backproject, depth_at

GRASP_DIST_M = 0.015  # m, 꼭지에서 줄기 점 방향으로 파지점까지 거리


def grasp3d(stem_uv, calyx_uv, depth: np.ndarray, K: np.ndarray, depth_scale: float = 1.0,
            dist_m: float = GRASP_DIST_M) -> dict:
    """-> {ok, reason, xyz, calyx_xyz, stem_xyz, stem_depth} (v1 grasp3d 와 같은 형식).

    reason: "no_depth"(꼭지 깊이 없음), "zero_axis"(꼭지 = 줄기 점).
    stem_depth: "stem"(줄기 점 깊이 사용) 또는 "calyx"(줄기 깊이가 없거나 튀어 꼭지 깊이로 대신).
    """
    out = {"ok": False, "reason": "", "xyz": None, "calyx_xyz": None, "stem_xyz": None, "stem_depth": ""}
    zc = depth_at(depth, calyx_uv[0], calyx_uv[1], depth_scale=depth_scale)
    if math.isnan(zc):
        out["reason"] = "no_depth"
        return out
    zs = depth_at(depth, stem_uv[0], stem_uv[1], depth_scale=depth_scale)
    if math.isnan(zs) or abs(zs - zc) > STEM_MAX_DEPTH_GAP_M:
        zs, out["stem_depth"] = zc, "calyx"
    else:
        out["stem_depth"] = "stem"
    C, S = backproject(calyx_uv[0], calyx_uv[1], zc, K), backproject(stem_uv[0], stem_uv[1], zs, K)
    out.update(calyx_xyz=C, stem_xyz=S)
    axis_len = float(np.linalg.norm(S - C))
    if axis_len == 0:
        out["reason"] = "zero_axis"
        return out
    out.update(ok=True, xyz=C + min(dist_m, axis_len) * (S - C) / axis_len)
    return out


def project_uv(xyz, K: np.ndarray) -> np.ndarray:
    """카메라 좌표 (m) -> 이미지 (u, v) 실수 좌표."""
    x, y, z = (float(v) for v in xyz)
    return np.array([K[0, 0] * x / z + K[0, 2], K[1, 1] * y / z + K[1, 2]])
