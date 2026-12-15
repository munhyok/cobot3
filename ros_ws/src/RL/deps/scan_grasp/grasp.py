"""파지점 계산: 꼭지(calyx)와 줄기 점(stem) 사이.

~/strawberry_ml/inference/grasp.py 의 복사본 (cobot3 만으로 동작하게). 원본을 고치면 함께 고친다.
scan_grasp 용: Hoteasik/perception/grasp.py 를 그대로 복사했다 (두 파일을 함께 고친다).
  옛 정의: 끝점(tip) -> 꼭지 축을 꼭지에서 1 cm 연장 (꼭지에 너무 가까워 바꿈)
  새 정의: 꼭지와 줄기 점 사이. GRASP_RATIO = 0 이면 꼭지, 1 이면 줄기 점, 0.5 = 가운데
  2D (이미지):         g = c + r (s - c)
  3D (카메라 좌표, m): G = C + r (S - C),  C·S = 깊이로 역투영한 꼭지·줄기 점

줄기는 가늘어서 줄기 점 깊이가 뒤 배경에 걸리기 쉽다. 줄기 점 깊이가 없거나 꼭지 깊이와
STEM_MAX_DEPTH_GAP_M 넘게 다르면 꼭지 깊이를 대신 쓴다 (줄기 점이 꼭지와 같은 거리에 있다고 본다).

키포인트 신뢰도는 쓰지 않는다 (좌표만, 설계 결정). 키포인트 순서: 0 줄기 점, 1 꼭지, 2 끝점.
"""
from __future__ import annotations

import math

import numpy as np

STEM, CALYX, TIP = 0, 1, 2
GRASP_RATIO = 0.5            # 꼭지(0) ~ 줄기 점(1) 사이 위치
STEM_MAX_DEPTH_GAP_M = 0.03  # m, 줄기 점 깊이를 믿는 최대 꼭지와의 깊이 차
DEPTH_WIN = 2  # 깊이는 (2·2+1)² 창의 유효값 중앙값 (구멍·가장자리 잡음 완화)


def grasp2d(stem_uv, calyx_uv, ratio: float = GRASP_RATIO) -> np.ndarray:
    s, c = np.asarray(stem_uv, float)[:2], np.asarray(calyx_uv, float)[:2]
    return c + ratio * (s - c)


def depth_at(depth: np.ndarray, u: float, v: float, win: int = DEPTH_WIN, depth_scale: float = 1.0) -> float:
    """(u, v) 주변 창에서 0보다 크고 유한한 깊이의 중앙값 × depth_scale (m). 없으면 nan.
    depth_scale: D455 원시 uint16(mm)이면 0.001, 이미 m면 1."""
    H, W = depth.shape[:2]
    x, y = int(round(u)), int(round(v))
    if not (0 <= x < W and 0 <= y < H):
        return float("nan")
    patch = np.asarray(depth[max(0, y - win) : y + win + 1, max(0, x - win) : x + win + 1], float)
    vals = patch[np.isfinite(patch) & (patch > 0)]
    return float(np.median(vals)) * depth_scale if len(vals) else float("nan")


def backproject(u: float, v: float, z: float, K: np.ndarray) -> np.ndarray:
    """핀홀 역투영: P = z · K⁻¹ [u, v, 1]ᵀ (카메라 좌표, z 앞쪽)."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])


def grasp3d(stem_uv, calyx_uv, depth: np.ndarray, K: np.ndarray, depth_scale: float = 1.0,
            ratio: float = GRASP_RATIO) -> dict:
    """→ {ok, reason, xyz, calyx_xyz, stem_xyz, stem_depth}. ok=False면 xyz는 None.
    reason: "no_depth"(꼭지 깊이 없음), "zero_axis"(꼭지 = 줄기 점).
    stem_depth: "stem"(줄기 점 깊이 사용) 또는 "calyx"(줄기 깊이가 없거나 튀어 꼭지 깊이로 대신)."""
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
    if float(np.linalg.norm(S - C)) == 0:
        out["reason"] = "zero_axis"
        return out
    out.update(ok=True, xyz=C + ratio * (S - C))
    return out


def detections(result, depth: np.ndarray | None = None, K: np.ndarray | None = None,
               depth_scale: float = 1.0) -> list[dict]:
    """Ultralytics 포즈 Results 한 장 → 딸기별 dict.
    {cls, conf, box(xyxy), kpts(3×3: x, y, 신뢰도), grasp_uv, grasp(grasp3d 결과, depth·K가 있을 때)}"""
    out = []
    if result.boxes is None or len(result.boxes) == 0:
        return out
    boxes = result.boxes.xyxy.cpu().numpy()
    cls = result.boxes.cls.cpu().numpy().astype(int)
    conf = result.boxes.conf.cpu().numpy()
    kpts = result.keypoints.data.cpu().numpy() if result.keypoints is not None else None
    for i in range(len(boxes)):
        d = {"cls": int(cls[i]), "conf": float(conf[i]), "box": boxes[i].tolist(), "kpts": None, "grasp_uv": None,
             "grasp": None}
        if kpts is not None:
            k = kpts[i]
            d["kpts"] = k
            d["grasp_uv"] = grasp2d(k[STEM], k[CALYX])
            if depth is not None and K is not None:
                d["grasp"] = grasp3d(k[STEM], k[CALYX], depth, K, depth_scale=depth_scale)
        out.append(d)
    return out
