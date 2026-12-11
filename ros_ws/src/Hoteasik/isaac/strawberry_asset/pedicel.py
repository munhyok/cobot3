"""새 자리 딸기의 과경(꽃자루) 관 메시 (numpy 만 사용).

출처
    bezier, _frames(평행 이동 프레임), tube_mesh 는 팀원 strawberry_sim/plant_mesh.py
    (브랜치 djshs2017_strawberry-sim, 커밋 6f096ed) 에서 이식했다. 색(정점 색) 부분은 뺐다
    (재질은 원본 모종의 /Strawberry/Looks/Stem 을 바인딩).
    굵기: 원본 strawberry_plant.usd 의 Stub 반지름 1.3 mm 측정값.
"""

from __future__ import annotations

import numpy as np

UP = np.array([0.0, 0.0, 1.0])
PEDICEL_RADIUS = 0.0013


def bezier(p0, p1, p2, p3, n: int = 16) -> np.ndarray:
    t = np.linspace(0.0, 1.0, n)[:, None]
    p0, p1, p2, p3 = (np.asarray(p, float) for p in (p0, p1, p2, p3))
    return (1 - t) ** 3 * p0 + 3 * (1 - t) ** 2 * t * p1 + 3 * (1 - t) * t**2 * p2 + t**3 * p3


def _frames(pts: np.ndarray):
    """평행 이동(parallel transport) 프레임 → 꼬임 없는 관."""
    tan = np.gradient(pts, axis=0)
    tan /= np.linalg.norm(tan, axis=1, keepdims=True) + 1e-12
    ref = UP if abs(tan[0] @ UP) < 0.9 else np.array([1.0, 0.0, 0.0])
    n = np.cross(tan[0], ref)
    n /= np.linalg.norm(n)
    normals = [n]
    for i in range(1, len(pts)):
        t0, t1 = tan[i - 1], tan[i]
        v = np.cross(t0, t1)
        s = float(np.sqrt(v @ v))
        if s > 1e-9:
            v /= s
            ang = np.arctan2(s, float(t0 @ t1))
            ca, sa = np.cos(ang), np.sin(ang)
            n = n * ca + np.cross(v, n) * sa + v * (v @ n) * (1 - ca)
        n = n - t1 * (n @ t1)
        n /= np.sqrt(n @ n)
        normals.append(n)
    normals = np.array(normals)
    return tan, normals, np.cross(tan, normals)


def tube_mesh(pts: np.ndarray, radius: float, n_side: int = 8):
    """곡선 pts 를 따라 반지름 radius 인 관 (끝은 열림). 반환 (points, counts, indices, normals)."""
    pts = np.asarray(pts, float)
    n = len(pts)
    _, N, B = _frames(pts)
    a = np.linspace(0, 2 * np.pi, n_side, endpoint=False)
    ring = np.cos(a)[None, :, None] * N[:, None, :] + np.sin(a)[None, :, None] * B[:, None, :]
    P = (pts[:, None, :] + radius * ring).reshape(-1, 3)
    i, j = np.meshgrid(np.arange(n - 1), np.arange(n_side), indexing="ij")
    i, j = i.ravel(), j.ravel()
    jn = (j + 1) % n_side
    quads = np.stack([i * n_side + j, i * n_side + jn, (i + 1) * n_side + jn, (i + 1) * n_side + j], axis=1)
    counts = np.full(len(quads), 4, np.int32)
    return P.astype(np.float32), counts, quads.ravel().astype(np.int32), ring.reshape(-1, 3).astype(np.float32)


def pedicel_mesh(start, end, end_dir, radius: float = PEDICEL_RADIUS, sag: float = 0.3, n: int = 16,
                 n_side: int = 8):
    """줄기 끝 start → 꼭지 끝 end 로 아래로 처지는 3차 베지어 관. end 에서 접선 = end_dir (과육 축)."""
    start, end = np.asarray(start, float), np.asarray(end, float)
    end_dir = np.asarray(end_dir, float) / np.linalg.norm(end_dir)
    d = float(np.linalg.norm(end - start))
    p1 = start + (end - start) / 3 - np.array([0.0, 0.0, sag * d / 3])
    p2 = end - end_dir * d / 3
    return tube_mesh(bezier(start, p1, p2, end, n), radius, n_side)
