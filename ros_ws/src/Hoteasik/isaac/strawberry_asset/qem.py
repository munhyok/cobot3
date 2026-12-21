"""QEM(quadric error metric) 메시 감축 — numpy 만 사용.

근거: Garland & Heckbert, "Surface Simplification Using Quadric Error Metrics", SIGGRAPH 1997.
변을 하나씩 접되 (half-edge collapse: 정점 a 를 이웃 b 자리로), 접는 비용 = b 위치에서 a·b 의
오차 이차식 합 vᵀ(Qa+Qb)v 가 가장 작은 변부터. b 는 원래 정점 그대로라 UV·노멀을 원본 값으로 쓴다.

UV 이음매·극점 처리 (berry_shape.make_body_mesh 처럼 같은 위치에 정점이 여럿인 경우):
- 위치가 같은 정점을 하나로 보고(용접) 형상을 줄인다. 면의 각 꼭짓점은 원래 정점 번호를 들고 있다.
- a 를 b 로 접을 때 a 를 쓰던 꼭짓점은 b 의 복사본 중 UV 가 가장 가까운 것으로 바꾼다.
- 복사본이 2개 이상인 정점(이음매)은 복사본이 2개 이상인 정점으로만 접는다 (UV 가 이음매를 넘지 않게).
- 복사본이 3개 이상인 정점(극점)은 없애지 않는다.
- 면이 뒤집히거나(노멀 반대) UV 삼각형이 뒤집히면, 또는 다양체 조건(공통 이웃 = 2)이 깨지면 접지 않는다.
"""

from __future__ import annotations

import heapq
from dataclasses import dataclass

import numpy as np


@dataclass
class SimpleMesh:
    points: np.ndarray
    face_vertex_counts: np.ndarray
    face_vertex_indices: np.ndarray
    normals: np.ndarray
    st: np.ndarray

    @property
    def counts(self):
        return self.face_vertex_counts

    @property
    def indices(self):
        return self.face_vertex_indices


def _triangulate(counts, indices) -> np.ndarray:
    tris, s = [], 0
    for c in np.asarray(counts):
        f = indices[s:s + c]
        for k in range(1, c - 1):
            tris.append((f[0], f[k], f[k + 1]))
        s += c
    return np.array(tris, np.int64)


def _uv_area(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])


def qem_simplify(points, counts, indices, st, normals, target_faces: int = 400) -> SimpleMesh:
    P = np.asarray(points, float)
    UV = np.asarray(st, float)
    F = _triangulate(counts, np.asarray(indices))
    # 용접: 위치가 같은 정점
    _, W, inv_cnt = np.unique(np.round(P / 1e-7).astype(np.int64), axis=0, return_inverse=True, return_counts=True)
    W = W.ravel()
    nw = W.max() + 1
    copies = [[] for _ in range(nw)]
    for i, w in enumerate(W):
        copies[w].append(i)
    ncopy = np.array([len(c) for c in copies])
    pos = np.zeros((nw, 3))
    pos[W] = P

    # 면 평면 이차식 (면적 가중)
    def plane_K(tri_w):
        a, b, c = pos[tri_w[0]], pos[tri_w[1]], pos[tri_w[2]]
        n = np.cross(b - a, c - a)
        area2 = np.linalg.norm(n)
        if area2 < 1e-18:
            return np.zeros((4, 4))
        n = n / area2
        p = np.append(n, -n @ a)
        return 0.5 * area2 * np.outer(p, p)

    Q = np.zeros((nw, 4, 4))
    vf = [set() for _ in range(nw)]  # 용접 정점 → 면
    for f, t in enumerate(F):
        tw = W[t]
        K = plane_K(tw)
        for w in tw:
            Q[w] += K
            vf[w].add(f)
    alive_f = np.ones(len(F), bool)
    alive_v = np.ones(nw, bool)
    stamp = np.zeros(nw, np.int64)

    def nbrs(w):
        s = set()
        for f in vf[w]:
            s.update(W[F[f]].tolist())
        s.discard(w)
        return s

    def can_remove(a, b):
        if ncopy[a] >= 3:
            return False
        if ncopy[a] >= 2 and ncopy[b] < 2:
            return False
        return True

    def cost(a, b):
        v = np.append(pos[b], 1.0)
        return float(v @ (Q[a] + Q[b]) @ v)

    heap = []

    def push_edge(a, b):
        for x, y in ((a, b), (b, a)):
            if can_remove(x, y):
                heapq.heappush(heap, (cost(x, y), int(x), int(y), int(stamp[x]), int(stamp[y])))

    for w in range(nw):
        for n in nbrs(w):
            if w < n:
                push_edge(w, n)

    def nearest_copy(b, uv):
        cs = copies[b]
        if len(cs) == 1:
            return cs[0]
        d = [np.sum((UV[c] - uv) ** 2) for c in cs]
        return cs[int(np.argmin(d))]

    n_faces = len(F)
    while n_faces > target_faces and heap:
        _, a, b, sa, sb = heapq.heappop(heap)
        if not (alive_v[a] and alive_v[b]) or stamp[a] != sa or stamp[b] != sb:
            continue
        na, nb = nbrs(a), nbrs(b)
        if b not in na or len(na & nb) != 2:
            continue
        shared = [f for f in vf[a] if b in W[F[f]]]
        if len(shared) != 2 or n_faces - 2 < target_faces - 1:
            continue
        # 뒤집힘 검사 (형상·UV)
        ok = True
        new_corners = {}
        for f in vf[a]:
            if f in shared:
                continue
            t = F[f].copy()
            k = int(np.nonzero(W[t] == a)[0][0])
            old_p = pos[W[t]]
            n_old = np.cross(old_p[1] - old_p[0], old_p[2] - old_p[0])
            t_new = t.copy()
            t_new[k] = nearest_copy(b, UV[t[k]])
            new_p = old_p.copy()
            new_p[k] = pos[b]
            n_new = np.cross(new_p[1] - new_p[0], new_p[2] - new_p[0])
            if np.linalg.norm(n_new) < 1e-14 or n_new @ n_old <= 0.2 * np.linalg.norm(n_new) * np.linalg.norm(n_old):
                ok = False
                break
            ua, ub = _uv_area(*UV[t]), _uv_area(*UV[t_new])
            if ua * ub <= 0 or abs(np.ptp(UV[t_new][:, 0])) >= 0.5:
                ok = False
                break
            new_corners[f] = t_new
        if not ok:
            continue
        for f in shared:
            alive_f[f] = False
            for w in W[F[f]]:
                vf[w].discard(f)
        n_faces -= 2
        for f, t_new in new_corners.items():
            F[f] = t_new
            vf[b].add(f)
        vf[a] = set()
        alive_v[a] = False
        Q[b] += Q[a]
        stamp[b] += 1
        for n in nbrs(b):
            push_edge(b, n)

    tris = F[alive_f]
    used, new_idx = np.unique(tris, return_inverse=True)
    return SimpleMesh(points=P[used].astype(np.float32),
                      face_vertex_counts=np.full(len(tris), 3, np.int32),
                      face_vertex_indices=new_idx.reshape(-1).astype(np.int32),
                      normals=np.asarray(normals, np.float32)[used], st=UV[used].astype(np.float32))


def point_mesh_distance(pts, V, tris) -> np.ndarray:
    """각 점에서 삼각형 메시까지 최단 거리 (검사용)."""
    A, B, C = V[tris[:, 0]], V[tris[:, 1]], V[tris[:, 2]]
    out = np.empty(len(pts))
    for i, p in enumerate(np.asarray(pts, float)):
        ab, ac, ap = B - A, C - A, p - A
        d00 = np.einsum("ij,ij->i", ab, ab)
        d01 = np.einsum("ij,ij->i", ab, ac)
        d11 = np.einsum("ij,ij->i", ac, ac)
        d20 = np.einsum("ij,ij->i", ap, ab)
        d21 = np.einsum("ij,ij->i", ap, ac)
        den = d00 * d11 - d01 ** 2
        den[den == 0] = 1e-30
        v = (d11 * d20 - d01 * d21) / den
        w = (d00 * d21 - d01 * d20) / den
        inside = (v >= 0) & (w >= 0) & (v + w <= 1)
        proj = A + v[:, None] * ab + w[:, None] * ac
        dist = np.where(inside, np.linalg.norm(p - proj, axis=1), np.inf)
        # 변까지 거리
        for X, Y in ((A, B), (B, C), (C, A)):
            e = Y - X
            t = np.clip(np.einsum("ij,ij->i", p - X, e) / np.maximum(np.einsum("ij,ij->i", e, e), 1e-30), 0, 1)
            dist = np.minimum(dist, np.linalg.norm(p - (X + t[:, None] * e), axis=1))
        out[i] = dist.min()
    return out
