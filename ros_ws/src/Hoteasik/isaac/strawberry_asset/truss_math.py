"""딸기 수에 맞는 화방 줄기(화방대·분지·과경)와 딸기 배치 계획 (numpy 만 사용).

좌표는 /Strawberry 기준 (m, Z 위). 딸기 frame: 원점 = 과육 꽃받침 쪽 끝, 3열 = 과실 끝 방향 축.

구조 (closed thyrse: 1차 1 · 2차 2 · 3차 최대 4 — Plant Cell 35(6):2079 (2023), arXiv 2210.14522)

    크라운 ── 화방대 ── 1차 마디 ─┬─ 1차 과경 → 딸기
                                ├─ 2차 분지 ── 2차 마디 ─┬─ 2차 과경 → 딸기
                                │                      ├─ 3차 분지 → 3차 과경 → 딸기
                                │                      └─ 3차 분지 → …
                                └─ 2차 분지 ── …

딸기가 달리는 자리만 분지를 만든다 → 딸기 없는 줄기 끝이 없다.

style "v2" (이진 화방): 마디마다 정확히 두 갈래로만 갈라지고 딸기는 가지 끝에만 달린다. 분지는 v1 의 1.5배 길이,
화방 하나에 딸기 최대 4개 (분지 2단).

    크라운 ── 화방대 ── 마디 ─┬─ 분지 ── 마디 ─┬─ 분지 → 과경 → 딸기
                              │               └─ 분지 → 과경 → 딸기
                              └─ 분지 → 과경 → 딸기
값 근거: CROWN 은 원본 strawberry_plant.usd 잎(Foliage) 정점이 가장 빽빽한 곳 = 잎자루가 모이는 곳 (0.035,0.143,0.211) 측정.
화방대 끝 범위는 원본 딸기 10개 영역(꽃받침 쪽 끝 z −0.06~0.02, 잎 앞쪽 −y) 에 맞췄다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from pedicel import bezier
from placement_math import (DOWN, PEDICEL_RANGE, RESTARTS, BerryMeta, PlacementError, _pick_berries, _unit,
                            capsule_gap, random_tilt, slot_frame)

CROWN = np.array([0.035, 0.143, 0.21])
FRONT_DEG = -90.0  # 앞쪽 = −y
HEADING_SPREAD_DEG = 70.0  # 앞쪽 기준 ±. 화방 k 개는 이 범위를 k 칸으로 나눠 한 칸씩 쓴다 (화방끼리 덜 엉킴)
STALK_REACH = (0.09, 0.16)  # 크라운 → 화방대 끝 수평 거리 (앞쪽이면 원래 딸기 영역 y −0.05~0.04 에 닿음)
STALK_END_Z = (0.02, 0.08)
BRANCH_RANGE = {1: (0.030, 0.060), 2: (0.020, 0.045)}  # 2차, 3차 분지 길이 (과육 지름 ~32 mm 라 15–40 mm 로는 거의 겹침)
BRANCH_SIDE_DEG = (30.0, 70.0)  # 부모 수평 방향에서 벌어지는 각
BRANCH_DROP_DEG = (15.0, 45.0)  # 아래로 숙는 각
FRUIT_TILT_DEG = 25.0
RADIUS = {0: 0.0020, 1: 0.0016, 2: 0.0016, 3: 0.0013}  # 화방대, 2차, 3차 분지, 과경
MAX_PER_TRUSS = 7
STYLES = {  # 분지 길이(단계별), 화방 하나 최대 딸기 수
    "v1": dict(branch_range=BRANCH_RANGE, max_per_truss=MAX_PER_TRUSS),
    "v2": dict(branch_range={1: (0.045, 0.090), 2: (0.030, 0.070)}, max_per_truss=4),
}
MAX_K = 3
TRUSS_TRIES = 30
N_PTS = 16
CROWN_SHARED = 0.015  # 화방대는 모두 크라운에서 나오므로, 크라운 이 거리 안의 줄기끼리는 겹침 검사에서 뺀다


@dataclass
class Segment:
    points: np.ndarray  # (N, 3)
    radius: float
    order: int  # 0 화방대, 1 2차 분지, 2 3차 분지, 3 과경


@dataclass
class Fruit:
    berry: str
    frame: np.ndarray  # 4×4
    order: int  # 1·2·3차
    length: float
    radius: float
    ripe: bool
    source_slot: str  # 꽃받침·꼭지를 복제할 원래 자리
    stub_end: np.ndarray  # 과경이 닿는 꼭지 먼 끝
    pedicel_index: int  # Truss.segments 안의 자기 과경


@dataclass
class Truss:
    index: int
    segments: list[Segment] = field(default_factory=list)
    fruits: list[Fruit] = field(default_factory=list)


@dataclass
class TrussPlan:
    n: int
    k: int
    seed: int
    trusses: list[Truss] = field(default_factory=list)


def segment_capsules(seg: Segment) -> list:
    p = seg.points
    return [(p[i], p[i + 1], seg.radius) for i in range(len(p) - 1)]


def _horiz(deg: float) -> np.ndarray:
    a = math.radians(deg)
    return np.array([math.cos(a), math.sin(a), 0.0])


def _deg(v) -> float:
    return math.degrees(math.atan2(v[1], v[0]))


def _branch_dir(heading_deg: float, rng) -> np.ndarray:
    drop = math.radians(rng.uniform(*BRANCH_DROP_DEG))
    return _unit(_horiz(heading_deg) * math.cos(drop) + DOWN * math.sin(drop))


def _curve(start, end, start_dir, end_dir) -> np.ndarray:
    d = float(np.linalg.norm(end - start))
    return bezier(start, start + start_dir * d / 3, end - end_dir * d / 3, end, N_PTS)


def _split_counts(n: int, k: int, rng, max_per: int = MAX_PER_TRUSS) -> list[int]:
    counts = [1] * k
    for _ in range(n - k):
        open_ = [i for i in range(k) if counts[i] < max_per]
        counts[open_[int(rng.integers(len(open_)))]] += 1
    return counts


def _positions(m: int, rng) -> list[tuple]:
    """딸기 m 개가 달릴 thyrse 자리. () = 1차, (i,) = 2차, (i, j) = 3차."""
    secs = [(0,), (1,)]
    if m <= 3:
        return [()] + [secs[i] for i in sorted(rng.choice(2, size=m - 1, replace=False))]
    ters = [(i, j) for i in range(2) for j in range(2)]
    return [(), *secs] + [ters[i] for i in sorted(rng.choice(4, size=m - 3, replace=False))]


def _binary_positions(m: int, rng) -> list[tuple]:
    """이진 화방(v2)에서 딸기 m 개(≤4)가 달릴 가지 끝 자리. 마디마다 두 갈래, 얕은 자리 먼저."""
    def split(path: tuple, c: int) -> list[tuple]:
        if c == 1:
            return [path]
        a = c // 2 + (int(rng.integers(2)) if c % 2 else 0)
        return split(path + (0,), a) + split(path + (1,), c - a)

    return sorted(split((), m), key=len)


def _caps(fr: Fruit):
    return (fr.frame[:3, 3], fr.frame[:3, 2], fr.length, fr.radius)


def _bbox(pts, r):
    return pts.min(0) - r, pts.max(0) + r


def _boxes_apart(a, b) -> bool:
    return bool(np.any(a[1] < b[0]) or np.any(b[1] < a[0]))


def _fruit_box(fr: Fruit):
    top, ax, ln, r = _caps(fr)
    return _bbox(np.stack([top, top + ax * ln]), r)


def _seg_fruit_gap_ok(seg: Segment, fr: Fruit) -> bool:
    if _boxes_apart(_bbox(seg.points, seg.radius), _fruit_box(fr)):
        return True
    for p, q, r in segment_capsules(seg):
        ln = float(np.linalg.norm(q - p))
        if ln > 1e-9 and capsule_gap(p, (q - p) / ln, ln, r, *_caps(fr)) < 0:
            return False
    return True


def _seg_seg_ok(a: Segment, b: Segment) -> bool:
    if _boxes_apart(_bbox(a.points, a.radius), _bbox(b.points, b.radius)):
        return True
    for p, q, r in segment_capsules(a):
        la = float(np.linalg.norm(q - p))
        if la < 1e-9:
            continue
        near_crown = np.linalg.norm(p - CROWN) < CROWN_SHARED
        for s, t, r2 in segment_capsules(b):
            if near_crown and np.linalg.norm(s - CROWN) < CROWN_SHARED:
                continue
            lb = float(np.linalg.norm(t - s))
            if lb > 1e-9 and capsule_gap(p, (q - p) / la, la, r, s, (t - s) / lb, lb, r2) < 0:
                return False
    return True


def _grow_truss(index: int, k: int, chosen: list[BerryMeta], slot_names, stub_offset, rng, style: str = "v1") -> Truss:
    """화방 하나: 화방대 → 분지 (v1 thyrse / v2 이진) → 과경 → 딸기 (겹침 검사 없음)."""
    t = Truss(index=index)
    width = 2 * HEADING_SPREAD_DEG / k
    heading = FRONT_DEG - HEADING_SPREAD_DEG + width * (index + rng.uniform(0.15, 0.85))
    h = _horiz(heading)
    end = CROWN + h * rng.uniform(*STALK_REACH)
    end[2] = rng.uniform(*STALK_END_Z)
    stalk = bezier(CROWN, CROWN + h * np.linalg.norm(end - CROWN) * 0.45, end + np.array([0, 0, 0.015]) - h * 0.01,
                   end, N_PTS)
    t.segments.append(Segment(stalk, RADIUS[0], 0))

    m = len(chosen)
    ripe = [b for b in chosen if b.ripe]
    pi = max((i for i, b in enumerate(chosen) if b.ripe or not ripe), key=lambda i: chosen[i].length)
    primary = chosen[pi]
    rest = chosen[:pi] + chosen[pi + 1:]  # 같은 딸기가 여러 번 뽑혔을 수 있어 위치로 뺀다
    rest = [rest[i] for i in rng.permutation(len(rest))]
    if style == "v1":
        pos = _positions(m, rng)
        branches = [p for p in pos if p]  # 1차 → 2차 → 3차 순서라 부모 마디가 먼저 생긴다
    else:
        pos = _binary_positions(m, rng)
        branches = sorted({q[:i] for q in pos for i in range(1, len(q) + 1)}, key=lambda q: (len(q), q))
    branch_range = STYLES[style]["branch_range"]

    nodes = {(): (end, heading)}  # 자리 → (마디 점, 수평 방향 deg)
    side = [1.0, -1.0]
    for p in branches:
        parent, ph = nodes[p[:-1]]
        hd = ph + side[p[-1]] * rng.uniform(*BRANCH_SIDE_DEG)
        d = _branch_dir(hd, rng)
        node = parent + d * rng.uniform(*branch_range[len(p)])
        par_dir = _unit(t.segments[0].points[-1] - t.segments[0].points[-2]) if len(p) == 1 else d
        t.segments.append(Segment(_curve(parent, node, _unit(par_dir + d), d), RADIUS[len(p)], len(p)))
        nodes[p] = (node, hd)

    for p, b in zip(pos, [primary] + rest):
        node, hd = nodes[p]
        u = _unit((0.35 if not p else 0.6) * _horiz(hd) + DOWN + rng.normal(scale=0.15, size=3))
        stub_end = node + u * rng.uniform(*PEDICEL_RANGE)
        axis = random_tilt(DOWN, FRUIT_TILT_DEG, rng)
        src = slot_names[int(rng.integers(len(slot_names)))]
        F = slot_frame(np.zeros(3), axis, rng.uniform(0, 2 * np.pi))
        F[:3, 3] = stub_end - F[:3, :3] @ np.asarray(stub_offset[src], float)
        t.segments.append(Segment(_curve(node, stub_end, u, axis), RADIUS[3], 3))
        t.fruits.append(Fruit(berry=b.file, frame=F, order=len(p) + 1, length=b.length, radius=b.max_radius,
                              ripe=b.ripe, source_slot=src, stub_end=stub_end, pedicel_index=len(t.segments) - 1))
    return t


def _truss_ok(t: Truss, placed: list[Truss]) -> bool:
    fruits = [f for o in placed for f in o.fruits]
    own = {f.pedicel_index: f for f in t.fruits}
    for i, f in enumerate(t.fruits):
        for g in fruits + t.fruits[:i]:
            if capsule_gap(*_caps(f), *_caps(g)) < 0:
                return False
    for si, s in enumerate(t.segments):
        for f in fruits + t.fruits:
            if own.get(si) is not f and not _seg_fruit_gap_ok(s, f):
                return False
    for o in placed:
        for s in o.segments:
            if not all(_seg_fruit_gap_ok(s, f) for f in t.fruits):
                return False
            if not all(_seg_seg_ok(s, s2) for s2 in t.segments):
                return False
    return True


def plan_trusses(berries: list[BerryMeta], n: int, seed: int, slots, stub_offset: dict,
                 style: str = "v1") -> TrussPlan:
    """딸기 n 개를 화방 k 개 (ceil(n/최대) ≤ k ≤ min(n, 3)) 에 매단 계획. 실패하면 PlacementError.
    최대 = 화방 하나 최대 딸기 수 (v1 7, v2 4)."""
    max_per = STYLES[style]["max_per_truss"]
    if not 1 <= n <= max_per * MAX_K:
        raise ValueError(f"{style}: n 은 1~{max_per * MAX_K}: {n}")
    rng = np.random.default_rng(seed)
    slot_names = [s.name for s in slots]
    for _ in range(RESTARTS):
        k = int(rng.integers(math.ceil(n / max_per), min(n, MAX_K) + 1))
        chosen = _pick_berries(berries, n, rng)
        counts = _split_counts(n, k, rng, max_per)
        plan = TrussPlan(n=n, k=k, seed=seed)
        start = 0
        for ti, c in enumerate(counts):
            group = chosen[start:start + c]
            start += c
            for _ in range(TRUSS_TRIES):
                t = _grow_truss(ti, k, group, slot_names, stub_offset, rng, style)
                if _truss_ok(t, plan.trusses):
                    plan.trusses.append(t)
                    break
            else:
                break
        if len(plan.trusses) == k:
            return plan
    raise PlacementError(f"n={n} seed {seed}: {RESTARTS}번 다시 해도 겹치지 않는 화방을 못 만듦")
