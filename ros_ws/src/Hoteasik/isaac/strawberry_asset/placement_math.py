"""원본 모종의 딸기 자리에 새 딸기를 배치하는 계산 (numpy 만 사용).

좌표는 모두 /Strawberry 기준(m, Z 위). 딸기 USD 의 원점 = 꽃받침 쪽 끝 중심, +Z = 과실 끝 방향.

근거
    - 배치 무작위화 (주축 회전, 기울기 ±10°; 크기는 생성 크기 그대로 — 사용자 결정 2026-12-11): Tobin et al., "Domain randomization for transferring
      deep neural networks from simulation to the real world", IROS 2017 (arXiv:1703.06907).
    - 뭉친 배치 (화방 3–5개): 딸기 화방 = closed thyrse, 1차 1·2차 2·3차 최대 4개 —
      Plant Cell 35(6):2079 (2023), arXiv 2210.14522.
    - 과경 길이 16–33 mm, 과육 간격 0–5 mm: 원본 strawberry_plant.usd 측정 (꽃받침–줄기 5–33 mm) + 설계 결정.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

Z = np.array([0.0, 0.0, 1.0])
DOWN = -Z
ORIG_TRIES = 10  # 원래 자리에서 겹치지 않는 기울기를 찾는 횟수 (딸기 하나당)
RESTARTS = 40  # 딸기를 다시 뽑아 처음부터 배치하는 횟수
TILT_DEG = 10.0
CLUSTER_RANGE = (3, 5)
PEDICEL_RANGE = (0.016, 0.033)
GAP_RANGE = (0.0, 0.005)
RETRIES = 5  # 자리를 못 찾으면 seed 를 바꿔 다시 시도하는 횟수


def variant_seed(base: int, combo: int, k: int, attempt: int) -> int:
    """변형 seed. 재시도(attempt)가 다른 변형의 seed 와 겹치지 않도록 자릿수를 나눈다 (k < 10, attempt < 10)."""
    if not (0 <= k < 10 and 0 <= attempt < 10 and 0 <= combo < 100):
        raise ValueError("combo < 100, k < 10, attempt < 10 이어야 함")
    return base * 100_000 + combo * 100 + k * 10 + attempt


@dataclass
class Slot:
    name: str
    top: np.ndarray  # 과육 꽃받침 쪽 끝 중심
    axis: np.ndarray  # 끝 방향 단위벡터
    length: float
    calyx_center: np.ndarray
    truss_end: np.ndarray  # 줄기(Stems) 정점 중 꽃받침에 가장 가까운 점
    frame: np.ndarray  # 4×4, 원본 자리 frame


@dataclass
class BerryMeta:
    name: str
    file: str
    length: float
    max_radius: float
    ripe: bool


@dataclass
class Placed:
    slot_name: str
    berry: str  # berries.json 의 file
    frame: np.ndarray  # 4×4 (열벡터 규약), 원점 = top, 3열 = axis
    scale: float
    new_slot: bool
    source_slot: str  # 새 자리면 꽃받침·꼭지를 복제할 원래 자리
    pedicel_start: np.ndarray | None
    length: float = 0.0  # 배율 적용 후 길이
    radius: float = 0.0  # 배율 적용 후 최대 반경
    ripe: bool = False


@dataclass
class VariantPlan:
    name: str
    n_slots: int
    layout: str
    seed: int
    hidden_slots: list[str] = field(default_factory=list)
    hidden_bodies: list[str] = field(default_factory=list)
    placed: list[Placed] = field(default_factory=list)


class PlacementError(RuntimeError):
    pass


def _unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def rotation_a_to_b(a, b) -> np.ndarray:
    """단위벡터 a 를 b 로 보내는 회전행렬 (Rodrigues)."""
    a, b = _unit(a), _unit(b)
    v = np.cross(a, b)
    c = float(a @ b)
    if c < -1 + 1e-12:  # 정반대: a 에 수직인 축으로 180°
        p = np.cross(a, [1.0, 0, 0])
        if np.linalg.norm(p) < 1e-6:
            p = np.cross(a, [0, 1.0, 0])
        p = _unit(p)
        return 2 * np.outer(p, p) - np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def slot_frame(top, axis, spin_rad: float) -> np.ndarray:
    c, s = np.cos(spin_rad), np.sin(spin_rad)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
    F = np.eye(4)
    F[:3, :3] = rotation_a_to_b(Z, axis) @ Rz
    F[:3, 3] = np.asarray(top, float)
    return F


def random_tilt(axis, max_deg: float, rng: np.random.Generator) -> np.ndarray:
    axis = _unit(axis)
    p = np.cross(axis, rng.normal(size=3))
    p = _unit(p)
    ang = np.radians(rng.uniform(0.0, max_deg))
    return _unit(axis * np.cos(ang) + p * np.sin(ang))


def _segment(top, axis, length, r):
    top, axis = np.asarray(top, float), _unit(axis)
    if length <= 2 * r:
        m = top + axis * length / 2
        return m, m
    return top + axis * r, top + axis * (length - r)


def _seg_seg_dist(p1, q1, p2, q2) -> float:
    """선분 p1q1 과 p2q2 의 최단거리 (Ericson, Real-Time Collision Detection 5.1.9)."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    if a < 1e-18 and e < 1e-18:
        return float(np.linalg.norm(r))
    if a < 1e-18:
        s, t = 0.0, np.clip(f / e, 0, 1)
    else:
        c = d1 @ r
        if e < 1e-18:
            t, s = 0.0, np.clip(-c / a, 0, 1)
        else:
            b = d1 @ d2
            den = a * e - b * b
            s = np.clip((b * f - c * e) / den, 0, 1) if den > 1e-18 else 0.0
            t = (b * s + f) / e
            if t < 0:
                t, s = 0.0, np.clip(-c / a, 0, 1)
            elif t > 1:
                t, s = 1.0, np.clip((b - c) / a, 0, 1)
    return float(np.linalg.norm((p1 + d1 * s) - (p2 + d2 * t)))


def capsule_gap(top1, axis1, len1, r1, top2, axis2, len2, r2) -> float:
    """두 딸기를 캡슐로 근사했을 때의 틈 [m] (음수면 겹침)."""
    p1, q1 = _segment(top1, axis1, len1, r1)
    p2, q2 = _segment(top2, axis2, len2, r2)
    return _seg_seg_dist(p1, q1, p2, q2) - r1 - r2


def place_cluster(anchor: Slot, sizes, existing, rng: np.random.Generator, calyx_to_top: float = 0.0,
                  cluster=(), pedicel_range=PEDICEL_RANGE, gap_range=GAP_RANGE, max_tries: int = 500) -> list:
    """anchor 의 줄기 끝(truss_end) 둘레에 sizes[(length, radius)] 개수만큼 딸기를 매단다.

    후보 꽃받침점 = truss_end 중심, 반지름 = 과경 길이(무작위)인 구의 아래 반구.
    축 = normalize(0.5·(꽃받침−줄기끝 방향) + 0.5·아래), top = 꽃받침점 + 축·calyx_to_top.
    채택: existing·이미 놓은 것 모두와 gap ≥ gap_range[0], cluster(+이미 놓은 것) 중 하나와 gap ≤ gap_range[1]
    (cluster 가 비어 있으면 첫 딸기는 접촉 조건 없음). 반환 [(top, axis, length, radius), …].
    """
    te = np.asarray(anchor.truss_end, float)
    existing, members, out = list(existing), list(cluster), []
    for length, radius in sizes:
        for _ in range(max_tries):
            d = rng.normal(size=3)
            d[2] = -abs(d[2])
            d = _unit(d)
            calyx = te + d * rng.uniform(*pedicel_range)
            if calyx[2] >= te[2]:
                continue
            axis = _unit(0.5 * d + 0.5 * DOWN)
            cand = (calyx + axis * calyx_to_top, axis, length, radius)
            if any(capsule_gap(*cand, *o) < gap_range[0] for o in existing + out):
                continue
            if members and min(capsule_gap(*cand, *o) for o in members) > gap_range[1]:
                continue
            out.append(cand)
            members.append(cand)
            break
        else:
            raise PlacementError(f"{anchor.name} 둘레에 딸기 자리를 {max_tries}번 안에 못 찾음")
    return out


def _pick_berries(berries: list[BerryMeta], n: int, rng: np.random.Generator) -> list[BerryMeta]:
    """익은 비율을 전체 비율에 맞춰 뽑는다 (각 풀에서 비복원, 모자라면 복원). 순서는 섞는다."""
    ripe = [b for b in berries if b.ripe]
    unripe = [b for b in berries if not b.ripe]
    n_ripe = int(round(n * len(ripe) / len(berries)))
    if not ripe:
        n_ripe = 0
    if not unripe:
        n_ripe = n

    def take(pool, k):
        if k == 0:
            return []
        idx = rng.choice(len(pool), size=k, replace=k > len(pool))
        return [pool[i] for i in idx]

    out = take(ripe, n_ripe) + take(unripe, n - n_ripe)
    return [out[i] for i in rng.permutation(n)]


def plan_variant(slots: list[Slot], berries: list[BerryMeta], n_slots: int, layout: str, seed: int,
                 calyx_to_top: float) -> VariantPlan:
    if layout not in ("spread", "cluster"):
        raise ValueError(f"layout 은 spread 또는 cluster: {layout}")
    n0 = len(slots)
    if not 1 <= n_slots <= n0 + 1:
        raise ValueError(f"n_slots 는 1 ~ 원래 자리 수 {n0}+1 이어야 함: {n_slots}")
    if layout == "cluster" and n_slots < CLUSTER_RANGE[0]:
        raise ValueError(f"cluster 는 n_slots ≥ {CLUSTER_RANGE[0]} 이어야 함: {n_slots}")
    rng = np.random.default_rng(seed)
    plan = VariantPlan(name=f"s{n_slots}_{layout}", n_slots=n_slots, layout=layout, seed=seed)
    by_name = {s.name: s for s in slots}
    order = [s.name for s in slots]

    anchor = by_name[order[int(rng.integers(n0))]]
    new_sites = []  # (anchor Slot, source_slot)
    if layout == "cluster":
        # 화방 크기는 n_slots 를 넘지 않는다 (n_slots ≥ 5 이면 기존과 같은 난수 흐름)
        m = int(rng.integers(CLUSTER_RANGE[0], min(CLUSTER_RANGE[1], n_slots) + 1))
        others = [n for n in order if n != anchor.name]
        moved = [others[i] for i in rng.choice(len(others), size=m - 1, replace=False)]
        plan.hidden_slots.extend(moved)
        new_sites += [(anchor, src) for src in moved]
    if n_slots == n0 + 1:
        if layout == "spread":
            anchor = by_name[order[int(rng.integers(n0))]]
        new_sites.append((anchor, order[int(rng.integers(n0))]))
    elif n_slots < n0:
        # 원래 자리를 하나씩 더 숨겨 보이는 과육을 n_slots 개로 맞춘다 (anchor 는 남김; n0-1 이면 기존과 같은 난수 흐름)
        for _ in range(n0 - n_slots):
            cand = [n for n in order if n not in plan.hidden_slots and n != anchor.name]
            plan.hidden_slots.append(cand[int(rng.integers(len(cand)))])

    visible = [n for n in order if n not in plan.hidden_slots]
    plan.hidden_bodies = list(visible)
    for _ in range(RESTARTS):
        try:
            plan.placed = _place_all(by_name, visible, new_sites, berries, rng, calyx_to_top)
            return plan
        except PlacementError:
            continue
    raise PlacementError(f"{plan.name} seed {seed}: {RESTARTS}번 다시 골라도 겹치지 않는 배치를 못 찾음")


def _place_all(by_name, visible, new_sites, berries, rng, calyx_to_top) -> list[Placed]:
    """딸기를 다시 뽑고, 원래 자리를 무작위 순서로 채운 뒤 새 자리를 매단다. 실패하면 PlacementError."""
    chosen = _pick_berries(berries, len(visible) + len(new_sites), rng)
    placed: dict[str, Placed] = {}
    placed_items = {}
    pool = list(chosen[:len(visible)])  # 원래 자리용 딸기 (아직 안 놓은 것)
    for name in [visible[i] for i in rng.permutation(len(visible))]:
        s = by_name[name]
        done = None
        # 크기는 생성 크기 그대로 (사용자 결정). 이웃과 겹치면 기울기를 바꾸고, 그래도 안 되면 다른 딸기와 바꿔 본다.
        for bi in range(len(pool)):
            b = pool[bi]
            for _ in range(ORIG_TRIES):
                axis = random_tilt(s.axis, TILT_DEG, rng)
                cand = (s.top, axis, b.length, b.max_radius)
                if all(capsule_gap(*cand, *o) >= GAP_RANGE[0] for o in placed_items.values()):
                    done = (bi, b, axis)
                    break
            if done:
                break
        if done is None:
            raise PlacementError(f"{name} 자리에 이웃과 겹치지 않는 딸기를 못 놓음")
        bi, b, axis = done
        pool.pop(bi)
        placed[name] = Placed(slot_name=name, berry=b.file, frame=slot_frame(s.top, axis, rng.uniform(0, 2 * np.pi)),
                              scale=1.0, new_slot=False, source_slot=name, pedicel_start=None, length=b.length,
                              radius=b.max_radius, ripe=b.ripe)
        placed_items[name] = (s.top, axis, b.length, b.max_radius)
    out = [placed[n] for n in visible]

    cluster_of = {}  # anchor 이름 → 이번 화방 딸기들
    for k, ((anc, src), b) in enumerate(zip(new_sites, chosen[len(visible):])):
        members = cluster_of.setdefault(anc.name, [placed_items[anc.name]])
        top, axis, _, radius = place_cluster(anc, [(b.length, b.max_radius)], list(placed_items.values()),
                                             rng, calyx_to_top=calyx_to_top, cluster=members, max_tries=200)[0]
        name = f"New_{k:02d}"
        out.append(Placed(slot_name=name, berry=b.file, frame=slot_frame(top, axis, rng.uniform(0, 2 * np.pi)),
                          scale=1.0, new_slot=True, source_slot=src,
                          pedicel_start=np.asarray(anc.truss_end, float).copy(), length=b.length,
                          radius=radius, ripe=b.ripe))
        placed_items[name] = (top, axis, b.length, radius)
        members.append(placed_items[name])
    return out
