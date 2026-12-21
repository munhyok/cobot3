import math

import numpy as np
import pytest

from placement_math import BerryMeta, Slot, capsule_gap
from truss_math import CROWN, plan_trusses, segment_capsules

COUNTS = [1, 2, 3, 4, 5, 9, 10, 11]
STUB_OFFSET = np.array([0.0, 0.0, -0.0137])  # frame 기준 꼭지 먼 끝 (꽃받침 위쪽 = -축)


def _slots(n=10):
    return [Slot(name=f"Berry_{i:05d}", top=np.zeros(3), axis=np.array([0, 0, -1.0]), length=0.03,
                 calyx_center=np.zeros(3), truss_end=np.zeros(3), frame=np.eye(4)) for i in range(n)]


def _berries():
    rng = np.random.default_rng(1)
    return [BerryMeta(name=f"berry_{i:03d}", file=f"berry_{i:03d}.usd", length=float(rng.uniform(0.026, 0.040)),
                      max_radius=float(rng.uniform(0.013, 0.018)), ripe=i < 14) for i in range(20)]


def _plan(n, seed):
    slots = _slots()
    return plan_trusses(_berries(), n, seed, slots, {s.name: STUB_OFFSET for s in slots})


def _fruits(plan):
    return [(t, f) for t in plan.trusses for f in t.fruits]


def _cap(f):
    return (f.frame[:3, 3], f.frame[:3, 2], f.length, f.radius)


@pytest.mark.parametrize("n", COUNTS)
def test_counts(n):
    plan = _plan(n, 0)
    assert sum(len(t.fruits) for t in plan.trusses) == n
    assert plan.k == len(plan.trusses)
    assert math.ceil(n / 7) <= plan.k <= min(n, 3)
    for t in plan.trusses:
        assert 1 <= len(t.fruits) <= 7
        assert sum(f.order == 1 for f in t.fruits) == 1


@pytest.mark.parametrize("n", COUNTS)
def test_no_dangling_tips(n):
    plan = _plan(n, 3)
    for t in plan.trusses:
        peds = [s for s in t.segments if s.order == 3]
        assert len(peds) == len(t.fruits)
        for f in t.fruits:
            seg = t.segments[f.pedicel_index]
            assert seg.order == 3
            assert np.linalg.norm(seg.points[-1] - f.stub_end) < 1e-6
        starts = [s.points[0] for s in t.segments]
        for s in t.segments:
            if s.order in (0, 1, 2):
                assert min(np.linalg.norm(s.points[-1] - p) for p in starts) < 1e-9


@pytest.mark.parametrize("n", COUNTS)
def test_stems_clear_berries(n):
    plan = _plan(n, 5)
    fr = _fruits(plan)
    for i in range(len(fr)):
        for j in range(i + 1, len(fr)):
            assert capsule_gap(*_cap(fr[i][1]), *_cap(fr[j][1])) >= 0
    for t in plan.trusses:
        own = {f.pedicel_index: f for f in t.fruits}
        for si, s in enumerate(t.segments):
            for _, f in fr:
                if own.get(si) is f:
                    continue
                for p, q, r in segment_capsules(s):
                    ax = q - p
                    ln = float(np.linalg.norm(ax))
                    if ln < 1e-9:
                        continue
                    assert capsule_gap(p, ax / ln, ln, r, *_cap(f)) >= -1e-9


@pytest.mark.parametrize("n", COUNTS)
def test_below_crown(n):
    plan = _plan(n, 7)
    for t in plan.trusses:
        assert np.allclose(t.segments[0].points[0], CROWN)
        for s in t.segments:
            assert s.points[:, 2].max() <= CROWN[2] + 1e-9


def test_deterministic():
    a, b = _plan(9, 4), _plan(9, 4)
    fa, fb = _fruits(a), _fruits(b)
    assert [f.berry for _, f in fa] == [f.berry for _, f in fb]
    for (_, x), (_, y) in zip(fa, fb):
        assert np.allclose(x.frame, y.frame)


@pytest.mark.parametrize("seed", range(10))
def test_full_truss_places(seed):
    plan = _plan(11, seed)
    assert sum(len(t.fruits) for t in plan.trusses) == 11


def test_patterns_differ():
    ends = [_plan(5, s).trusses[0].segments[0].points[-1] for s in range(4)]
    for i in range(4):
        for j in range(i + 1, 4):
            assert np.linalg.norm(ends[i] - ends[j]) > 0.005


@pytest.mark.parametrize("n", COUNTS)
def test_primary_largest_ripe(n):
    plan = _plan(n, 2)
    for t in plan.trusses:
        ripe = [f for f in t.fruits if f.ripe]
        if ripe:
            prim = next(f for f in t.fruits if f.order == 1)
            assert prim.ripe and prim.length == max(f.length for f in ripe)


def test_small_berry_pool_keeps_count():
    """딸기 파일이 n 보다 적어 같은 딸기가 여러 번 뽑혀도 개수가 줄면 안 된다."""
    slots = _slots()
    plan = plan_trusses(_berries()[:6], 11, 0, slots, {s.name: STUB_OFFSET for s in slots})
    assert sum(len(t.fruits) for t in plan.trusses) == 11
