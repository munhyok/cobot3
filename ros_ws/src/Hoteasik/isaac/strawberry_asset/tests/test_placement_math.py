import numpy as np
import pytest

from placement_math import (
    BerryMeta,
    PlacementError,
    Slot,
    capsule_gap,
    place_cluster,
    plan_variant,
    random_tilt,
    rotation_a_to_b,
    slot_frame,
)

DOWN = np.array([0.0, 0.0, -1.0])


def test_rotation_a_to_b_including_opposite():
    rng = np.random.default_rng(0)
    for _ in range(20):
        a, b = rng.normal(size=3), rng.normal(size=3)
        a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
        R = rotation_a_to_b(a, b)
        np.testing.assert_allclose(R @ a, b, atol=1e-9)
        np.testing.assert_allclose(R @ R.T, np.eye(3), atol=1e-9)
    R = rotation_a_to_b(np.array([0, 0, 1.0]), DOWN)
    np.testing.assert_allclose(R @ [0, 0, 1.0], DOWN, atol=1e-9)
    assert np.isclose(np.linalg.det(R), 1.0)


def test_slot_frame_maps_z_to_axis():
    axis = np.array([0.3, -0.2, -0.9])
    axis /= np.linalg.norm(axis)
    top = np.array([0.1, 0.2, 0.3])
    F = slot_frame(top, axis, 1.2)
    np.testing.assert_allclose(F[:3, 2], axis, atol=1e-9)
    np.testing.assert_allclose(F[:3, 3], top)
    np.testing.assert_allclose(F[3], [0, 0, 0, 1])
    np.testing.assert_allclose(F[:3, :3] @ F[:3, :3].T, np.eye(3), atol=1e-9)


def test_random_tilt_within_limit():
    rng = np.random.default_rng(1)
    angles = []
    for _ in range(200):
        v = random_tilt(DOWN, 10.0, rng)
        assert np.isclose(np.linalg.norm(v), 1.0)
        angles.append(np.degrees(np.arccos(np.clip(v @ DOWN, -1, 1))))
    assert max(angles) <= 10.0 + 1e-6 and max(angles) > 5.0


def test_capsule_gap_parallel():
    g = capsule_gap(np.zeros(3), DOWN, 0.04, 0.015, np.array([0.04, 0, 0]), DOWN, 0.04, 0.015)
    assert abs(g - 0.01) < 1e-9


def test_capsule_gap_long_berries():
    x, y = np.array([1.0, 0, 0]), np.array([0, 1.0, 0])
    a_top, b_top = np.zeros(3), np.array([0.05, -0.025, 0.0])
    g = capsule_gap(a_top, x, 0.05, 0.012, b_top, y, 0.05, 0.012)
    assert g < 0  # 끝이 다른 딸기 옆구리를 관통
    sphere_gap = np.linalg.norm((a_top + x * 0.025) - (b_top + y * 0.025)) - 2 * 0.012
    assert sphere_gap >= 0  # 구 근사라면 못 잡는 배치


def _anchor():
    return Slot(name="Berry_A", top=np.array([0.0, 0.0, -0.03]), axis=DOWN.copy(), length=0.035,
                calyx_center=np.array([0.0, 0.0, -0.025]), truss_end=np.zeros(3), frame=np.eye(4))


def _pairwise_gaps(items):
    n = len(items)
    return {(i, j): capsule_gap(*items[i], *items[j]) for i in range(n) for j in range(i + 1, n)}


def test_cluster_members_touch():
    sizes = [(0.035, 0.016)] * 4
    out = place_cluster(_anchor(), sizes, [], np.random.default_rng(3), calyx_to_top=0.004)
    assert len(out) == 4
    gaps = _pairwise_gaps(out)
    assert min(gaps.values()) >= 0.0
    for i in range(4):
        near = [g for (a, b), g in gaps.items() if i in (a, b)]
        assert min(near) <= 0.005
    for top, axis, _, _ in out:
        calyx = top - axis * 0.004
        d = np.linalg.norm(calyx)
        assert 0.016 - 1e-9 <= d <= 0.033 + 1e-9
        assert calyx[2] < 0.0


def test_cluster_touches_given_cluster_and_avoids_existing():
    rng = np.random.default_rng(5)
    a = _anchor()
    seed_berry = (a.top, a.axis, a.length, 0.016)
    other = (np.array([0.05, 0, -0.03]), DOWN, 0.035, 0.016)
    out = place_cluster(a, [(0.035, 0.016)], [seed_berry, other], rng, calyx_to_top=0.004, cluster=[seed_berry])
    g_seed = capsule_gap(*out[0], *seed_berry)
    assert 0.0 <= g_seed <= 0.005
    assert capsule_gap(*out[0], *other) >= 0.0


def test_cluster_gives_up():
    walls = []
    for th in np.linspace(0, 2 * np.pi, 12, endpoint=False):
        for z in (-0.01, -0.03, -0.05):
            walls.append((np.array([0.02 * np.cos(th), 0.02 * np.sin(th), z]), DOWN, 0.03, 0.02))
    walls.append((np.array([0, 0, -0.005]), DOWN, 0.05, 0.03))
    with pytest.raises(PlacementError):
        place_cluster(_anchor(), [(0.035, 0.016)] * 3, walls, np.random.default_rng(0), max_tries=200)


def _fake_slots(n=10):
    slots = []
    for i in range(n):
        th = 2 * np.pi * i / n
        truss = np.array([0.12 * np.cos(th), 0.12 * np.sin(th), 0.0])
        calyx = truss + np.array([0, 0, -0.02])
        slots.append(Slot(name=f"Berry_{i:05d}", top=calyx + DOWN * 0.004, axis=DOWN.copy(), length=0.035,
                          calyx_center=calyx, truss_end=truss, frame=np.eye(4)))
    return slots


def _fake_berries():
    return [BerryMeta(name=f"berry_{i:03d}", file=f"berry_{i:03d}.usd", length=0.04, max_radius=0.018,
                      ripe=i < 14) for i in range(20)]


@pytest.mark.parametrize("n_slots", [9, 10, 11])
@pytest.mark.parametrize("layout", ["spread", "cluster"])
def test_plan_counts(n_slots, layout):
    slots = _fake_slots()
    plan = plan_variant(slots, _fake_berries(), n_slots, layout, seed=11, calyx_to_top=0.004)
    assert len(plan.placed) == n_slots
    names = {s.name for s in slots}
    visible_orig = names - set(plan.hidden_slots)
    assert {p.slot_name for p in plan.placed if not p.new_slot} == visible_orig
    assert set(plan.hidden_bodies) == visible_orig
    new = [p for p in plan.placed if p.new_slot]
    for p in new:
        assert p.pedicel_start is not None and p.source_slot in names
    if layout == "cluster":
        m_minus_1 = len(new) - (1 if n_slots == 11 else 0)
        assert 2 <= m_minus_1 <= 4
    else:
        assert len(new) == (1 if n_slots == 11 else 0)
    # 보이는 과육끼리 겹치지 않음 (새 자리 기준)
    items = [(p.frame[:3, 3], p.frame[:3, 2], p.length, p.radius) for p in plan.placed]
    for p in new:
        i = plan.placed.index(p)
        for j, it in enumerate(items):
            if j != i:
                assert capsule_gap(*items[i], *it) >= -1e-9
    # 익은 비율 = 전체 비율 (14/20)
    n_ripe = sum(p.ripe for p in plan.placed)
    assert n_ripe == round(n_slots * 0.7)


@pytest.mark.parametrize("n_slots", [1, 2, 3, 4, 5])
@pytest.mark.parametrize("layout", ["spread", "cluster"])
def test_plan_counts_few(n_slots, layout):
    slots = _fake_slots()
    if layout == "cluster" and n_slots < 3:
        with pytest.raises(ValueError):
            plan_variant(slots, _fake_berries(), n_slots, layout, seed=11, calyx_to_top=0.004)
        return
    plan = plan_variant(slots, _fake_berries(), n_slots, layout, seed=11, calyx_to_top=0.004)
    assert len(plan.placed) == n_slots
    names = {s.name for s in slots}
    visible_orig = names - set(plan.hidden_slots)
    assert {p.slot_name for p in plan.placed if not p.new_slot} == visible_orig
    new = [p for p in plan.placed if p.new_slot]
    if layout == "cluster":
        assert 2 <= len(new) <= n_slots - 1
    else:
        assert new == [] and len(visible_orig) == n_slots


def test_plan_keeps_generated_size():
    # 사용자 결정(2026-12-11): 배치할 때 딸기 크기를 바꾸지 않는다 (생성 크기 30–50 mm 그대로)
    slots, berries = _fake_slots(), _fake_berries()
    berries[3].length, berries[3].max_radius = 0.05, 0.026
    by_file = {b.file: b for b in berries}
    for layout in ("spread", "cluster"):
        plan = plan_variant(slots, berries, 11, layout, seed=2, calyx_to_top=0.004)
        for p in plan.placed:
            b = by_file[p.berry]
            assert p.scale == 1.0 and p.length == b.length and p.radius == b.max_radius
            tilt = np.degrees(np.arccos(np.clip(p.frame[:3, 2] @ DOWN, -1, 1)))
            assert p.new_slot or tilt <= 10 + 1e-6


def test_plan_no_overlap_including_original_slots():
    # 원래 자리끼리 가까우면 큰 딸기가 겹칠 수 있다 → 원래 자리도 모두 겹침 검사
    slots = _fake_slots()
    for s in slots[1:]:  # 자리 간격을 좁힘 (0.12 → 0.06 반경 원, 이웃 간격 약 37 mm: 똑바로면 1 mm 틈, 기울면 겹칠 수 있음)
        s.top, s.calyx_center, s.truss_end = s.top * 0.5, s.calyx_center * 0.5, s.truss_end * 0.5
    slots[0].top, slots[0].calyx_center, slots[0].truss_end = (x * 0.5 for x in (slots[0].top, slots[0].calyx_center, slots[0].truss_end))
    for z in (slots[0],) + tuple(slots[1:]):
        z.top[2], z.calyx_center[2], z.truss_end[2] = -0.024, -0.02, 0.0
    ok = 0
    for seed in range(30):
        try:
            plan = plan_variant(slots, _fake_berries(), 10, "spread", seed=seed, calyx_to_top=0.004)
        except PlacementError:
            continue
        ok += 1
        items = [(p.frame[:3, 3], p.frame[:3, 2], p.length, p.radius) for p in plan.placed]
        for i in range(len(items)):
            for j in range(i + 1, len(items)):
                assert capsule_gap(*items[i], *items[j]) >= -1e-9
    assert ok > 0


def test_plan_deterministic():
    slots = _fake_slots()
    a = plan_variant(slots, _fake_berries(), 11, "cluster", seed=4, calyx_to_top=0.004)
    b = plan_variant(slots, _fake_berries(), 11, "cluster", seed=4, calyx_to_top=0.004)
    assert a.hidden_slots == b.hidden_slots and [p.berry for p in a.placed] == [p.berry for p in b.placed]
    for p, q in zip(a.placed, b.placed):
        np.testing.assert_array_equal(p.frame, q.frame)


def test_variant_seeds_never_collide_across_retries():
    from placement_math import RETRIES, variant_seed
    seen = set()
    for base in (0, 1):
        for ci in range(6):
            for k in range(10):
                for attempt in range(RETRIES):
                    s = variant_seed(base, ci, k, attempt)
                    assert s not in seen, (base, ci, k, attempt)
                    seen.add(s)
