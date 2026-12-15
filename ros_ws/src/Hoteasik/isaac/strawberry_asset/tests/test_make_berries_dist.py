"""make_berries 숙도 분포 (색 보정, 2026-12-14). numpy 만 — 시스템 python3 pytest."""
import numpy as np

import make_berries as mb


def test_sample_in_ranges():
    cfg = {"ripe_min": 0.9, "ripe": [0.9, 1.0], "unripe_pale": [0.35, 0.45], "unripe_turning": [0.5, 0.85],
           "turning_fraction": 0.3}
    rng = np.random.default_rng(0)
    for _ in range(200):
        r = mb.sample_ripeness(rng, True, cfg)
        assert 0.9 <= r <= 1.0
        u = mb.sample_ripeness(rng, False, cfg)
        assert 0.35 <= u <= 0.45 or 0.5 <= u <= 0.85


def test_turning_fraction():
    cfg = {**mb.load_ripeness_cfg(None), "unripe_pale": [0.3, 0.4], "unripe_turning": [0.6, 0.8],
           "turning_fraction": 0.3}
    rng = np.random.default_rng(1)
    v = np.array([mb.sample_ripeness(rng, False, cfg) for _ in range(1000)])
    assert abs((v >= 0.6).mean() - 0.3) < 0.05


def test_default_cfg_reproduces_old_sampling():
    cfg = mb.load_ripeness_cfg(None)
    for ripe, rng_range in ((True, (0.85, 1.0)), (False, (0.1, 0.6))):
        a = mb.sample_ripeness(np.random.default_rng([0, 3]), ripe, cfg)
        b = float(np.random.default_rng([0, 3]).uniform(*rng_range))
        assert a == b


def test_ripe_flag_from_list():
    assert mb.ripe_flags_from_list([0.5, 0.95], mb.load_ripeness_cfg(None)) == [False, True]


def test_material_overrides():
    base = {"clearcoat_weight": 0.5, "clearcoat_reflection_roughness": 0.08, "enable_clearcoat": True}
    assert mb.material_overrides(base, None, None) == base
    m = mb.material_overrides(base, 0.1, 0.3)
    assert m["clearcoat_weight"] == 0.1 and m["clearcoat_reflection_roughness"] == 0.3 and base["clearcoat_weight"] == 0.5
    assert mb.material_overrides(base, 0.0, None)["enable_clearcoat"] is False


def test_material_specular():
    base = {"clearcoat_weight": 0.5}
    assert "specular_level" not in mb.material_overrides(base, None, None, None)
    m = mb.material_overrides(base, None, None, 0.2)
    assert m["specular_level"] == 0.2 and m["clearcoat_weight"] == 0.5
