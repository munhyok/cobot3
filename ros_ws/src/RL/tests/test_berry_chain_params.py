import math

import numpy as np
import pytest
import yaml

from hrl_harvest.berry_chain_params import (
    N_LINKS,
    chain_direction,
    sample_chain_variants,
    stem_metrics,
    tilt_quat_wxyz,
)
from hrl_harvest.berry_stats import stem_stats, write_stats

STATS = {
    "fruit": {"length": [0.024, 0.047], "radius": [0.0097, 0.0177]},
    "stem": {"length": [0.04, 0.09], "tilt_deg": [3.0, 30.0]},
}


def _rotate(q, v):
    w, x, y, z = q
    u = np.array([x, y, z])
    v = np.asarray(v, float)
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


def test_variants_within_stats_ranges():
    vs = sample_chain_variants(STATS, n=50, seed=0)
    assert len(vs) == 50
    for p in vs:
        assert 0.04 <= p.stem_length <= 0.09
        assert 3.0 <= p.tilt_deg <= 30.0
        assert 0.0 <= p.tilt_azimuth_deg < 360.0
        assert 0.024 <= p.fruit_length <= 0.047
        assert 0.0097 <= p.fruit_radius <= 0.0177
        assert p.n_links == N_LINKS == 4
        assert p.link_length == pytest.approx(p.stem_length / 4)
        assert p.stiffness > 0 and p.damping > 0
        assert p.fruit_mass > 0


def test_variants_deterministic_by_seed():
    a = sample_chain_variants(STATS, n=5, seed=3)
    b = sample_chain_variants(STATS, n=5, seed=3)
    c = sample_chain_variants(STATS, n=5, seed=4)
    assert a == b
    assert a != c


def test_missing_stem_stats_raises_with_hint():
    with pytest.raises(KeyError, match="stem"):
        sample_chain_variants({"fruit": STATS["fruit"]}, n=1, seed=0)


def test_tilt_quat_maps_down_to_chain_direction():
    for tilt, az in [(0.0, 0.0), (20.0, 0.0), (30.0, 90.0), (15.0, 225.0)]:
        q = tilt_quat_wxyz(tilt, az)
        assert np.linalg.norm(q) == pytest.approx(1.0)
        d = chain_direction(tilt, az)
        np.testing.assert_allclose(_rotate(q, [0.0, 0.0, -1.0]), d, atol=1e-9)
        assert math.degrees(math.acos(-d[2])) == pytest.approx(tilt)


def test_stem_metrics_vertical_stem():
    calyx = np.array([0.1, 0.2, 0.3])
    stalk = np.array([[0.1, 0.2, 0.3 + z] for z in np.linspace(0.0, 0.06, 13)])
    length, tilt = stem_metrics(calyx, stalk)
    assert length == pytest.approx(0.06)
    assert tilt == pytest.approx(0.0, abs=1e-6)


def test_stem_metrics_tilted_and_ignores_points_outside_cone():
    calyx = np.zeros(3)
    d_up = np.array([math.sin(math.radians(20)), 0.0, math.cos(math.radians(20))])
    stem = np.array([d_up * s for s in np.linspace(0.0, 0.05, 11)])
    far_side = np.array([[0.08, 0.0, 0.01], [0.0, 0.0, -0.02]])  # 옆·아래 (원뿔 밖)
    too_far = np.array([[0.0, 0.0, 0.5]])  # 최대 거리 밖
    length, tilt = stem_metrics(calyx, np.vstack([stem, far_side, too_far]))
    assert length == pytest.approx(0.05)
    assert tilt == pytest.approx(20.0)


def test_stem_metrics_none_when_no_points_above():
    assert stem_metrics(np.zeros(3), np.array([[0.0, 0.0, -0.05]])) is None


def test_stem_stats_and_write_merges(tmp_path):
    s = stem_stats(lengths=np.linspace(0.03, 0.09, 101), tilts_deg=np.linspace(0, 40, 101))
    assert s["length"][0] == pytest.approx(0.033)
    assert s["tilt_deg"][1] == pytest.approx(38.0)
    out = tmp_path / "berry_stats.yaml"
    out.write_text(yaml.safe_dump({"fruit": STATS["fruit"]}))
    write_stats(s, out, section="stem")
    data = yaml.safe_load(out.read_text())
    assert data["fruit"] == STATS["fruit"]
    assert set(data["stem"]) == {"length", "tilt_deg"}
