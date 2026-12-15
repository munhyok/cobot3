"""damage_model 단위 테스트 (Isaac 없이): `python3 -m pytest tests -v`"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from damage_model import (  # noqa: E402
    DamageAccumulator, DamageConfig, classify_partner, load_config, vertex_weights,
)

VERTS = np.array([[x, 0.0, 0.0] for x in (0.0, 0.01, 0.02, 0.03, 0.04)])
P = VERTS[0]


def _acc() -> DamageAccumulator:
    acc = DamageAccumulator(DamageConfig())
    acc.register('f', VERTS)
    return acc


def test_grip_below_threshold_no_damage():
    acc = _acc()
    assert acc.add_contact('f', 'gripper', P, impulse_ns=0.05, dt=0.01, found=False) == 0.0  # F=5N < 10N


def test_grip_accumulates_over_threshold():
    acc = _acc()
    d = acc.add_contact('f', 'gripper', P, impulse_ns=0.2, dt=0.01, found=False)  # F=20N
    assert d == pytest.approx((20 - 10) * 0.01 * 0.1)
    assert acc.damage('f')['grip'] == pytest.approx(d)


def test_impact_only_on_found():
    acc = _acc()
    assert acc.add_contact('f', 'other', P, impulse_ns=0.5, dt=0.01, found=False) == 0.0
    assert acc.add_contact('f', 'other', P, impulse_ns=0.5, dt=0.01, found=True) == pytest.approx((0.5 - 0.02) * 10.0)


def test_fruit_contact_counts_as_impact():
    acc = _acc()
    assert acc.add_contact('f', 'fruit', P, 0.5, 0.01, True) > 0
    assert acc.damage('f')['grip'] == 0


def test_bad_dt_or_nan_ignored():
    acc = _acc()
    assert acc.add_contact('f', 'gripper', P, 0.2, 0.0, False) == 0.0
    assert acc.add_contact('f', 'other', P, float('nan'), 0.01, True) == 0.0
    assert acc.damage('f')['total'] == 0.0


def test_display_clipped_to_one():
    acc = _acc()
    acc.add_contact('f', 'other', P, 10.0, 0.01, True)
    assert acc.damage('f')['display'] == 1.0


def test_vertex_paint_local_and_max_one():
    acc = _acc()
    acc.add_contact('f', 'other', VERTS[0], 0.2, 0.01, True)
    v = acc.vertex_damage('f')
    assert v[0] > v[-1]
    assert v.max() <= 1.0
    assert v.dtype == np.float32


def test_far_point_still_paints_nearest():
    w = vertex_weights(VERTS, np.array([1.0, 0, 0]), 0.006)
    assert w.max() == pytest.approx(1.0)
    assert int(np.argmax(w)) == 4


def test_partner_prefix_boundary():
    cfg = DamageConfig()
    assert classify_partner('/World/M0609/left_grip_pad/collisions/mesh_0/box', set(), cfg) == 'gripper'
    assert classify_partner('/World/M0609/left_grip_pad2/box', set(), cfg) == 'other'
    assert classify_partner('/A/Fruit_1/fruit_collider', {'/A/Fruit_1'}, cfg) == 'fruit'


def test_dirty_and_reset():
    acc = _acc()
    acc.add_contact('f', 'other', P, 0.5, 0.01, True)
    assert acc.pop_dirty() == {'f'}
    assert acc.pop_dirty() == set()
    acc.reset()
    assert acc.damage('f')['total'] == 0
    assert acc.vertex_damage('f').max() == 0
    assert acc.pop_dirty() == {'f'}


def test_load_config_overrides(tmp_path):
    p = tmp_path / 'd.yaml'
    p.write_text('f_grip_n: 3.0\n')
    cfg = load_config(str(p))
    assert cfg.f_grip_n == 3.0
    assert cfg.k_grip == DamageConfig().k_grip
