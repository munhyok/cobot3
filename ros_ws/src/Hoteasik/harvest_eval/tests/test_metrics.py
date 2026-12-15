"""metrics 단위 테스트: `python3 -m pytest tests -v`"""
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from damage_model import DamageConfig  # noqa: E402
from metrics import classify_outcome, damage_grade, summarize, write_fruit_csv, write_summary_json  # noqa: E402

_N = [0]


def _f(ripe, state, damage):
    _N[0] += 1
    return {'id': f'R/P/Truss_0/Fruit_{_N[0]}', 'prim': f'/W/Fruit_{_N[0]}', 'berry_file': 'berry_000.usd',
            'ripe': ripe, 'ripeness': None if ripe is None else (0.9 if ripe else 0.3), 'state': state,
            'damage': damage, 'damage_grip': damage, 'damage_impact': 0.0,
            'cut_time': None if state == 'uncut' else 1.0}


def test_outcome_order():
    c = DamageConfig()
    assert classify_outcome(False, None, 1.0, None, False, c) == 'uncut'
    assert classify_outcome(True, 1.0, 0.80, 0.01, True, c) == 'cut_dropped'   # 0.20 m 낙하가 우선
    assert classify_outcome(True, 1.0, 0.95, 0.03, False, c) == 'cut_held'
    assert classify_outcome(True, 1.0, 0.95, None, True, c) == 'cut_held'
    assert classify_outcome(True, 1.0, 0.95, 0.20, False, c) == 'cut'


def test_damage_grade():
    c = DamageConfig()
    assert [damage_grade(x, c) for x in (0.0, 0.1, 0.49, 0.5)] == ['none', 'light', 'light', 'severe']


def test_summary_counts():
    s = summarize([_f(True, 'cut', 0.3), _f(True, 'uncut', 0.0), _f(False, 'cut_dropped', 0.6),
                   _f(False, 'uncut', 0.05)], DamageConfig())
    assert (s['ripe_total'], s['ripe_cut'], s['unripe_cut'], s['dropped']) == (2, 1, 1, 1)
    assert s['ripe_harvest_rate'] == 0.5
    assert s['neighbor_damaged'] == 1
    assert s['grade_counts'] == {'none': 0, 'light': 1, 'severe': 1}
    assert s['cut_damage_max'] == 0.6


def test_summary_no_ripe_is_none():
    s = summarize([_f(False, 'uncut', 0)], DamageConfig())
    assert s['ripe_harvest_rate'] is None
    assert s['cut_damage_mean'] is None


def test_unknown_ripeness_excluded():
    s = summarize([_f(None, 'cut', 0)], DamageConfig())
    assert s['ripe_total'] == 0 and s['unripe_cut'] == 0 and s['unknown_ripeness'] == 1


def test_writers_roundtrip(tmp_path):
    fr = [_f(True, 'cut', 0.3)]
    write_fruit_csv(str(tmp_path / 'a.csv'), fr)
    with open(tmp_path / 'a.csv', encoding='utf-8') as f:
        assert list(csv.DictReader(f))[0]['state'] == 'cut'
    write_summary_json(str(tmp_path / 'a.json'), summarize(fr, DamageConfig()), {'zones': ['aisle0_z1']})
    with open(tmp_path / 'a.json', encoding='utf-8') as f:
        assert json.load(f)['meta']['zones'] == ['aisle0_z1']
