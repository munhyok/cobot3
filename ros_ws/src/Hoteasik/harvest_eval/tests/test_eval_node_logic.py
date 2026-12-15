"""harvest_eval_node 의 ROS 없이 되는 부분 + 요약 줄: `python3 -m pytest tests -v`"""
import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from damage_model import DamageConfig  # noqa: E402
from harvest_eval_node import parse_fruit_states  # noqa: E402
from metrics import summarize, summary_line  # noqa: E402

REC = {'id': 'Row_00/Plant_00000/Truss_0/Fruit_1', 'prim': '/W/F1', 'berry_file': 'berry_000.usd',
       'ripe': True, 'ripeness': 0.94, 'state': 'cut', 'damage': 0.12, 'damage_grip': 0.12,
       'damage_impact': 0.0, 'cut_time': 3.2}


def test_parse_ok():
    t, z, f = parse_fruit_states(json.dumps({'sim_time': 1.5, 'zones': ['aisle0_z1'], 'fruits': [REC]}))
    assert t == 1.5 and z == ['aisle0_z1'] and f[0]['id'] == REC['id']


def test_parse_bad():
    with pytest.raises(ValueError):
        parse_fruit_states('{not json')
    with pytest.raises(ValueError):
        parse_fruit_states(json.dumps({'sim_time': 1.0}))


def test_summary_line_format():
    line = summary_line(summarize([REC], DamageConfig()))
    assert line.startswith('익은 딸기 수확 1/1 (100.0%) | 오절단 0 | 낙하 0 | 멍 평균 0.12 최대 0.12')


def test_summary_line_empty():
    assert '수확 0/0 (-)' in summary_line(summarize([], DamageConfig()))
