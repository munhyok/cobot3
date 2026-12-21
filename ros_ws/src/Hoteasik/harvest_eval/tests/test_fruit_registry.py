"""fruit_registry 단위 테스트: `python3 -m pytest tests -v`"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from fruit_registry import fruit_id, ripe_lookup  # noqa: E402

REPO = Path(__file__).resolve().parents[5]


def test_fruit_id():
    p = '/World/Farm/Row_00/PlantsV2/Plant_00000/Strawberry/Plant/Variant/Truss_0/Fruit_1'
    assert fruit_id(p) == 'Row_00/Plant_00000/Truss_0/Fruit_1'


def test_fruit_id_fallback_keeps_path():
    assert fruit_id('/World/StrawberryPlant/Plant/Variant/Truss_2/Fruit_0') == 'Truss_2/Fruit_0'


def test_ripe_lookup():
    m = ripe_lookup(str(REPO / 'world/strawberries/berries.json'))
    assert m['berry_000.usd'][0] is True
    assert m['berry_000.usd'][1] == pytest.approx(0.941)
    assert m['berry_001.usd'][0] is False
