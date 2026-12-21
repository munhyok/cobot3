"""열매 식별자와 익음 정답 (pxr 없이 테스트 가능한 부분)."""
from __future__ import annotations

import json
import re
from pathlib import Path

_ROW = re.compile(r'/(Row_[^/]+)/')
_PLANT = re.compile(r'/(Plant_\d+)/')
_FRUIT = re.compile(r'/(Truss_[^/]+/Fruit_[^/]+)$')


def fruit_id(slot_path: str) -> str:
    """'.../Row_00/PlantsV2/Plant_00000/.../Truss_0/Fruit_1' -> 'Row_00/Plant_00000/Truss_0/Fruit_1'.
    Row·Plant 이 없으면 'Truss_k/Fruit_j' 만."""
    parts = [m.group(1) for m in (_ROW.search(slot_path), _PLANT.search(slot_path)) if m]
    m = _FRUIT.search(slot_path.rstrip('/'))
    parts.append(m.group(1) if m else slot_path.rstrip('/').rsplit('/', 1)[-1])
    return '/'.join(parts)


def ripe_lookup(berries_json: str) -> dict:
    """berries.json -> {'berry_014.usd': (ripe, ripeness)}."""
    data = json.loads(Path(berries_json).read_text(encoding='utf-8'))
    return {b['file']: (bool(b['ripe']), float(b['ripeness'])) for b in data['berries']}
