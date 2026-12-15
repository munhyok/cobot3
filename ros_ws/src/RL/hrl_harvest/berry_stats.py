"""품종 실측 분포 -> 랜덤화 범위 (p5, p95)."""
import json
from pathlib import Path

import numpy as np
import yaml


def _range(values) -> tuple:
    p5, p95 = np.percentile(np.asarray(values, dtype=float), [5, 95])
    return (round(float(p5), 5), round(float(p95), 5))


def fruit_stats(berries_json: Path) -> dict:
    berries = json.loads(Path(berries_json).read_text())["berries"]
    return {
        "length": _range([b["length"] for b in berries]),
        "radius": _range([b["mean_radius"] for b in berries]),
    }


def stem_stats(lengths, tilts_deg) -> dict:
    """줄기 길이 [m]·기울기 [deg] 표본 -> {"length": (p5, p95), "tilt_deg": (p5, p95)}."""
    return {"length": _range(lengths), "tilt_deg": _range(tilts_deg)}


def write_stats(stats: dict, out: Path, section: str = "fruit") -> None:
    """stats 를 out 의 section 키에 쓴다. 다른 키는 그대로 둔다."""
    out = Path(out)
    data = {}
    if out.exists():
        data = yaml.safe_load(out.read_text()) or {}
    data[section] = {k: [float(v[0]), float(v[1])] for k, v in stats.items()}
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(yaml.safe_dump(data, sort_keys=False))
