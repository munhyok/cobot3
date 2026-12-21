from pathlib import Path

import yaml

from hrl_harvest.berry_stats import fruit_stats, write_stats

BERRIES = (Path(__file__).resolve().parents[4]
           / "world" / "strawberries_final_c" / "berries.json")


def test_fruit_stats_from_real_file():
    s = fruit_stats(BERRIES)
    lo, hi = s["length"]
    assert 0.02 < lo < hi < 0.07
    lo, hi = s["radius"]
    assert 0.008 < lo < hi < 0.03


def test_write_roundtrip(tmp_path):
    out = tmp_path / "berry_stats.yaml"
    out.write_text("stem:\n  length: [0.1, 0.2]\n")
    stats = {"length": (0.03, 0.05), "radius": (0.01, 0.02)}
    write_stats(stats, out)
    data = yaml.safe_load(out.read_text())
    assert data["fruit"] == {"length": [0.03, 0.05], "radius": [0.01, 0.02]}
    assert data["stem"] == {"length": [0.1, 0.2]}
