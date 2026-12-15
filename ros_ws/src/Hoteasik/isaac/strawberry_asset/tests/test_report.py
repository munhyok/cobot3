"""color_calib/report.table_rows (numpy 만)."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "color_calib"))
import report  # noqa: E402


def _meas(ripe, red, hue, sat, val, n=200, seed=0):
    rng = np.random.default_rng(seed)
    return [{"ripe": str(int(ripe)), "red": str(red + rng.normal(0, 0.01)), "hue_signed": str(hue + rng.normal(0, 3)),
             "sat": str(sat + rng.normal(0, 10)), "val": str(val + rng.normal(0, 10))} for _ in range(n)]


def test_table_rows_flags_far():
    rng = np.random.default_rng(1)
    target = {"ripe": {"red": rng.normal(0.95, 0.01, 300), "hue": rng.normal(5, 3, 300),
                       "sat": rng.normal(220, 10, 300), "val": rng.normal(120, 10, 300)},
              "unripe": {"red": rng.normal(0.1, 0.01, 300), "hue": rng.normal(40, 3, 300),
                         "sat": rng.normal(160, 10, 300), "val": rng.normal(130, 10, 300)}}
    meas = _meas(True, 0.95, 5, 220, 120) + _meas(False, 0.1, 90, 160, 130)  # unripe 색상만 크게 다름
    rows = {(r["class"], r["feature"]): r for r in report.table_rows(meas, target)}
    assert rows[("ripe", "hue")]["verdict"] == "가깝다"
    assert rows[("unripe", "hue")]["verdict"] == "다르다"
    assert rows[("unripe", "sat")]["verdict"] == "가깝다"


def test_report_position_rows():
    pos = {"ripe": {"median": np.zeros((10, 4)).tolist(), "q1": (-np.ones((10, 4))).tolist(), "q3": np.ones((10, 4)).tolist()}}
    meas = [{"ripe": "True", **{f"pos_{b}_{f}": str(0.0 if b != 7 else 1.0) for b in range(10) for f in ("red", "hue", "sat", "val")}}
            for _ in range(20)]
    rows = {r["feature"]: r for r in report.position_rows(meas, pos)}
    assert rows["red"]["worst_bin"] == 7 and rows["red"]["verdict"] == "다르다"  # |1−0|/max(2, 0.1) = 0.5
    assert abs(rows["red"]["stat"] - 0.5) < 1e-9
