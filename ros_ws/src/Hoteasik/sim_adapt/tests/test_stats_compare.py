"""stats_compare 단위 테스트 (ml .venv)."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ml" / "tests"))

import numpy as np  # noqa: E402
from _helpers import run_all  # noqa: E402

from stats_compare import compare_features  # noqa: E402


def test_same_distribution_not_rejected():
    rng = np.random.default_rng(0)
    real = {"box_side640": list(rng.normal(80, 30, 2000))}
    syn = {"box_side640": list(rng.normal(80, 30, 2000))}
    (row,) = compare_features(real, syn, features=("box_side640",))
    assert row["p"] > 0.05 and row["w_over_iqr"] < 0.1


def test_shifted_distribution_rejected():
    rng = np.random.default_rng(0)
    real = {"box_side640": list(rng.normal(80, 30, 2000))}
    syn = {"box_side640": list(rng.normal(25, 8, 2000))}
    (row,) = compare_features(real, syn, features=("box_side640",))
    assert row["p"] < 1e-6 and row["w_over_iqr"] > 1 and row["med_synth"] < row["med_real"]


def test_missing_feature_gives_nan_row():
    (row,) = compare_features({"axis_deg": [1, 2, 3]}, {}, features=("axis_deg",))
    assert row["n_synth"] == 0 and np.isnan(row["p"])


if __name__ == "__main__":
    run_all(globals())
