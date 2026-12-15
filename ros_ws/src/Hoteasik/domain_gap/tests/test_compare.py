"""compare.py 의 모델 없이 되는 부분 테스트 (pytest 없이 `python tests/test_compare.py`)."""
import csv
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ml" / "tests"))

import numpy as np  # noqa: E402
from _helpers import run_all  # noqa: E402

from compare import write_outputs, write_predictions  # noqa: E402
from gap_stats import METRICS  # noqa: E402


def _summary(verdict="different"):
    return {"real": {"miss_rate": 0.14, "false_harvest_rate": 0.03, "ripe_ap50": 0.93, "n_images": 10, "n_clusters": 10},
            "sim": {"miss_rate": 0.35, "false_harvest_rate": 0.08, "ripe_ap50": 0.70, "n_images": 16, "n_clusters": 2},
            "ci": {m: {"delta": 0.2, "lo": 0.12, "hi": 0.3, "n_nan": 0} for m in METRICS},
            "p": {m: 0.01 for m in METRICS}, "ap50_drop": 0.23, "verdict": verdict,
            "focus_bin": {"real": {"miss_rate": 0.3, "false_harvest_rate": 0.04},
                          "sim": {"miss_rate": float("nan"), "false_harvest_rate": 0.1}},
            "args": {"weights": "best.pt"}}


def test_write_outputs_makes_files(tmp):
    rows = [{"domain": "sim", "stem": "sim_a_v0", "cluster": "sim_a", "cm": np.eye(3, dtype=int)}]
    write_outputs(tmp, _summary(), rows, [0.9, 0.6], [0.4, 0.3])
    for f in ("summary.json", "per_image.csv", "report.md", "conf_hist.png"):
        assert (tmp / f).exists(), f
    assert "different" in (tmp / "report.md").read_text()


def test_summary_json_handles_nan(tmp):
    write_outputs(tmp, _summary(), [], [], [])
    s = json.loads((tmp / "summary.json").read_text())
    assert s["focus_bin"]["sim"]["miss_rate"] is None


def test_per_image_csv_has_nine_cells(tmp):
    cm = np.arange(9).reshape(3, 3)
    write_outputs(tmp, _summary(), [{"domain": "real", "stem": "imanlab_1", "cluster": "imanlab_1", "cm": cm}], [0.5], [])
    with open(tmp / "per_image.csv") as f:
        row = list(csv.DictReader(f))[0]
    assert [int(row[k]) for k in "abcdefghi"] == list(range(9))
    assert row["domain"] == "real" and row["cluster"] == "imanlab_1"


def test_write_predictions_roundtrip(tmp):
    per = {"real": {"imanlab_1": {"image": "/x/imanlab_1.png", "W": 640, "H": 480,
                                  "gt": [[0, 1.0, 2.0, 30.0, 40.0]], "pred": [[0, 0.91, 1.5, 2.5, 29.0, 41.0]],
                                  "cm": np.eye(3, dtype=int), "confs": [0.91]}},
           "sim": {"sim_a_v0": {"image": "/y/sim_a_v0.png", "W": 640, "H": 640, "gt": [], "pred": [],
                                "cm": np.zeros((3, 3), int), "confs": []}}}
    write_predictions(tmp, per)
    d = json.loads((tmp / "predictions.json").read_text())
    assert d["imanlab_1"]["domain"] == "real" and d["sim_a_v0"]["domain"] == "sim"
    assert d["imanlab_1"]["pred"][0][1] == 0.91 and d["imanlab_1"]["H"] == 480
    assert "cm" not in d["imanlab_1"] and "confs" not in d["imanlab_1"]


if __name__ == "__main__":
    run_all(globals())
