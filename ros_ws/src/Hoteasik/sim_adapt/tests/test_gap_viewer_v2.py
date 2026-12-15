"""gap_viewer_v2 테스트: QT_QPA_PLATFORM=offscreen /usr/bin/python3 tests/test_gap_viewer_v2.py"""
import csv
import json
import os
import sys
from pathlib import Path

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ml" / "tests"))

from _helpers import run_all  # noqa: E402

import gap_viewer_v2 as gv  # noqa: E402

BOX = [100, 100, 160, 180]


def _ci():
    return {m: {"delta": 0.1, "lo": 0.0, "hi": 0.2, "n_nan": 0} for m in ("miss_rate", "false_harvest_rate")}


def _make_run(root: Path, name: str, kind="v2") -> Path:
    d = root / name
    d.mkdir(parents=True)
    r = {"miss_rate": 0.1, "false_harvest_rate": 0.02, "ripe_ap50": None, "n_images": 1, "n_clusters": 1}
    s = {"real": r, "sim": r, "ci": _ci(), "p": {"miss_rate": 0.5, "false_harvest_rate": 0.5}, "ap50_drop": None,
         "verdict": "inconclusive", "focus_bin": {"real": r, "sim": r},
         "model": {"name": "B", "kind": kind, "mode": "export", "weights": "/b.pt"}}
    (d / "summary.json").write_text(json.dumps(s))
    with open(d / "per_image.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["domain", "stem", "cluster", *"abcdefghi"])
        w.writerow(["sim", "sim_x_v0", "sim_x", 0, 0, 1, 0, 0, 0, 0, 0, 0])
        w.writerow(["real", "a", "a", 1, 0, 0, 0, 0, 0, 0, 0, 0])
    preds = {"sim_x_v0": {"domain": "sim", "image": "/none.jpg", "W": 640, "H": 480, "gt": [[2, *BOX]], "pred": []},
             "a": {"domain": "real", "image": "/none.jpg", "W": 640, "H": 480, "gt": [[6, *BOX]],
                   "pred": [[1 if kind == "v1" else 6, 0.9, *BOX]]}}
    (d / "predictions.json").write_text(json.dumps(preds))
    cm = [[0] * 8 for _ in range(8)]
    cm[2][7] = 1
    (d / "stage_confusion.json").write_text(json.dumps({"real": cm, "sim": cm} if kind == "v2" else {}))
    return d


def test_load_run_v2(tmp):
    d = _make_run(tmp, "B_export_20261215_1200")
    run = gv.load_run(d)
    assert len(run["stages"]["sim"]) == 8 and run["summary"]["model"]["kind"] == "v2"
    assert gv.stage_tab_text(run) is None
    assert gv.list_runs(tmp) == [d]


def test_stage_tab_v1(tmp):
    run = gv.load_run(_make_run(tmp, "A_domestic_1", kind="v1"))
    assert run["stages"] == {} and gv.stage_tab_text(run) == "v1 모델 — 단계 없음"
    d = _make_run(tmp, "old")
    (d / "stage_confusion.json").unlink()
    assert gv.stage_tab_text(gv.load_run(d)) == "단계 혼동 없음 (stage_confusion.json 없음)"


def test_labels():
    assert all("ripe" not in label for _, label in gv.ISSUES)
    assert gv.class_label("v2", 2) == "c70" and gv.class_label("v1", 0) == "ripe"
    assert gv.DEFAULT_ROOT.name == "domain_gap_v2"
    rows, rec = gv.stage_table([[3, 0, 0, 0, 0, 0, 0, 1]] + [[0] * 8 for _ in range(7)])
    assert rec[0] == 0.75 and rec[1] is None and rows[7][0] == "배경"


def test_window_offscreen(tmp):
    from PyQt5.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])
    _make_run(tmp, "B_export_20261215_1200")
    _make_run(tmp, "A_domestic_20261215_1100", kind="v1")
    w = gv.Viewer(tmp)
    assert "B" in w.windowTitle() or "B" in w.model_label.text()
    w.stage_domain.setCurrentIndex(1)
    assert w.stage_table_w.rowCount() == 8
    w.run_box.setCurrentIndex(1)  # v1
    assert w.stage_table_w.rowCount() == 0
    w.domain_box.setCurrentText("real")
    w.show_stem("a")
    app.processEvents()


if __name__ == "__main__":
    run_all(globals())
