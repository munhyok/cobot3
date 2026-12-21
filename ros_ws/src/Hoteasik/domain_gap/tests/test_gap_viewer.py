"""gap_viewer.py 테스트: 시스템 python + PyQt5, 화면 없이 (`/usr/bin/python3 tests/test_gap_viewer.py`)."""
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

from gap_viewer import cluster_rates, filter_stems, image_issues, list_runs, load_run  # noqa: E402

METRICS = ("miss_rate", "false_harvest_rate")


def _make_run(root: Path, name: str, with_preds: bool = True) -> Path:
    run = root / name
    run.mkdir(parents=True)
    summary = {"real": {"miss_rate": 0.11, "false_harvest_rate": 0.025, "ripe_ap50": 0.93, "n_images": 2, "n_clusters": 2},
               "sim": {"miss_rate": 0.7, "false_harvest_rate": 0.0, "ripe_ap50": 0.73, "n_images": 3, "n_clusters": 2},
               "ci": {m: {"delta": 0.5, "lo": 0.4, "hi": 0.6, "n_nan": 0} for m in METRICS},
               "p": {m: 0.001 for m in METRICS}, "ap50_drop": 0.2, "verdict": "different",
               "focus_bin": {"real": {"miss_rate": 0.3, "false_harvest_rate": None},
                             "sim": {"miss_rate": 0.75, "false_harvest_rate": 0.0}}, "args": {}}
    (run / "summary.json").write_text(json.dumps(summary))
    rows = [("real", "imanlab_1", "imanlab_1", [3, 0, 0, 0, 1, 0, 0, 0, 0]),
            ("real", "luke_2", "luke_2", [1, 0, 0, 1, 0, 0, 1, 0, 0]),       # 오수확 + 배경→ripe
            ("sim", "sim_a_v0", "sim_a", [1, 0, 3, 0, 0, 0, 0, 0, 0]),      # 누락
            ("sim", "sim_a_v1", "sim_a", [2, 0, 2, 0, 0, 0, 0, 0, 0]),
            ("sim", "sim_b_v0", "sim_b", [4, 0, 0, 0, 2, 0, 0, 0, 0])]
    with open(run / "per_image.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["domain", "stem", "cluster", *"abcdefghi"])
        for d, s, c, cm in rows:
            w.writerow([d, s, c, *cm])
    if with_preds:
        preds = {s: {"domain": d, "image": str(root / f"{s}.png"), "W": 64, "H": 48,
                     "gt": [[0, 1, 2, 20, 30]], "pred": [[0, 0.9, 1, 2, 21, 31], [1, 0.3, 30, 5, 40, 20]]}
                 for d, s, _, _ in rows}
        (run / "predictions.json").write_text(json.dumps(preds))
    return run


def test_list_runs_newest_first(tmp):
    _make_run(tmp, "20261214_1228")
    _make_run(tmp, "20261214_1300")
    (tmp / "not_a_run").mkdir()
    assert [p.name for p in list_runs(tmp)] == ["20261214_1300", "20261214_1228"]


def test_load_run_reads_all(tmp):
    r = load_run(_make_run(tmp, "r"))
    assert r["summary"]["verdict"] == "different"
    assert len(r["rows"]) == 5 and r["rows"][2]["cm"] == [1, 0, 3, 0, 0, 0, 0, 0, 0]
    assert r["preds"]["sim_a_v0"]["W"] == 64


def test_load_run_without_predictions(tmp):
    r = load_run(_make_run(tmp, "r", with_preds=False))
    assert r["preds"] == {}


def test_image_issues():
    assert image_issues([3, 0, 0, 0, 1, 0, 0, 0, 0]) == set()
    assert image_issues([1, 0, 3, 0, 0, 0, 0, 0, 0]) == {"miss"}
    assert image_issues([1, 1, 0, 0, 0, 0, 0, 0, 0]) == {"miss"}
    assert image_issues([1, 0, 0, 1, 0, 0, 1, 0, 0]) == {"false_harvest", "bg_ripe"}


def test_filter_stems(tmp):
    rows = load_run(_make_run(tmp, "r"))["rows"]
    assert filter_stems(rows, "sim", "all") == ["sim_a_v0", "sim_a_v1", "sim_b_v0"]
    assert filter_stems(rows, "sim", "miss") == ["sim_a_v0", "sim_a_v1"]
    assert filter_stems(rows, "real", "false_harvest") == ["luke_2"]


def test_cluster_rates_sorted_by_miss(tmp):
    rows = load_run(_make_run(tmp, "r"))["rows"]
    t = cluster_rates(rows, "sim")
    assert [c for c, *_ in t] == ["sim_a", "sim_b"]
    c, n, miss, fh = t[0]
    assert n == 2 and abs(miss - 5 / 8) < 1e-9 and fh == 0.0


def test_viewer_smoke(tmp):
    from PyQt5.QtWidgets import QApplication
    from gap_viewer import Viewer
    _make_run(tmp, "20261214_1228")
    app = QApplication.instance() or QApplication([])
    v = Viewer(tmp)
    assert v.run_box.count() == 1
    v.domain_box.setCurrentText("sim")
    assert v.stem_list.count() == 3
    v.stem_list.setCurrentRow(0)          # 이미지 파일이 없어도 죽지 않아야 함
    v.issue_box.setCurrentIndex(1)        # 누락 있음
    assert v.stem_list.count() == 2
    v.close()
    app.processEvents()


if __name__ == "__main__":
    run_all(globals())
