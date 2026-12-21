"""compare_v2 단위 테스트 (ml .venv, 모델 없이): `python tests/test_compare_v2.py`."""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
for p in (HERE.parent, HERE.parents[1] / "ml" / "tests", HERE.parents[1] / "ripeness_v2"):
    sys.path.insert(0, str(p))

from _helpers import run_all  # noqa: E402

from compare_v2 import image_cm, summarize, write_all  # noqa: E402
from stages import target_map  # noqa: E402

BOX = [100, 100, 160, 180]


def _v(gt, pred, image="a.jpg"):
    return {"W": 640, "H": 480, "image": image, "gt": gt, "pred": pred}


def test_image_cm_modes():
    v = _v([[2, *BOX]], [[1, 0.9, *BOX]])  # c70 → c80
    dom, exp = target_map("v2", "domestic"), target_map("v2", "export")
    assert image_cm(v, dom, dom)[1, 0] == 1   # 내수: 비대상을 대상으로 = 오절단
    assert image_cm(v, exp, exp)[0, 0] == 1   # 수출: 둘 다 대상
    assert image_cm(_v([[0, *BOX]], [[0, 0.3, *BOX]]), dom, dom)[0, 2] == 1  # conf 0.5 미만 = 놓침


def test_v1_no_stage_confusion():
    per = {"real": {"a": _v([[0, *BOX]], [[0, 0.9, *BOX]])},
           "sim": {"sim_x_v0": _v([[0, *BOX]], [], "b.jpg")}}
    s = summarize(per, "v1", "domestic", n_boot=20, seed=0)
    assert s["stage_confusion"] == {}
    assert s["sim"]["miss_rate"] == 1.0 and s["real"]["miss_rate"] == 0.0
    assert s["verdict"] in ("different", "practically_same", "inconclusive")


def test_v2_writes_files(tmp):
    per = {"real": {"a": _v([[2, *BOX]], [[2, 0.9, *BOX]]), "b": _v([[6, *BOX]], [[6, 0.8, *BOX]])},
           "sim": {"sim_x_v0": _v([[1, *BOX]], [[2, 0.9, *BOX]]), "sim_y_v0": _v([[0, *BOX]], [[0, 0.9, *BOX]])}}
    s = summarize(per, "v2", "export", n_boot=20, seed=0)
    s["model"] = {"name": "B", "kind": "v2", "mode": "export", "weights": "/b.pt"}
    write_all(tmp, s, per)
    for f in ("summary.json", "per_image.csv", "predictions.json", "report.md", "stage_confusion.json"):
        assert (tmp / f).exists(), f
    sc = json.loads((tmp / "stage_confusion.json").read_text())
    assert len(sc["real"]) == 8 and len(sc["real"][0]) == 8 and sc["sim"][1][2] == 1
    pred = json.loads((tmp / "predictions.json").read_text())
    assert pred["sim_x_v0"]["gt"][0][0] == 1 and pred["sim_x_v0"]["domain"] == "sim"  # 원래 단계 번호
    summ = json.loads((tmp / "summary.json").read_text())
    assert summ["model"]["mode"] == "export" and summ["real"]["ripe_ap50"] is None
    assert "수출" in (tmp / "report.md").read_text()


def test_default_weights_and_name():
    from compare_v2 import DEFAULT_WEIGHTS, result_name
    assert DEFAULT_WEIGHTS == Path.home() / "strawberry_ml" / "models" / "v2" / "best.pt"
    assert result_name(DEFAULT_WEIGHTS) == "v2"
    assert result_name(Path("/r/train/v2_B_seed0/weights/best.pt")) == "v2_B_seed0"
    assert result_name(Path("/x/other.pt")) == "other"

if __name__ == "__main__":
    run_all(globals())
