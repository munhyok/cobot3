"""select_model 단위 테스트 (ml .venv)."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ml" / "tests"))

from _helpers import run_all  # noqa: E402

from select_model import rank  # noqa: E402


def _r(name, mr, ms, pr=0.9, ps=0.9):
    return {"name": name, "real": {"miss_rate": mr, "pose_map50": pr}, "sim": {"miss_rate": ms, "pose_map50": ps}}


def test_rank_by_worse_domain_miss_rate():
    out = rank([_r("A", 0.11, 0.93), _r("B", 0.40, 0.10), _r("C1", 0.12, 0.15)])
    assert [r["name"] for r in out] == ["C1", "B", "A"]
    assert out[0]["worst_miss_rate"] == 0.15


def test_tie_broken_by_worse_pose_map():
    out = rank([_r("X", 0.2, 0.1, 0.5, 0.9), _r("Y", 0.1, 0.2, 0.8, 0.7)])
    assert [r["name"] for r in out] == ["Y", "X"]


def test_nan_goes_last():
    out = rank([_r("N", float("nan"), 0.1), _r("G", 0.3, 0.3)])
    assert [r["name"] for r in out] == ["G", "N"]


if __name__ == "__main__":
    run_all(globals())
