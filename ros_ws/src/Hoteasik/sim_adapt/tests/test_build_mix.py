"""build_mix 단위 테스트 (ml .venv)."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ml" / "tests"))

from _helpers import run_all  # noqa: E402

from build_mix import CANDIDATES, mix_lists, write_candidate  # noqa: E402

REAL = [f"/d/s2/images/train/imanlab_{i:05d}.png" for i in range(10)]
SYN = [f"/d/sim_synth/images/train/syn_train_{i:04d}_00.png" for i in range(30)]


def test_candidates_defined():
    assert CANDIDATES == {"B": (0, 1), "C1": (1, 1), "C2": (1, 2)}


def test_ratio_and_real_kept():
    out = mix_lists(REAL, SYN, real_weight=1, synth_per_real=2, seed=0)
    assert sum("/s2/" in p for p in out) == 10 and sum("syn_" in p for p in out) == 20


def test_synth_only_and_cap():
    assert len(mix_lists(REAL, SYN, 0, 1, 0)) == 30          # B: 합성 전부
    assert sum("syn_" in p for p in mix_lists(REAL, SYN[:5], 1, 2, 0)) == 5  # 모자라면 있는 만큼


def test_privacy_exclusion():
    out = mix_lists(REAL, SYN, 1, 1, 0, exclude={REAL[0]})
    assert REAL[0] not in out and sum("/s2/" in p for p in out) == 9


def test_rejects_operational_test_images():
    bad = SYN + ["/d/sim_greenhouse/images/test/sim_aisle0_z1_left_v0.png"]
    try:
        mix_lists(REAL, bad, 1, 1, 0)
    except ValueError as e:
        assert "sim_aisle0" in str(e)
    else:
        raise AssertionError("운용 시험 이미지가 학습에 들어감")


def test_write_candidate_yaml(tmp):
    y = write_candidate(tmp, "C1", REAL[:2] + SYN[:2], ["/v/a.png"])
    text = y.read_text()
    assert "kpt_shape: [3, 3]" in text and "train: " in text and "0: ripe" in text
    assert (tmp / "C1_train.txt").read_text().count("\n") == 4


if __name__ == "__main__":
    run_all(globals())
