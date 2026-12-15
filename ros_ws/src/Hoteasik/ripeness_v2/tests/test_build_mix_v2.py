"""build_mix_v2 단위 테스트 (ml .venv)."""
from _common import raises, run_all, tmpdir

from build_mix import mix_lists
from build_mix_v2 import CANDIDATES_V2, write_candidate_v2

REAL = [f"/d/s2_v2/images/train/imanlab_{i:05d}.png" for i in range(10)]
SYN = [f"/d/sim_synth_v2/images/train/syn_train_{i:04d}_00.png" for i in range(30)]


def test_R_is_real_only_and_yaml_has_7_names():
    train = mix_lists(REAL, SYN, *CANDIDATES_V2["R"], seed=0)
    assert train == sorted(REAL)
    y = write_candidate_v2(tmpdir(), "R", train, ["/v/a.png"]).read_text()
    assert "6: u40" in y and "1: c80" in y and "kpt_shape: [3, 3]" in y


def test_C2_ratio():
    assert len(mix_lists(REAL, SYN, *CANDIDATES_V2["C2"], seed=0)) == 10 + 20


def test_test_images_rejected():
    with raises(ValueError, "시험"):
        mix_lists(REAL + ["/d/s2_v2/images/test/imanlab_00009.png"], SYN, 1, 1, seed=0)


if __name__ == "__main__":
    run_all(globals())
