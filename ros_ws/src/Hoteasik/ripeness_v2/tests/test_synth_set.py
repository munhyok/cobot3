"""synth_set 단위 테스트 (ml .venv)."""
from _common import run_all

import stages as st
import synth_set as ss


def test_stratified_counts():
    b = st.ripeness_bounds()
    r = ss.stratified_ripeness(b, n_per=15, seed=0)
    stages = [st.stage_of_ripeness(x, b) for x in r]
    assert len(r) == 105 and [stages.count(k) for k in range(7)] == [15] * 7
    assert sum(1 for x in r if x <= 0.45) == 7


if __name__ == "__main__":
    run_all(globals())
