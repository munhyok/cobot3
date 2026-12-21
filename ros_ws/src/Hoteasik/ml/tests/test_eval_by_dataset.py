"""데이터셋별 오수확률·누락률 (imanlab 라벨 오류가 전체 지표를 흐리는지 나눠 보기)."""
import _helpers
from _helpers import run_all

import math

import numpy as np

from evaluate import DS_COLS, by_dataset_columns, dataset_of


def test_dataset_of_from_id():
    assert dataset_of("/x/s2/images/test/imanlab_00006.png") == "imanlab"
    assert dataset_of("luke_00012.jpg") == "luke"


def test_columns_fixed_and_nan_when_absent():
    cm = np.zeros((3, 3), dtype=int)
    cm[0, 0], cm[1, 0], cm[0, 2] = 8, 2, 2  # ripe→ripe 8, unripe→ripe 2, ripe 놓침 2
    cols = by_dataset_columns({"imanlab": cm})
    assert list(cols) == [f"{m}_{d}" for d in DS_COLS for m in ("false_harvest_rate", "miss_rate")]
    assert abs(cols["false_harvest_rate_imanlab"] - 0.2) < 1e-9 and abs(cols["miss_rate_imanlab"] - 0.2) < 1e-9
    assert math.isnan(cols["false_harvest_rate_luke"])


if __name__ == "__main__":
    run_all(globals())
