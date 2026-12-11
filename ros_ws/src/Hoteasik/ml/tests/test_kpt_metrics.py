"""Task 6: 키포인트 지표 값."""
import _helpers
from _helpers import run_all

import math

import numpy as np

from kpt_metrics import grasp2d, pair_errors, summarize

GT = np.array([[100, 60, 2], [100, 100, 2], [100, 140, 2]], float)  # L = 40
BOX_C = np.array([100, 120.0])


def test_grasp2d():
    assert np.allclose(grasp2d(GT), [100, 88])


def test_pair_errors_values():
    pr = GT.copy()
    pr[1, 0] = 103  # 꼭지 3 px 오른쪽
    e = pair_errors(GT, pr, BOX_C)
    assert abs(e["calyx"] - 0.075) < 1e-9 and e["tip"] == 0
    assert abs(e["axis_deg"] - math.degrees(math.atan(3 / 40))) < 1e-6
    assert abs(e["grasp_boxcenter"] - 32 / 40) < 1e-9


def test_summary_pck_and_nme():
    s = summarize([{"calyx": 0.05, "tip": 0.2, "axis_deg": 2, "grasp": 0.1, "grasp_boxcenter": 0.8},
                   {"calyx": 0.15, "tip": 0.0, "axis_deg": 4, "grasp": 0.3, "grasp_boxcenter": 0.6}])
    assert s["pck01_calyx"] == 0.5 and abs(s["nme_calyx"] - 0.1) < 1e-9 and s["axis_err_deg"] == 3 and s["n_kpt"] == 2


def test_summary_all_invisible_is_nan():
    gt = GT.copy()
    gt[:, 2] = 0  # Luke처럼 정답 키포인트 없음
    s = summarize([pair_errors(gt, GT, BOX_C)])
    assert math.isnan(s["pck01_calyx"]) and s["n_kpt"] == 0


def test_degenerate_pred_axis():
    pr = GT.copy()
    pr[2, :2] = pr[1, :2]  # 예측 꼭지 = 끝점
    e = pair_errors(GT, pr, BOX_C)
    assert math.isnan(e["axis_deg"]) and abs(e["tip"] - 1.0) < 1e-9


if __name__ == "__main__":
    run_all(globals())
