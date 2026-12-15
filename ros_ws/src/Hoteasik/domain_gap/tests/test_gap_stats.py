"""gap_stats 단위 테스트 (pytest 없이 `python tests/test_gap_stats.py`)."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parents[1] / "ml" / "tests"))

import numpy as np  # noqa: E402
from _helpers import run_all  # noqa: E402

from gap_stats import (MARGIN, METRICS, ap50, bootstrap_delta, cluster_of, group,  # noqa: E402
                       permutation_p, rates, tp_flags, verdict)


def test_rates_match_evaluate_formula():
    cm = np.array([[8, 1, 1], [2, 5, 3], [1, 2, 0]])
    r = rates(cm)
    assert abs(r["miss_rate"] - 2 / 10) < 1e-9
    assert abs(r["false_harvest_rate"] - 2 / 11) < 1e-9


def test_rates_empty_is_nan():
    r = rates(np.zeros((3, 3), int))
    assert np.isnan(r["miss_rate"]) and np.isnan(r["false_harvest_rate"])


def test_zero_gt_image_adds_nothing_to_miss_denominator():
    a = {"x": np.array([[4, 0, 1], [0, 0, 0], [0, 0, 0]]), "empty": np.zeros((3, 3), int)}
    assert abs(rates(sum(a.values()))["miss_rate"] - 0.2) < 1e-9


def test_cluster_of():
    assert cluster_of("sim_s10_t3_00_v3") == "sim_s10_t3_00"
    assert cluster_of("imanlab_00006") == "imanlab_00006"


def test_group_sums_by_cluster():
    one = np.ones((3, 3), int)
    g = group({"sim_a_v0": one, "sim_a_v1": one, "sim_b_v0": one})
    assert set(g) == {"sim_a", "sim_b"} and g["sim_a"].sum() == 18


def test_bootstrap_identical_domains_ci_contains_zero():
    rng = np.random.default_rng(1)

    def mk():
        return {f"c{i}": np.array([[rng.integers(5, 10), rng.integers(0, 3), rng.integers(0, 3)],
                                   [rng.integers(0, 2), 5, 1], [rng.integers(0, 2), 1, 0]]) for i in range(30)}
    d = mk()
    ci = bootstrap_delta(d, dict(d), n_boot=500)
    for m in METRICS:
        assert ci[m]["lo"] <= 0 <= ci[m]["hi"]


def test_bootstrap_clear_gap_detected():
    real = {f"r{i}": np.array([[9, 0, 1], [0, 5, 0], [0, 0, 0]]) for i in range(30)}
    sim = {f"s{i}": np.array([[4, 0, 6], [0, 5, 0], [0, 0, 0]]) for i in range(30)}
    ci = bootstrap_delta(sim, real, n_boot=500)
    assert ci["miss_rate"]["lo"] > MARGIN
    assert abs(ci["miss_rate"]["delta"] - 0.5) < 1e-9


def test_bootstrap_counts_nan_samples():
    real = {f"r{i}": np.array([[9, 0, 1], [0, 5, 0], [0, 0, 0]]) for i in range(10)}
    sim = {"only_miss": np.array([[0, 0, 3], [0, 0, 0], [0, 0, 0]])}  # 예측 ripe 0 → 오수확률 nan
    ci = bootstrap_delta(sim, real, n_boot=200)
    assert ci["false_harvest_rate"]["n_nan"] == 200


def test_permutation_same_distribution_p_large():
    d = {f"c{i}": np.array([[8, 1, 1], [1, 5, 1], [1, 1, 0]]) for i in range(20)}
    assert permutation_p(d, {f"x{k}": v for k, v in d.items()}, "miss_rate", n_perm=300) > 0.5


def test_permutation_clear_gap_p_small():
    real = {f"r{i}": np.array([[9, 0, 1], [0, 5, 0], [0, 0, 0]]) for i in range(20)}
    sim = {f"s{i}": np.array([[4, 0, 6], [0, 5, 0], [0, 0, 0]]) for i in range(20)}
    assert permutation_p(sim, real, "miss_rate", n_perm=300) < 0.01


def test_verdict_rules():
    def ci(lo, hi):
        return {m: {"lo": lo, "hi": hi} for m in METRICS}
    assert verdict(ci(0.12, 0.3), 0.0) == "different"
    assert verdict(ci(-0.05, 0.08), 0.0) == "practically_same"
    assert verdict(ci(-0.3, -0.1), 0.0) == "practically_same"   # 시뮬이 더 나음
    assert verdict(ci(0.02, 0.2), 0.0) == "inconclusive"
    assert verdict(ci(-0.05, 0.08), 0.15) == "different"


def test_tp_flags_greedy_by_conf():
    gt = np.array([[0, 0, 10, 10], [20, 20, 30, 30]], float)
    pr = np.array([[0, 0, 10, 10], [1, 1, 10, 10], [50, 50, 60, 60]], float)
    flags = tp_flags(gt, pr, np.array([0.5, 0.9, 0.7]))
    assert flags.tolist() == [False, True, False]   # conf 0.9 가 먼저 gt0 을 가져감, 0.5 는 중복


def test_tp_flags_no_gt():
    assert tp_flags(np.zeros((0, 4)), np.array([[0, 0, 1, 1]], float), np.array([0.9])).tolist() == [False]


def test_ap50_perfect_and_half():
    assert abs(ap50([(0.9, True), (0.8, True)], 2) - 1.0) < 1e-9
    assert abs(ap50([(0.9, True)], 2) - 0.5) < 1e-9
    # TP, FP, TP: 정밀도 포락선 1.0 (재현율 0~0.5), 2/3 (0.5~1.0) → 0.5 + 1/3
    assert abs(ap50([(0.9, True), (0.8, False), (0.7, True)], 2) - (0.5 + 1 / 3)) < 1e-9


def test_ap50_no_gt_is_nan():
    assert np.isnan(ap50([(0.9, False)], 0))


if __name__ == "__main__":
    run_all(globals())
