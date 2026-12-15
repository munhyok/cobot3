"""stage_world 의 순수 함수 테스트 (ml .venv, pxr 불필요)."""
from _common import raises, run_all

import stage_world as sw


def test_stage_probs_main_and_neighbors():
    p = sw.stage_probs(2, 0.7)  # c70 → c80 · c60 이웃
    assert abs(p[2] - 0.7) < 1e-9 and abs(p[1] - 0.15) < 1e-9 and abs(p[3] - 0.15) < 1e-9
    assert abs(sum(p) - 1) < 1e-9 and p[0] == p[4] == p[5] == p[6] == 0


def test_stage_probs_edges():
    p = sw.stage_probs(0, 0.7)  # c90 → 이웃은 c80 하나
    assert abs(p[0] - 0.7) < 1e-9 and abs(p[1] - 0.3) < 1e-9
    p = sw.stage_probs(5, 0.7)  # c40 → c50 · u40
    assert abs(p[4] - 0.15) < 1e-9 and abs(p[6] - 0.15) < 1e-9


def test_assign_stages_hits_weighted_target():
    units = [(f"v{i % 20}", f"r{i}") for i in range(90)]
    weights = {u: 1 + (i * 7) % 13 for i, u in enumerate(units)}  # 자리 수 × 열매 수처럼 들쭉날쭉
    p = sw.stage_probs(3, 0.7)
    st = sw.assign_stages(units, weights, p, seed=0)
    tot = sum(weights.values())
    share = {k: sum(w for u, w in weights.items() if st[u] == k) / tot for k in set(st.values())}
    assert set(share) <= {2, 3, 4}
    assert abs(share[3] - 0.7) < 0.03 and abs(share[2] - 0.15) < 0.03 and abs(share[4] - 0.15) < 0.03
    assert st == sw.assign_stages(units, weights, p, seed=0)
    assert st != sw.assign_stages(units, weights, p, seed=1)


def test_pick_files_from_stage():
    st = {("v0", "a"): 0, ("v0", "b"): 0, ("v1", "a"): 1}
    files = {0: ["berry_000.usd", "berry_001.usd"], 1: ["berry_005.usd"]}
    m = sw.pick_files(st, files, seed=0)
    assert m[("v1", "a")] == "berry_005.usd"
    assert {m[("v0", "a")], m[("v0", "b")]} == {"berry_000.usd", "berry_001.usd"}  # 단계 안에서 겹치지 않게 돈다


def test_pick_files_missing_stage():
    with raises(ValueError, "c80"):
        sw.pick_files({("v0", "a"): 1}, {0: ["berry_000.usd"]}, seed=0)


if __name__ == "__main__":
    run_all(globals())
