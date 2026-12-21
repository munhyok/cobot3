"""real_dist: imanlab 실측 분포(real_dist.json)에서 딸기 형상 뽑기 + make_berries 기록 (numpy 만)."""
import json

import numpy as np
import pytest

import make_berries as mb
import real_dist as rd
from berry_shape import make_body_mesh

TG = np.linspace(0.03, 0.97, 30)
BASE = 0.40 * np.sqrt(np.clip(1 - ((TG - 0.35) / 0.68) ** 2, 0, None)) + 0.02


def _dist(size_rows=([40.0, 30.0, 28.0],), ratio=(0.5,), jitter=0.1, scores=((0.0, 0.0, 0.0), (0.01, 0.0, 0.0)), rho=0.0):
    comp = np.zeros((3, 30)); comp[0] = BASE / np.linalg.norm(BASE); comp[1, 10] = 1.0; comp[2, 20] = 1.0
    sc = np.asarray(scores, float)
    cls = dict(mean=BASE.tolist(), components=comp.tolist(), explained=[0.7, 0.2, 0.05],
               scores=sc.tolist(), score_std=np.maximum(sc.std(axis=0), 0.01).tolist())
    return dict(schema_version=1, t_grid=TG.tolist(), class_counts={"ripe": 3, "unripe": 1},
                shape={"ripe": cls, "unripe": cls}, size_mm=[list(r) for r in size_rows],
                unripe_length_ratio=list(ratio), jitter=jitter, coupling_rho={"ripe": rho, "unripe": 0.0})


def test_load_real_dist_schema(tmp_path):
    p = tmp_path / "d.json"
    p.write_text(json.dumps(_dist()))
    assert rd.load_real_dist(p)["jitter"] == 0.1
    p.write_text(json.dumps({**_dist(), "schema_version": 2}))
    with pytest.raises(ValueError):
        rd.load_real_dist(p)


def test_sample_deterministic():
    a, ra = rd.sample_real_shape(np.random.default_rng(5), _dist(), True)
    b, rb = rd.sample_real_shape(np.random.default_rng(5), _dist(), True)
    assert a == b and ra == rb


def _profile(rec, d):
    sh = d["shape"]["ripe"]
    return np.asarray(sh["mean"]) + np.asarray(rec["pc_scores"]) @ np.asarray(sh["components"])


def test_sizes_from_rows():
    # 길이는 실측 d1, 폭은 모양 자체(최대 반폭/길이 × d1), 단면 납작함만 d2/d3 (PC1 ≈ 길이/폭 비라서)
    d = _dist()
    s, rec = rd.sample_real_shape(np.random.default_rng(0), d, True, jitter=0.0)
    hw = _profile(rec, d).max()
    assert abs(s.length - 0.040) < 1e-12 and abs(s.radius - hw * 0.040) < 1e-12
    e = (30 - 28) / (30 + 28)
    assert np.allclose(rec["d_mm"], [40.0, 2 * hw * 40 * (1 + e), 2 * hw * 40 * (1 - e)], atol=1e-3)
    assert s.class_name == "real" and len(s.profile_t) == 101 and max(s.profile_r) == 1.0


def test_width_scale_applied():
    # 실사 윤곽 폭/길이는 캘리퍼보다 일관되게 넓다 (같은 딸기 140개, 중앙값 0.954) → 폭에 width_scale 을 곱한다
    d = {**_dist(), "width_scale": 0.9}
    s, rec = rd.sample_real_shape(np.random.default_rng(0), d, True, jitter=0.0)
    hw = _profile(rec, d).max()
    assert abs(s.radius - 0.9 * hw * 0.040) < 1e-12 and abs(rec["d_mm"][1] + rec["d_mm"][2] - 4 * 0.9 * hw * 40) < 1e-2


def test_unripe_scaled():
    s, rec = rd.sample_real_shape(np.random.default_rng(0), _dist(), False, jitter=0.0)
    assert abs(s.length - 0.020) < 1e-12 and rec["d_mm"][0] == 20.0


def test_size_scale_replaces_unripe_ratio():
    # 학습 v2: 크기 배율을 주면 unripe 비(0.5) 대신 그 배율 — 모양은 같고 길이 · 폭만 줄어든다
    a, ra = rd.sample_real_shape(np.random.default_rng(0), _dist(), True, jitter=0.0)
    b, rb = rd.sample_real_shape(np.random.default_rng(0), _dist(), True, jitter=0.0, size_scale=0.7)
    assert abs(b.length - 0.7 * a.length) < 1e-12 and abs(b.radius - 0.7 * a.radius) < 1e-12
    assert a.profile_r == b.profile_r and ra["pc_scores"] == rb["pc_scores"]
    c, _ = rd.sample_real_shape(np.random.default_rng(0), _dist(), False, jitter=0.0, size_scale=1.0)
    assert abs(c.length - 0.040) < 1e-12


def test_size_scale_at():
    curve = (0.45, 0.70, 0.90, 1.0)
    assert mb.size_scale_at(0.30, curve) == 0.70 and mb.size_scale_at(0.95, curve) == 1.0
    assert abs(mb.size_scale_at(0.765, curve) - 0.91) < 1e-9


def test_negative_profile_retries():
    s, _ = rd.sample_real_shape(np.random.default_rng(0), _dist(jitter=50.0), True)
    t = np.linspace(0.02, 0.98, 200)
    assert (np.interp(t, s.profile_t, s.profile_r) > 0).all()


def _coupled_corr(rho, n=2000):
    from scipy import stats
    sizes = [[30.0 + i * 0.1, 30.0, 28.0] for i in range(200)]
    sc = [(i * 1e-4, 0.0, 0.0) for i in range(200)]
    d = _dist(size_rows=sizes, scores=sc, rho=rho)
    rng = np.random.default_rng(3)
    out = [rd.sample_real_shape(rng, d, True, jitter=0.0) for _ in range(n)]
    return stats.spearmanr([s.length for s, _ in out], [r["pc_scores"][0] for _, r in out]).statistic


def test_coupling_follows_rho():
    assert _coupled_corr(-0.8) < -0.6
    assert abs(_coupled_corr(0.0)) < 0.1


def test_ripe_fraction_from_counts():
    assert mb.real_ripe_fraction(_dist()) == 0.75


def test_berries_json_fields():
    s, rec = rd.sample_real_shape(np.random.default_rng(0), _dist(), True, jitter=0.0)
    mesh = make_body_mesh(s, n_rings=24, n_seg=32)
    old = {"name", "file", "seed", "ripe", "ripeness", "shape_class", "length", "mean_radius", "max_radius", "n_achenes"}
    r0 = mb.berry_record("berry_000", [0, 0], True, 0.95, s, mesh, None)
    assert set(r0) == old and r0["file"] == "berry_000.usd"
    r1 = mb.berry_record("berry_000", [0, 0], True, 0.95, s, mesh, rec)
    assert set(r1) == old | {"pc_scores", "d_mm"}
