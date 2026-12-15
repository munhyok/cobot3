"""color_calib 순수 함수 (numpy 만, 시스템 python3 pytest)."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "color_calib"))
import calib_math as cm  # noqa: E402
import target_stats as ts  # noqa: E402


def test_signed_hue():
    assert np.allclose(cm.signed_hue([357, 3, 180, 181]), [-3, 3, 180, -179])


def test_srgb_roundtrip():
    x = np.linspace(0, 1, 11)
    assert np.allclose(cm.linear_to_srgb(cm.srgb_to_linear(x)), x)
    assert abs(cm.srgb_to_linear(128 / 255) - 0.2158) < 1e-3


def test_w_over_iqr_same_zero():
    a = np.random.default_rng(0).normal(0, 1, 500)
    assert cm.w_over_iqr(a, a) == 0.0
    assert cm.w_over_iqr(a, a + 5) > 3


def test_fit_gain_and_solve():
    alb = np.random.default_rng(0).uniform(0.2, 0.8, (30, 3))
    g = cm.fit_gain(alb * [0.5, 0.4, 0.3], alb)
    assert np.allclose(g, [0.5, 0.4, 0.3])
    a, clipped = cm.solve_albedo(np.array([0.2, 0.1, 0.03]), g)
    assert np.allclose(a, [0.4, 0.25, 0.1]) and not clipped
    a, clipped = cm.solve_albedo(np.array([0.9, 0.1, 0.03]), g)
    assert clipped and a[0] == 1.0


def test_hsv_to_linear_red():
    assert np.allclose(cm.hsv_median_to_linear(0, 255, 255), [1, 0, 0])
    assert np.allclose(cm.hsv_median_to_linear(-60, 255, 255), [1, 0, 1])


def test_load_target_imanlab_only(tmp_path):
    f = tmp_path / "boxes.csv"
    f.write_text("dataset,id,cls,red,hue,sat,val,side640\n"
                 "imanlab,a,ripe,1.0,357.0,220,120,80\n"
                 "imanlab,b,unripe,0.3,40.0,160,130,60\n"
                 "luke,c,ripe,0.2,30.0,100,200,70\n")
    t = ts.load_target(f)
    assert list(t["ripe"]["hue"]) == [-3.0] and len(t["ripe"]["red"]) == 1
    assert len(t["unripe_turning"]["red"]) == 1 and len(t["unripe_pale"]["red"]) == 0


def test_fit_mixture_recovers_fraction():
    # 특징이 숙도의 선형 함수인 가짜 렌더 측정, 목표 = 노랑[0.3,0.4] 70 % + 착색[0.6,0.8] 30 %
    r = np.linspace(0.25, 1.0, 31)
    feats = {"red": r * 1.0, "hue_signed": 60 - 55 * r}
    rng = np.random.default_rng(5)
    tr = np.where(rng.uniform(size=2000) < 0.3, rng.uniform(0.6, 0.8, 2000), rng.uniform(0.3, 0.4, 2000))
    target = {"red": tr, "hue_signed": 60 - 55 * tr}
    grid = {"pale": [[0.3, 0.4], [0.35, 0.45]], "turning": [[0.6, 0.8], [0.45, 0.7]],
            "fraction": [0.1, 0.2, 0.3, 0.4, 0.5]}
    best = cm.fit_mixture(r, feats, target, grid)
    assert abs(best["turning_fraction"] - 0.3) <= 0.1 and best["unripe_pale"] == [0.3, 0.4]
    assert best["unripe_turning"] == [0.6, 0.8] and best["score"] < 0.2


def test_w_over_iqr_min_scale():
    real = np.full(300, 0.999)          # 실사 ripe 붉은 비율: 거의 다 1 → IQR 0
    synth = np.full(300, 0.965)
    assert cm.w_over_iqr(real, synth, min_scale=0.1) < 0.4
    assert cm.MIN_SCALE["red"] == 0.1 and cm.MIN_SCALE["hue"] == 5.0


def test_ripe_ranges_respect_ripe_min():
    import fit_ripeness as fr
    assert all(lo >= fr.RIPE_MIN for lo, _ in fr.RIPE_RANGES)  # imanlab 기준: 숙도 0.9 미만은 unripe
    assert all(hi < fr.RIPE_MIN for _, hi in fr.GRID["turning"])


def test_fit_palette_deep_red_group_and_overripe(tmp_path):
    import json
    import subprocess
    import fit_palette as fp
    lo, hi = fp.GROUPS["deep_red"][0]
    assert lo >= 0.92 and hi <= 0.95  # 과숙(>0.95) 이 섞이지 않은 순수 짙은 빨강
    # 가짜 측정: 렌더 = 2 × 텍스처 → 목표에 맞추려면 팔레트가 바뀌고, overripe 도 deep_red 와 같은 비율로 바뀌어야 한다
    cands = [{"file": "a", "ripeness": 0.93, "ripe": True, "albedo_lin": [0.2, 0.01, 0.01]},
             {"file": "b", "ripeness": 0.42, "ripe": False, "albedo_lin": [0.3, 0.2, 0.05]}]
    (tmp_path / "meta.json").write_text(json.dumps({"candidates": cands}))
    rows = ["cand,ripeness,ripe,red,hue_signed,sat,val,lin_r,lin_g,lin_b,light,stem"]
    for k, c in enumerate(cands):
        r, g, b = (2 * v for v in c["albedo_lin"])
        rows += [f"{k},{c['ripeness']},1,1,0,200,100,{r},{g},{b},1.0,s{k}"] * 5
    (tmp_path / "m.csv").write_text("\n".join(rows) + "\n")
    tgt = {"classes": {"ripe": {"hue": [4.0], "sat": [223.0], "val": [123.0]},
                       "unripe_pale": {"hue": [46.0], "sat": [145.0], "val": [137.0]}}}
    (tmp_path / "t.json").write_text(json.dumps(tgt))
    script = Path(__file__).resolve().parents[1] / "color_calib" / "fit_palette.py"
    subprocess.run([sys.executable, str(script), "--measurements", str(tmp_path / "m.csv"), "--meta",
                    str(tmp_path / "meta.json"), "--target", str(tmp_path / "t.json"), "--out", str(tmp_path / "p.json")],
                   check=True, capture_output=True)
    p = json.loads((tmp_path / "p.json").read_text())
    import berry_shape as bs
    ratio = np.array(p["deep_red"]) / bs.DEEP_RED
    assert np.allclose(np.array(p["overripe"]), np.clip(bs.OVERRIPE * ratio, 0, 1), atol=1e-3)


def test_target_from_real_dist(tmp_path):
    import json
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "color_calib"))
    import target_stats as ts
    cw = {"red": [0.0, 0.05, 0.6], "hue": [357.0, 40.0, 10.0], "sat": [150, 160, 170], "val": [120, 130, 140]}
    p = tmp_path / "real_dist.json"
    p.write_text(json.dumps({"schema_version": 1, "color_whole": {"ripe": cw, "unripe": cw}}))
    t = ts.load_target_real(p)
    assert set(t) == {"ripe", "unripe", "unripe_pale", "unripe_turning"}
    assert np.allclose(t["ripe"]["hue"], [-3.0, 40.0, 10.0])
    assert len(t["unripe_pale"]["red"]) == 2 and len(t["unripe_turning"]["red"]) == 1


def test_zoom_for_matches_real_pixel_size():
    # 렌더 딸기 축 픽셀 중앙값을 실사(imanlab 640x480) 중앙값에 맞추는 초점거리 배율, 0.1 단위
    assert cm.zoom_for([20, 23, 26], [100, 123, 150]) == 5.3
    assert cm.zoom_for([np.nan, 50, 50], [50]) == 1.0


def _look(pos, fwd, up=(0, 0, 1)):
    f = np.asarray(fwd, float); f /= np.linalg.norm(f)
    x = np.cross(f, up); x /= np.linalg.norm(x); y = np.cross(x, f)
    T = np.eye(4); T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = x, y, -f, pos
    return T


def test_aim_pose_centers_target_keeps_position():
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "sim_adapt"))
    from synth_math import project  # 렌더 seg 투영과 같은 함수로 확인
    T = _look([0, 0, 1], [1, 0, -1])  # 비스듬히 아래를 보는 운용 시점
    p = np.array([[2.0, 0.5, 1.2]])
    A = cm.aim_pose(T, p[0])
    uv, d = project(A, (500, 500, 320, 240), p)
    assert np.allclose(uv[0], [320, 240], atol=1e-6) and d[0] > 0
    assert np.allclose(A[:3, 3], T[:3, 3])
    assert np.allclose(A[:3, :3] @ A[:3, :3].T, np.eye(3), atol=1e-9)
    assert abs(A[2, 0]) < 1e-9 and A[2, 1] > 0  # 화면 가로축 수평, 위쪽 유지 (기울지 않음)


def test_pick_visible_uses_rendered_boxes():
    # 줌 전 렌더의 박스(보이는 픽셀)에서 가림 ≤ 0.3 이고 화면 가장자리에 안 닿은 딸기만 (베드 뒤에 숨은 딸기 제외)
    rows = [("/a", 0.1, 100, 100, 120, 130), ("/b", 0.6, 200, 100, 220, 130),
            ("/c", 0.0, 0, 50, 20, 80), ("/d", 0.2, 300, 200, 320, 240), ("/x", 0.0, 10, 10, 20, 20)]
    idx = {"/a": 0, "/b": 1, "/c": 2, "/d": 3}
    rng = np.random.default_rng(0)
    assert cm.pick_visible(rows, idx, 640, 480, n=5, rng=rng) == [0, 3]
    assert len(cm.pick_visible(rows, idx, 640, 480, n=1, rng=rng)) == 1


def test_focal_scale_for_target_px():
    # 깊이 d 에서 길이 L 인 딸기의 축이 target_px 가 되도록 하는 초점거리 배율 (fx0 = 줌 전 fx)
    s = cm.focal_scale(depth=0.5, fx0=400.0, length_m=0.0417, target_px=123.0)
    assert abs(s * 400.0 * 0.0417 / 0.5 - 123.0) < 1e-9


def test_fit_palette_zero_channel_can_move(tmp_path):
    # 실제 1회차: deep_red 의 G·B 가 0 → 이득이 렌더/1e-6 = 3,680 으로 터지고, 팔레트 = 기존 × 비율 이라 0 에 영원히 갇혔다
    # (ripe 색상 실사 5.5 → 렌더 0.3). 텍스처 채널이 ~0 이면 이득은 다른 그룹(white)의 같은 채널 이득을 빌리고,
    # 새 값은 비율이 아니라 목표에서 바로 푼 값으로 둔다.
    import json
    import subprocess
    cands = [{"file": "a", "ripeness": 0.93, "ripe": True, "albedo_lin": [0.2, 0.0, 0.0]},
             {"file": "b", "ripeness": 0.42, "ripe": False, "albedo_lin": [0.3, 0.2, 0.05]}]
    (tmp_path / "meta.json").write_text(json.dumps({"candidates": cands}))
    rows = ["cand,ripeness,ripe,red,hue_signed,sat,val,lin_r,lin_g,lin_b,light,stem"]
    rows += ["0,0.93,1,1,0,255,100,0.4,0.0004,0.0003,1.0,s0"] * 5   # 텍스처 G·B 0 인데 반사로 아주 조금
    rows += ["1,0.42,1,0,40,150,140,0.6,0.4,0.1,1.0,s1"] * 5        # white: 이득 2,2,2
    (tmp_path / "m.csv").write_text("\n".join(rows) + "\n")
    tgt = {"classes": {"ripe": {"hue": [5.5], "sat": [216.0], "val": [132.0]},
                       "unripe_pale": {"hue": [46.0], "sat": [145.0], "val": [137.0]}}}
    (tmp_path / "t.json").write_text(json.dumps(tgt))
    pal = {"deep_red": [0.6, 0.0, 0.0]}
    (tmp_path / "base.json").write_text(json.dumps(pal))
    script = Path(__file__).resolve().parents[1] / "color_calib" / "fit_palette.py"
    out = subprocess.run([sys.executable, str(script), "--measurements", str(tmp_path / "m.csv"), "--meta",
                          str(tmp_path / "meta.json"), "--target", str(tmp_path / "t.json"), "--base", str(tmp_path / "base.json"),
                          "--out", str(tmp_path / "p.json")], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    p = json.loads((tmp_path / "p.json").read_text())
    want = cm.hsv_median_to_linear(5.5, 216, 132) / 2.0  # white 의 G 이득 2 를 빌림
    assert p["deep_red"][1] > 0 and abs(want[1] - p["deep_red"][1]) < 2e-4  # 팔레트는 linear RGB
    assert p["_evidence"]["deep_red"]["gain_borrowed"] == [False, True, True]
    # 0 채널의 비율(수천 배)이 light_red·씨 색으로 번지면 안 된다 (실제 2회차: light_red·achene_ripe G = 1.0)
    # → 그 채널은 기본 팔레트의 (항목 / deep_red) 관계를 유지 (overripe 와 같은 규칙)
    import berry_shape as bs
    D = bs.load_palette(None)
    for k in ("light_red", "achene_ripe", "overripe"):
        exp = D[k][1] * p["deep_red"][1] / D["deep_red"][1]
        assert abs(p[k][1] - exp) <= 0.02 * exp, (k, p[k])  # 저장 값 4자리 반올림 오차만
        assert max(p[k]) < 1.0


def _profile_case(tmp_path, step):
    """가짜: 렌더 = 2 × 텍스처 (모든 채널·구간), 기존 팔레트에 ripe_profile 없음 (구간 색 = deep_red)."""
    import colorsys
    import json
    import subprocess
    deep = np.array([0.2, 0.02, 0.01])
    cands = [{"file": "a", "ripeness": 0.93, "ripe": True, "albedo_lin": deep.tolist()},
             {"file": "b", "ripeness": 0.42, "ripe": False, "albedo_lin": [0.3, 0.2, 0.05]}]
    (tmp_path / "meta.json").write_text(json.dumps({"candidates": cands}))
    rows = ["cand,ripeness,ripe,red,hue_signed,sat,val,lin_r,lin_g,lin_b,light,stem"]
    for k, c in enumerate(cands):
        r, g, b = (2 * v for v in c["albedo_lin"])
        rows += [f"{k},{c['ripeness']},1,1,0,200,100,{r},{g},{b},1.0,s{k}"] * 5
    (tmp_path / "m.csv").write_text("\n".join(rows) + "\n")
    rend = cm.linear_to_srgb(2 * deep)
    h, s_, v = colorsys.rgb_to_hsv(*rend)
    head = ["stem", "light", "cand", "ripe"] + [f"pos_{b}_{f}" for b in range(10) for f in ("red", "hue", "sat", "val")]
    line = ["s0", "1.0", "0", "True"] + [x for b in range(10) for x in ("1", f"{h * 360:.4f}", f"{s_ * 255:.4f}", f"{v * 255:.4f}")]
    (tmp_path / "rm.csv").write_text(",".join(head) + "\n" + "\n".join([",".join(line)] * 5) + "\n")
    med = [[1.0, 18.0 - b, 200.0, 140.0 - 3 * b] for b in range(10)]  # 꼭지 주황 → 끝 빨강, 어두워짐
    tgt = {"classes": {"ripe": {"hue": [4.0], "sat": [223.0], "val": [123.0]},
                       "unripe_pale": {"hue": [46.0], "sat": [145.0], "val": [137.0]}},
           "position": {"ripe": {"median": med, "q1": med, "q3": med}}}
    (tmp_path / "t.json").write_text(json.dumps(tgt))
    (tmp_path / "base.json").write_text(json.dumps({"deep_red": deep.tolist()}))
    script = Path(__file__).resolve().parents[1] / "color_calib" / "fit_palette.py"
    out = subprocess.run([sys.executable, str(script), "--measurements", str(tmp_path / "m.csv"), "--meta", str(tmp_path / "meta.json"),
                          "--target", str(tmp_path / "t.json"), "--base", str(tmp_path / "base.json"), "--out", str(tmp_path / "p.json"),
                          "--render-measurements", str(tmp_path / "rm.csv"), "--step", str(step)], capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    return json.loads((tmp_path / "p.json").read_text()), deep, med


def test_fit_palette_ripe_profile_from_position(tmp_path):
    # 구간 b 색 = 실측 구간 중앙값(색상·채도·명도 → linear) / 구간 이득 (렌더/현재 구간 색 = 2)
    p, deep, med = _profile_case(tmp_path, step=1.0)
    prof = np.array(p["ripe_profile"])
    assert prof.shape == (10, 3)
    for b in (0, 9):
        want = cm.hsv_median_to_linear(*med[b][1:]) / 2.0
        assert np.allclose(prof[b], want, atol=2e-4), (b, prof[b], want)
    assert prof[0][1] > prof[9][1]  # 꼭지가 더 주황 (G 큼)


def test_fit_palette_half_step(tmp_path):
    # 넘침(2회차가 나빠짐) 줄이기: 새 값 = 기존^(1−step) × 풀린 값^step (로그 공간 절반)
    (tmp_path / "a").mkdir(); (tmp_path / "b").mkdir()
    p1, deep, med = _profile_case(tmp_path / "a", step=1.0)
    p5, _, _ = _profile_case(tmp_path / "b", step=0.5)
    full, half = np.array(p1["ripe_profile"][0]), np.array(p5["ripe_profile"][0])
    assert np.allclose(half, np.sqrt(deep * full), atol=1e-4), (half, np.sqrt(deep * full))  # 저장 4자리 반올림


def test_fit_mixture_matches_colored_fraction():
    # 실측 unripe 중 붉은 비율 > 0.5 (착색) 가 41 % 인데 렌더는 24 % 였다 — 중앙값 W/IQR 만 맞춰서.
    # 착색 비율의 95 % 신뢰구간(Wilson, 실측 개수) 안에 드는 설정만 고르고 그중 W/IQR 합 최소.
    cand_r = np.linspace(0.3, 0.89, 25)
    red = np.where(cand_r > 0.7, 0.9, 0.05)
    feats = {"red": red, "hue": np.full(25, 30.0)}
    rng = np.random.default_rng(0)
    target = {"red": np.r_[rng.uniform(0.6, 1.0, 41), rng.uniform(0.0, 0.1, 59)], "hue": rng.normal(30, 5, 100)}
    grid = {"pale": [[0.30, 0.40]], "turning": [[0.45, 0.70], [0.55, 0.89], [0.71, 0.89]],
            "fraction": [0.2, 0.3, 0.4, 0.5]}
    best = cm.fit_mixture(cand_r, feats, target, grid)
    lo, hi = cm.wilson_ci(41, 100)
    assert lo <= best["colored_fraction"] <= hi, best
    assert best["colored_fraction_real"] == 0.41
