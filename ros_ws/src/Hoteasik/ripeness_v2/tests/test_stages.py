"""stages 단위 테스트 (ml .venv)."""
import json

import numpy as np
from _common import raises, run_all, tmpdir

import stages as st


def test_stage_boundaries():
    c = np.array([1.0, 0.9, 0.89, 0.8, 0.7, 0.65, 0.5, 0.4, 0.39, 0.0])
    assert st.stage_of(c).tolist() == [0, 0, 1, 1, 2, 3, 4, 5, 6, 6]
    assert [st.CLASS_NAMES[k] for k in st.stage_of([0.95, 0.45, 0.1])] == ["c90", "c40", "u40"]


def test_real_merges_c80_into_c90():
    assert st.real_stage_of([0.95, 0.85, 0.75]).tolist() == [0, 0, 2]


def test_ripeness_bounds_follow_generator_coverage():
    b = st.ripeness_bounds()
    assert list(b) == ["r40", "r50", "r60", "r70", "r80", "r90"]
    assert abs(b["r40"] - 0.63) < 1e-9 and abs(b["r70"] - 0.765) < 1e-9 and abs(b["r90"] - 0.855) < 1e-9
    assert st.stage_of_ripeness(0.86, b) == 0 and st.stage_of_ripeness(0.80, b) == 2 and st.stage_of_ripeness(0.5, b) == 6
    assert st.stage_of_ripeness(1.0, b) == 0  # 과숙도 c90


def test_coverage_matches_berry_shape():
    # 생성기에서 숙도 r 일 때 끝(t=1)부터 붉은(w > 0.5) 길이 비율이 coverage 와 같아야 한다 (sun 0: phi − sun_dir = π/2)
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(st.__file__).resolve().parents[1] / "isaac" / "strawberry_asset"))
    from berry_shape import ripeness_colors
    t = np.linspace(0, 1, 2001)
    for r in (0.63, 0.72, 0.765, 0.81, 0.855):
        _, w = ripeness_colors(t, np.full_like(t, np.pi / 2), r, 0.0)
        assert abs((w > 0.5).mean() - st.coverage_of_ripeness(r)) < 0.01, r


def test_colored_pixels():
    # OpenCV HSV: 빨강 · 어두운 빨강 · 주황빛 빨강 = 착색, 흰색 · 복숭아빛 · 노랑 · 초록 = 안 붉음, 검정 · 반사광 = 뺌
    hsv = np.array([[0, 220, 200], [175, 200, 60], [10, 220, 230], [0, 20, 200], [10, 80, 200], [25, 180, 200],
                    [50, 180, 150], [0, 0, 10], [0, 10, 250]])
    red, ign = st.colored_pixels(hsv)
    assert red[:3].all() and not red[3:7].any()
    assert ign.tolist() == [False] * 7 + [True, True]


def test_coloring_from_pixels_axis_and_area():
    n = 1000
    t = np.linspace(0, 1, n, endpoint=False)
    hsv = np.where((t >= 0.3)[:, None], [[0, 220, 200]], [[0, 20, 200]])  # 꼭지 쪽 30 % 흰색, 끝 쪽 70 % 빨강
    c, how = st.coloring_from_pixels(hsv, t)
    assert how == "axis" and abs(c - 0.7) < 1e-9
    c, how = st.coloring_from_pixels(hsv, None)
    assert how == "area" and abs(c - 0.7) < 1e-9
    assert st.coloring_from_pixels(np.array([[0, 0, 5]]), None)[0] is None


def test_modes():
    cls = np.arange(7)
    assert st.to_mode(cls, "domestic").tolist() == [0, 0, 1, 1, 1, 1, 1]
    assert st.to_mode(cls, "export").tolist() == [0, 0, 0, 1, 1, 1, 1]


def test_load_bounds_rejects_old_file():
    p = tmpdir() / "old.json"
    p.write_text(json.dumps({"r70": 0.766, "r80": 0.816, "r90": 0.838}))
    with raises(ValueError, "7단계"):
        st.load_bounds(p)


def test_model_kind():
    assert st.model_kind({i: n for i, n in enumerate(st.CLASS_NAMES)}) == "v2"
    assert st.model_kind({0: "ripe", 1: "unripe"}) == "v1"
    assert st.model_kind(["ripe", "unripe"]) == "v1"
    with raises(ValueError, "알 수 없는 클래스 이름"):
        st.model_kind({0: "apple"})


def test_target_map():
    assert st.target_map("v2", "domestic") == {0: 0, 1: 0, 2: 1, 3: 1, 4: 1, 5: 1, 6: 1}
    assert st.target_map("v2", "export")[2] == 0
    assert st.target_map("v1", "domestic") == st.target_map("v1", "export") == {0: 0, 1: 1}

if __name__ == "__main__":
    run_all(globals())
