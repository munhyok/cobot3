"""Isaac Sim 없이 돌아가는 검증. `python test_strawberry_sim.py` 또는 `pytest`.

씬 빌드 테스트는 pxr(usd-core 또는 Isaac Sim python)이 있을 때만 실행된다.
"""

import json
import os
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from farm_layout import FarmConfig, generate_berries  # noqa: E402
from harvest_utils import CrateSlots, classify_stage, harvest_waypoints, quat_from_matrix  # noqa: E402
from strawberry_mesh import make_fruit_mesh, random_shape  # noqa: E402


def _signed_volume(m):
    v, s, P = 0.0, 0, m.points.astype(float)
    for c in m.face_vertex_counts:
        idx = m.face_vertex_indices[s : s + c]
        s += c
        for j in range(1, c - 1):
            v += np.dot(P[idx[0]], np.cross(P[idx[j]], P[idx[j + 1]])) / 6
    return v


def test_mesh_closed_outward_and_color_ratio_monotonic():
    rng = np.random.default_rng(0)
    shape = random_shape(rng)
    ratios = []
    for r in np.linspace(0, 1, 11):
        m = make_fruit_mesh(shape, r)
        assert _signed_volume(m) > 0, "노멀이 안쪽을 향함"
        ratios.append(m.color_ratio)
    assert ratios[0] == 0.0 and ratios[-1] > 0.95
    assert all(b >= a - 1e-6 for a, b in zip(ratios, ratios[1:])), "성숙도↑ 인데 착색률↓"


def test_classify_stage():
    assert classify_stage(0.0, 0.1) == ("green", False)
    assert classify_stage(0.0, 0.35) == ("white", False)
    assert classify_stage(0.5, 0.7) == ("turning", False)
    assert classify_stage(0.85, 0.85) == ("ripe", True)
    assert classify_stage(1.0, 0.99) == ("overripe", True)


def test_layout_no_overlap_and_reproducible():
    cfg = FarmConfig(seed=3)
    a, b = generate_berries(cfg), generate_berries(cfg)
    assert len(a) == len(b) and all(np.allclose(x.cut_point, y.cut_point) for x, y in zip(a, b))
    C = np.array([x.fruit_center for x in a])
    R = np.array([x.bound_radius for x in a])
    D = np.linalg.norm(C[:, None] - C[None], axis=2) - (R[:, None] + R[None])
    np.fill_diagonal(D, 1.0)
    assert D.min() >= 0, "과실끼리 겹침"


def test_plants_respect_gutter_and_cut_points_on_pedicel():
    from farm_layout import generate_farm, row_center_y

    cfg = FarmConfig(seed=5)
    plants = generate_farm(cfg)
    assert all(cfg.leaves_per_plant[0] <= p.n_leaves <= cfg.leaves_per_plant[1] for p in plants)
    for p in plants:
        y0 = row_center_y(cfg, p.row)
        for part, mesh in (("줄기", p.stems), ("잎", p.foliage)):
            P = mesh.points
            inside = np.abs(P[:, 1] - y0) < cfg.gutter_width / 2 - 0.005
            # 거터 윗면(배지)을 뚫고 들어간 점이 없어야 함
            assert np.all(P[inside, 2] > cfg.gutter_height - 0.002), f"포기 {p.id} {part}가 거터를 관통"
        for b in p.berries:
            # 절단점 ~ 꽃받침 직선거리 ≤ 과경을 따라 잰 cut_offset
            d = np.linalg.norm(np.subtract(b.calyx_point, b.cut_point))
            assert 0.5 * cfg.cut_offset < d <= cfg.cut_offset + 1e-6
            # 과실은 거터 윗면보다 아래, 매달린 방향은 아래쪽
            assert b.fruit_center[2] < cfg.gutter_height and b.direction[2] < -0.7


def test_tool_orientation_is_rotation_and_waypoints_order():
    wps = harvest_waypoints([1.0, 0.7, 0.85], [0, -1, 0], [0.7, 0.0, 0.65])
    assert [w.name for w in wps][:2] == ["pre_cut", "cut"]
    q = wps[1].quat
    assert abs(np.linalg.norm(q) - 1) < 1e-9
    # 접근 구간은 절단점을 향해 approach 방향으로 움직여야 함
    d = wps[1].pos - wps[0].pos
    assert np.allclose(d / np.linalg.norm(d), [0, -1, 0])
    # 내려놓는 높이: 슬롯 바닥보다 위
    place = [w for w in wps if w.name == "place"][0]
    assert place.pos[2] > 0.65
    assert np.allclose(quat_from_matrix(np.eye(3)), [1, 0, 0, 0])


def test_crate_slots():
    s = CrateSlots((0.40, 0.30, 0.10))
    assert s.capacity >= 20
    half = np.array([0.20, 0.15])
    assert np.all(np.abs(s.slots[:, :2]) < half - 0.02), "슬롯이 상자 벽에 너무 가까움"
    for _ in range(s.capacity):
        s.next_slot()
    assert s.full


def test_build_scene_if_pxr_available():
    try:
        import pxr  # noqa: F401
    except ImportError:
        print("  (pxr 없음 → 씬 빌드 테스트 건너뜀)")
        return
    from build_scene import main
    from pxr import Usd, UsdGeom, UsdPhysics

    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "farm.usd")
        main(["--out", out, "--rows", "1", "--length", "2", "--seed", "1"])
        st = Usd.Stage.Open(out)
        gt = json.load(open(os.path.join(d, "farm_gt.json"), encoding="utf-8"))
        for b in gt["berries"]:
            p = UsdGeom.Xformable(st.GetPrimAtPath(b["fruit_prim"])).ComputeLocalToWorldTransform(0)
            assert np.allclose(list(p.ExtractTranslation()), b["cut_point"], atol=1e-6)
            if b["physics"]:
                j = st.GetPrimAtPath(b["cut_joint"])
                assert j.IsA(UsdPhysics.FixedJoint) and j.GetAttribute("physics:jointEnabled").Get()
                assert st.GetPrimAtPath(b["fruit_prim"]).GetAttribute("physics:kinematicEnabled").IsValid()


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            try:
                fn()
                print(f"PASS {name}")
            except AssertionError as e:
                fails += 1
                print(f"FAIL {name}: {e}")
    sys.exit(1 if fails else 0)
