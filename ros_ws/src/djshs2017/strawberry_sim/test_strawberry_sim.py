"""Isaac Sim 없이 돌아가는 검증. `python test_strawberry_sim.py` 또는 `pytest`.

씬 빌드 테스트는 pxr(usd-core 또는 Isaac Sim python)이 있을 때만 실행된다.
"""

import json
import math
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
    cfg = FarmConfig(seed=3, n_rows=2, row_length=4.0)
    a, b = generate_berries(cfg), generate_berries(cfg)
    assert len(a) == len(b) and all(np.allclose(x.cut_point, y.cut_point) for x, y in zip(a, b))
    C = np.array([x.fruit_center for x in a])
    R = np.array([x.bound_radius for x in a])
    D = np.linalg.norm(C[:, None] - C[None], axis=2) - (R[:, None] + R[None])
    np.fill_diagonal(D, 1.0)
    assert D.min() >= 0, "과실끼리 겹침"


def test_plants_respect_gutter_and_cut_points_on_pedicel():
    from farm_layout import generate_farm, row_center_y

    cfg = FarmConfig(seed=5, n_rows=2, row_length=4.0)
    plants = generate_farm(cfg)
    assert all(p.n_leaves <= cfg.growth.max_leaves[1] for p in plants)  # 적엽 후 상한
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
            # 과실은 거터 윗면보다 아래. 어린 과실은 가벼워 비스듬히, 익을수록 무게로 수직에 가깝게 매달림
            assert b.fruit_center[2] < cfg.gutter_height and b.direction[2] < -0.5
            if b.progress > 0.9:
                assert b.direction[2] < -0.8


def test_house_matches_korean_standard():
    """농진청 고설재배용 단동 하우스(6벤치형): 폭 7.6 m, 이랑 폭 1.3 m, 통로 1.0 m."""
    from farm_layout import aisle_waypoints, bed_plant_slots

    cfg = FarmConfig()
    h = cfg.house_info()
    assert abs(h["width"] - 7.6) < 1e-9 and h["n_beds"] == 6 and abs(h["aisle_width"] - 1.0) < 1e-9
    per_bed = len(bed_plant_slots(cfg, 0))
    assert per_bed == 2 * round(cfg.row_length / cfg.plant_spacing)  # 2줄 재식
    density_10a = per_bed * cfg.n_rows / h["area_m2"] * 1000
    assert 6500 < density_10a < 8500  # 고설 베드 약 8,000주/10a
    aisles = aisle_waypoints(cfg)
    assert [a["robot_ok"] for a in aisles] == [False] + [True] * 5 + [False]
    assert all(len(a["serves"]) == 2 for a in aisles[1:-1])  # 안쪽 통로 하나에서 양쪽 베드 면 수확


def test_two_line_planting_and_partial_generation():
    from farm_layout import generate_bed, row_center_y

    full = FarmConfig(n_rows=1, row_length=3.0, seed=2)
    part = FarmConfig(n_rows=1, row_length=3.0, seed=2, populate_x=(1.0, 2.0))
    pf = {(p.line, round(float(p.crown[0]), 6)): p for p in generate_bed(full, 0)}
    pp = generate_bed(part, 0)
    assert pp and all(1.0 - 0.03 < p.crown[0] < 2.0 + 0.03 for p in pp)
    for p in pp:  # 부분 생성해도 같은 포기는 같은 잎
        q = pf[(p.line, round(float(p.crown[0]), 6))]
        assert np.allclose(p.foliage.points, q.foliage.points)
    y0 = row_center_y(full, 0)
    plants = list(pf.values())
    assert all(np.sign(p.crown[1] - y0) == p.line for p in plants)  # 줄 위치
    B = [(b.side, p.line) for p in plants for b in p.berries]
    assert np.mean([s == ln for s, ln in B]) > 0.8  # 화방은 주로 자기 줄 쪽(통로 쪽)으로


def test_occupancy_grid_matches_bruteforce():
    from plant_model import _Occupancy

    rng = np.random.default_rng(0)
    occ = _Occupancy([])
    S = []
    for _ in range(400):
        c, r = rng.uniform(0, 0.6, 3), rng.uniform(0.008, 0.035)
        brute = all(np.linalg.norm(c - c2) >= r + r2 for c2, r2 in S)
        assert occ.free(c, r) == brute
        if brute:
            occ.add(c, r)
            S.append((c, r))


def test_aisle_route_following():
    """통로 경로를 단순 차동구동 모델로 따라가면 통로 중심에서 크게 벗어나지 않고 끝까지 간다."""
    from farm_layout import aisle_waypoints
    from nav_utils import RouteFollower, aisle_route

    cfg = FarmConfig(row_length=8.0)
    A = aisle_waypoints(cfg)
    one = aisle_route(A, aisle=3)
    assert [w.in_aisle for w in one] == [False, True, True, False] and all(abs(w.y) < 1e-9 for w in one)
    serp = aisle_route(A, aisle=1, serpentine=True)
    assert {round(w.y, 3) for w in serp if w.in_aisle} == {-2.6, -1.3, 0.0, 1.3, 2.6}  # 로봇 통로 5개 전부
    try:
        aisle_route([a for a in A if not a["robot_ok"]])
        raise AssertionError("로봇이 못 들어가는 통로만 있으면 오류여야 함")
    except ValueError:
        pass
    for route in (one, serp):
        f = RouteFollower(route)
        x, y, yaw, dt = route[0].x, route[0].y + 0.05, 0.15, 1 / 60
        for _ in range(int(600 / dt)):
            v, w = f.step(x, y, yaw)
            x, y, yaw = x + v * math.cos(yaw) * dt, y + v * math.sin(yaw) * dt, yaw + w * dt
            if f.done:
                break
        assert f.done and f.max_lateral_err < 0.05  # 베드까지 여유 약 25 cm


def test_robot_scene_composition_loads_only_selected_beds():
    """nova_carter_drive.py 와 같은 방식: 하우스를 sublayer 로 겹치고 필요한 베드 payload 만 불러옴."""
    try:
        from pxr import Sdf, Usd
    except ImportError:
        print("  (pxr 없음 → 건너뜀)")
        return
    from build_scene import main

    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "house.usd")
        main(["--out", out, "--rows", "3", "--length", "1"])
        st = Usd.Stage.CreateInMemory()
        st.SetLoadRules(Usd.StageLoadRules.LoadNone())
        st.GetRootLayer().subLayerPaths.append(out)
        st.Load(Sdf.Path("/World/Farm/Row_01"))
        assert st.GetPrimAtPath("/World/physicsScene").IsValid() and st.GetPrimAtPath("/World/House/Floor").IsValid()
        assert st.GetPrimAtPath("/World/Farm/Row_01/Gutter").IsValid()
        assert not st.GetPrimAtPath("/World/Farm/Row_00/Gutter").IsValid()
        assert not st.GetPrimAtPath("/World/Farm/Row_02/Gutter").IsValid()


def test_mature_fruit_mode_mix():
    """기본(mature): 꽃·봉오리·수확 자리 없이 다 자란 과실 + 비교용 살짝 덜 자란 과실이 섞임."""
    from farm_layout import generate_bed

    cfg = FarmConfig(n_rows=1, row_length=4.0, seed=4)
    assert cfg.fruit_mode == "mature"
    plants = generate_bed(cfg, 0)
    assert all(p.flowers is None and p.counts["bud"] == p.counts["flower"] == p.counts["harvested"] == 0 for p in plants)
    B = [b for p in plants for b in p.berries]
    ripe = np.array([b.ripeness >= cfg.ripe_ripeness[0] for b in B])
    assert 0.55 < ripe.mean() < 0.85  # unripe_fraction 0.3 근처
    d = np.array([b.shape.radius for b in B])
    assert d[ripe].mean() > d[~ripe].mean()  # 덜 자란 과실이 더 작음
    r = np.array([b.ripeness for b in B])
    assert r.min() >= cfg.unripe_ripeness[0] - 1e-9 and r.max() <= cfg.ripe_ripeness[1] + 1e-9
    # growth 모드는 예전처럼 봉오리·꽃·녹색과가 섞임
    g = generate_bed(FarmConfig(n_rows=1, row_length=4.0, seed=4, fruit_mode="growth"), 0)
    assert sum(p.counts["bud"] + p.counts["flower"] for p in g) > 0
    assert min(b.ripeness for p in g for b in p.berries) < 0.25


def test_growth_literature_relations():
    """문헌 관계식이 코드에 그대로 들어갔는지."""
    from growth_model import GrowthConfig, fruit_weight_g, ripeness_from_progress, thyrse_paths, volume_fraction

    g = GrowthConfig()
    assert g.gdd_per_day(3.0) == (24 + 8) / 2 - 3  # GDD = (Tmax+Tmin)/2 - Tbase
    w1, w2, w3 = (fruit_weight_g(o, 1.0) for o in (1, 2, 3))
    assert abs(w1 - (0.05 * 350 + 2)) < 1e-9 and w1 > w2 > w3  # Y = 0.05X + 2, 1차 > 2차 > 3차
    assert 0.7 < w2 / w1 < 0.85  # 2차 과실 ≈ 1차의 80 %
    assert [len(p) + 1 for p in thyrse_paths(3)] == [1, 2, 2, 3, 3, 3, 3]  # 1 + 2 + 4
    assert ripeness_from_progress(1.0) == 0.90 and ripeness_from_progress(0.5) < 0.25
    vs = [volume_fraction(p) for p in np.linspace(0, 1, 11)]
    assert all(b >= a for a, b in zip(vs, vs[1:])) and abs(vs[-1] - 1) < 1e-9


def test_growth_timeline_and_consistency():
    from growth_model import GrowthConfig, simulate_plant

    g = GrowthConfig(plant_offset_sd=0.0, vigor_sd=0.0)
    rank = {"bud": 0, "flower": 1, "fruit": 2, "harvested": 3}
    prev = {}
    for day in range(30, 130, 5):
        st = simulate_plant(np.random.default_rng([7, 1]), g, day)
        now = {(t.index, f.path): f for t in st.trusses for f in t.flowers}
        for k, f in now.items():
            if k in prev:  # 같은 꽃은 단계가 거꾸로 가지 않고, 난수 값(수정률)도 그대로
                assert rank[f.stage] >= rank[prev[k].stage] and f.fert == prev[k].fert
        for t in st.trusses:  # 같은 화방 안에서는 1차 → 2차 → 3차 순서로 핀다
            a = {}
            for f in t.flowers:
                a.setdefault(f.order, []).append(f.anthesis_gdd)
            means = [np.mean(a[o]) for o in sorted(a)]
            assert all(x < y for x, y in zip(means, means[1:]))
        prev.update(now)
    # 개화 → 적숙: 284 GDD / 13 GDD·일 ≈ 22 일
    st = simulate_plant(np.random.default_rng([7, 1]), g, 70)
    f = next(f for t in st.trusses for f in t.flowers if f.stage == "fruit")
    days_total = f.gdd_since_anthesis / g.gdd_per_day(3.0) + f.days_to_ripe
    assert 15 < days_total < 30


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


def test_plant_slots_pick_variants_reproducibly():
    """모종 변형 고르기 (pxr 없이): 같은 seed 는 같은 하우스, 부분 생성해도 같은 자리는 같은 모종."""
    from farm_layout import bed_plant_slots, plant_slots, row_center_y

    files = [f"strawberry_plant_{k:02d}.usd" for k in range(32)]
    full = FarmConfig(n_rows=2, row_length=6.0, seed=3)
    a, b = plant_slots(full, 1, files, 100), plant_slots(full, 1, files, 100)
    assert a == b and [s.id for s in a] == list(range(100, 100 + len(a)))
    assert [(s.line, s.index) for s in a] == [(ln, i) for ln, i, _, _ in bed_plant_slots(full, 1)]
    y0 = row_center_y(full, 1)
    for s in a:  # 딸기가 통로 쪽을 보게: -1 줄은 그대로, +1 줄은 180° 회전
        assert np.sign(s.position[1] - y0) == s.line and s.yaw_deg == (0.0 if s.line < 0 else 180.0)
        assert abs(s.position[2] - (full.gutter_height + full.plant_z_offset)) < 1e-12
    assert len({s.variant for s in a}) > 10  # 60 자리에 32종을 고르게 쓴다
    assert [s.variant for s in plant_slots(FarmConfig(n_rows=2, row_length=6.0, seed=4), 1, files)] != [s.variant for s in a]
    assert [s.variant for s in plant_slots(full, 0, files)] != [s.variant for s in a]
    part = plant_slots(FarmConfig(n_rows=2, row_length=6.0, seed=3, populate_x=(2.0, 4.0)), 1, files)
    whole = {(s.line, s.index): s for s in a}
    assert part and all(2.0 <= s.position[0] < 4.0 for s in part)
    assert all(whole[(s.line, s.index)].variant == s.variant and whole[(s.line, s.index)].position == s.position for s in part)


def test_load_variants_matches_asset_manifest():
    """실제 world/variants/v2 의 variants.json·berries.json 을 읽는다 (에셋이 없으면 건너뜀)."""
    from farm_layout import load_variants

    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "world", "variants", "v2")
    if not os.path.isfile(os.path.join(d, "variants.json")):
        print("  (world/variants/v2 없음 → 건너뜀)")
        return
    vs = load_variants(d)
    assert len(vs) >= 20 and [v["file"] for v in vs] == sorted(v["file"] for v in vs)
    for v in vs:
        assert len(v["fruits"]) == v["n"] and len({f["truss"] for f in v["fruits"]}) == v["k"]
        assert all(0.0 < f["ripeness"] <= 1.0 and f["length"] > 0 and f["max_radius"] > 0 for f in v["fruits"])
        assert any(f["ripe"] for f in v["fruits"])


def test_build_scene_if_pxr_available():
    try:
        import pxr  # noqa: F401
    except ImportError:
        print("  (pxr 없음 → 씬 빌드 테스트 건너뜀)")
        return
    from build_scene import DEFAULT_VARIANTS, main
    from pxr import Usd, UsdGeom

    if not (DEFAULT_VARIANTS / "variants.json").is_file():
        print("  (world/variants/v2 없음 → 씬 빌드 테스트 건너뜀)")
        return
    with tempfile.TemporaryDirectory() as d:
        out = os.path.join(d, "farm.usd")
        main(["--out", out, "--rows", "2", "--length", "2", "--seed", "1"])
        st = Usd.Stage.Open(out)  # payload(베드 파일)까지 불러옴
        gt = json.load(open(os.path.join(d, "farm_gt.json"), encoding="utf-8"))
        assert len(gt["bed_files"]) == 2 and not st.GetPrimAtPath("/World/Station").IsValid()  # 수거 구역 없음
        assert st.GetPrimAtPath("/World/Farm/Row_01").HasPayload() and st.GetPrimAtPath("/World/House/Frame").IsValid()
        assert len(gt["plants"]) == 2 * 20 and gt["berries"]
        closed = Usd.Stage.Open(out, Usd.Stage.LoadNone)  # 베드를 안 불러오면 포기도 없음
        assert not closed.GetPrimAtPath(gt["plants"][0]["prim"]).IsValid()
        for p in gt["plants"]:  # 포기 = 태호님 모종 변형 참조 (잎·화방이 실제로 불러와짐)
            prim = st.GetPrimAtPath(p["prim"])
            assert prim.IsValid() and prim.GetAttribute("strawberry:variant").Get() == p["variant"]
            assert st.GetPrimAtPath(p["prim"] + "/Strawberry/Plant/Foliage").IsA(UsdGeom.Mesh)
            assert np.allclose(list(UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0).ExtractTranslation()), p["crown"])
        assert sorted(b["id"] for b in gt["berries"]) == list(range(len(gt["berries"])))
        assert sorted(i for p in gt["plants"] for i in p["berry_ids"]) == list(range(len(gt["berries"])))
        house = gt["config"]
        for b in gt["berries"]:
            fruit = st.GetPrimAtPath(b["fruit_prim"])
            assert st.GetPrimAtPath(b["body_prim"]).IsA(UsdGeom.Mesh)  # 딸기 과육 (world/strawberries) 까지 불러와짐
            assert fruit.GetAttribute("strawberry:id").Get() == b["id"]
            assert fruit.GetAttribute("strawberry:harvestable").Get() == b["harvestable"]
            assert abs(fruit.GetAttribute("strawberry:ripeness").Get() - b["ripeness"]) < 1e-6
            m = UsdGeom.Xformable(fruit).ComputeLocalToWorldTransform(0)
            assert np.allclose(list(m.ExtractTranslation()), b["calyx_point"], atol=1e-9)
            # 꼭지는 꽃받침 위쪽(과실 끝 반대쪽)에 있고, 과실은 자기 줄의 통로 쪽에 달린다
            up = np.subtract(b["cut_point"], b["calyx_point"])
            assert 0.002 < np.linalg.norm(up) < 0.03 and np.dot(up, b["direction"]) < 0
            y0 = (b["row"] - (house["n_rows"] - 1) / 2) * house["row_pitch"]
            assert (b["calyx_point"][1] - y0) * b["line"] > 0
            assert 0.5 < b["calyx_point"][2] < 1.5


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
