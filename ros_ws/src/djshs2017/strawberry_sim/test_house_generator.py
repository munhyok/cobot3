"""house_generator 단독 테스트 (ROS 없이, pxr 없이). 기준 = 태원님 장면 · 문혁님 통합 설정 (build_longbed 기본값).

    python3 test_house_generator.py

pxr 이 있으면 (Isaac Sim python / usd-core) 작은 하우스 USD 를 임시 폴더에 만들어 보는 시험도 돈다.
"""

from __future__ import annotations

import math
import sys
import tempfile
from dataclasses import replace
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import house_generator as HG  # noqa: E402  (strawberry_transport 경로도 넣는다)
import longbed_layout as LL  # noqa: E402
from strawberry_transport.core.road_graph import RoadGraph  # noqa: E402

INTEGRATION = LL.REPO / "ros_ws" / "src" / "integration" / "integration_v2"
TOL = 0.015  # 태원님 장면은 베드를 손으로 놓아 간격이 1 cm 쯤 다르다
SIZES = [dict(n_beds=6, n_segments=8), dict(n_beds=3, n_segments=4), dict(n_beds=2, n_segments=3, side_margin=1.2),
         dict(n_beds=5, n_segments=12, bed_pitch=2.2)]


def _close(a, b, tol=TOL):
    return all(abs(x - y) <= tol for x, y in zip(a, b, strict=True))


def _taewon(**kw):
    return HG.derive(HG.HouseParams(harvest_aisles=(1.92, -1.92), **kw))


def test_defaults_reproduce_the_4bed_world():
    """기본값 + 통합 설정의 수확 통로 = build_longbed 기본 설정 (손으로 옮겨 적은 값) 과 1.5 cm 안."""
    ref, cfg = LL.load_config(), _taewon().cfg
    assert _close(cfg.row_ys, ref.row_ys), (cfg.row_ys, ref.row_ys)
    assert abs(cfg.house_width - ref.house_width) < 1e-6 and cfg.house_x == ref.house_x
    for k in ("east_x", "west_x", "outer_x", "link_y", "zones_per_aisle", "zone_half_width", "plant_spacing"):
        assert abs(getattr(cfg, k) - getattr(ref, k)) < 1e-6, (k, getattr(cfg, k), getattr(ref, k))
    assert _close(cfg.berry_x, ref.berry_x, 1e-6) and _close(cfg.dock_xy, ref.dock_xy, 1e-3)
    assert _close(cfg.dock_base, ref.dock_base, 1e-3)
    assert cfg.harvest_aisles == ref.harvest_aisles and tuple(cfg.harvest_start) == tuple(ref.harvest_start)
    assert _close(LL.aisle_ys(cfg), LL.aisle_ys(ref), 1e-6)
    assert _taewon().pad == (-6.5, -3.8, -3.0, 3.8)  # build_longbed.PAD (pxr 없이 불러올 수 없어 값으로 비교)


def test_harvest_zones_match_integration():
    ref = LL.harvest_zones(LL.load_config())
    got = LL.harvest_zones(_taewon().cfg)
    assert [z["id"] for z in got] == [z["id"] for z in ref]
    for a, b in zip(got, ref):
        assert _close((a["x"], a["y"], a["yaw_deg"]), (b["x"], b["y"], b["yaw_deg"]), 1e-6), (a, b)


def test_road_map_matches_the_4bed_map():
    """같은 교차점 · 구간, 자리는 1.5 cm 안 (금지 구역은 베드 y 차이만큼)."""
    ref = LL.road_graph_config(LL.load_config())["road_graph"]
    got = LL.road_graph_config(_taewon().cfg)["road_graph"]
    assert [e["id"] for e in got["edges"]] == [e["id"] for e in ref["edges"]]
    for a, b in zip(got["nodes"], ref["nodes"], strict=True):
        assert a["id"] == b["id"] and _close((a["x"], a["y"]), (b["x"], b["y"])), (a, b)
    for a, b in zip(got["keepouts"], ref["keepouts"], strict=True):
        assert a["id"] == b["id"] and _close(a["x"] + a["y"], b["x"] + b["y"]), (a, b)


def test_auto_picks_every_aisle_both_robots_fit():
    lay = HG.derive()
    assert lay.harvest_aisles == [(1.92, 0.0), (0.0, 180.0), (-1.92, 0.0)], lay.harvest_aisles
    assert lay.unharvested == [(0, -1), (3, 1)]  # 벽 쪽 빈 폭 0.464 m < 수확 로봇 0.576 m
    rep = HG.check(lay)
    assert rep["ok"], rep["problems"]
    assert len(rep["warnings"]) == 2


def test_zones_yaml_reads_with_integration_zone_config():
    """만든 구역 설정을 문혁님 zone_config.build_zone_plan 으로 읽는다 (문혁님 코드는 불러 쓰기만)."""
    sys.path.insert(0, str(INTEGRATION))
    from integration_v2.zone_config import build_zone_plan  # noqa: PLC0415

    template = HG.load_template()
    lay = _taewon()
    zc = HG.zones_config(lay, template)
    t, z = template["zone_harvest"], zc["zone_harvest"]
    assert z["aisles"] == t["aisles"], (z["aisles"], t["aisles"])
    assert z["segments"] == t["segments"] and z["zone_half_width_m"] == t["zone_half_width_m"]
    assert z["arm"] == t["arm"] and z["loading"] == t["loading"]
    assert z["usd"]["y_station_dock_xyz"] == t["usd"]["y_station_dock_xyz"]
    plan, ref = build_zone_plan(z), build_zone_plan(t)
    assert [(q.zone_id, round(q.stop_x, 6), q.stop_y, q.yaw_rad) for q in plan.zones] == \
           [(q.zone_id, round(q.stop_x, 6), q.stop_y, q.yaw_rad) for q in ref.zones]
    for size in SIZES:  # 다른 크기도 읽힌다, 정지점 = 우리 구역
        lay = HG.derive(HG.HouseParams(**size))
        plan = build_zone_plan(HG.zones_config(lay, template)["zone_harvest"])
        ours = LL.harvest_zones(lay.cfg)
        assert len(plan.zones) == len(ours), size
        for q, o in zip(plan.zones, ours):
            assert abs(q.stop_x - o["x"]) < 1e-9 and q.stop_y == o["y"] and abs(math.degrees(q.yaw_rad) - o["yaw_deg"]) < 1e-9


def test_other_sizes_pass_the_checks():
    for size in SIZES:
        lay = HG.derive(HG.HouseParams(**size))
        rep = HG.check(lay)
        assert rep["ok"], (size, rep["problems"])
        g = RoadGraph.from_config(LL.road_graph_config(lay.cfg, HG.station_box(lay.cfg)))
        hw, (hx0, hx1) = lay.cfg.house_width / 2, lay.cfg.house_x
        for z in LL.harvest_zones(lay.cfg):  # 구역 정지점은 적재 로봇 통로 위 (복귀 자리 계산이 쓴다)
            p = g.project((z["x"], z["y"]))
            assert p.dist < 1e-9 and p.edge.startswith("aisle"), (size, z["id"], p)
        for x, y in LL.harvest_route(lay.cfg):
            assert hx0 < x < hx1 and -hw < y < hw, (size, x, y)
        # 지그재그: 이웃한 수확 통로는 방향이 반대
        hd = [h for _, h in lay.harvest_aisles]
        assert all(abs(a - b) == 180 for a, b in zip(hd, hd[1:])), (size, hd)
        assert [y for y, _ in lay.harvest_aisles] == sorted((y for y, _ in lay.harvest_aisles), reverse=True)


def test_every_bed_side_between_beds_is_harvested():
    for size in SIZES:
        lay = HG.derive(HG.HouseParams(**size))
        n = len(lay.cfg.row_ys)
        inner = {(r, s) for r in range(n) for s in (-1, 1) if not (r == 0 and s < 0) and not (r == n - 1 and s > 0)}
        assert not inner & set(lay.unharvested), (size, inner & set(lay.unharvested))


def test_narrow_aisles_are_refused_with_widths():
    try:
        HG.derive(HG.HouseParams(n_beds=6, bed_pitch=1.5))
    except ValueError as e:
        assert "빈 폭" in str(e) and "--pitch" in str(e), e
    else:
        raise AssertionError("1.5 m 간격(빈 폭 0.58 m)인데 통과했다")
    try:
        HG.derive(HG.HouseParams(harvest_aisles=(3.41,)))  # 벽 쪽 통로는 수확 로봇이 못 들어간다
    except ValueError as e:
        assert "빈 폭" in str(e), e
    else:
        raise AssertionError("벽 쪽 통로를 수확 통로로 받았다")


def test_checks_catch_a_bad_layout():
    lay = HG.derive(HG.HouseParams(east_road_gap=0.5, link_wall_gap=0.4))
    rep = HG.check(lay)
    assert not rep["ok"]
    text = "\n".join(rep["problems"])
    assert "동쪽 끝 도로" in text and "측벽" in text, text


def test_skip_unharvested_plants():
    full, skip = HG.derive(), HG.derive(HG.HouseParams(plant_unharvested=False))
    assert skip.cfg.plant_skip == ((0, -1), (3, 1))
    a, b = LL.plant_spots(full.cfg), LL.plant_spots(skip.cfg)
    assert len(b) == len(a) * 3 // 4, (len(a), len(b))  # 8면 중 2면
    assert all(not (s.xyz[1] < -2.8765 and s.hang_deg < 0) for s in b)
    assert LL.plant_spots(LL.load_config()) == LL.plant_spots(replace(LL.load_config(), plant_skip=()))


def test_protected_name_is_refused():
    try:
        HG.build(HG.derive(), "longbed_4bed")
    except ValueError as e:
        assert "longbed_4bed" in str(e)
    else:
        raise AssertionError("build_longbed 기본 출력을 덮어쓰려 했다")


def test_house_usd_with_pxr():
    try:
        import build_longbed as BL  # noqa: PLC0415
    except ImportError:
        print("  (pxr 없음 → 건너뜀. Isaac Sim python 으로 돌리면 확인한다)")
        return
    from pxr import Usd, UsdGeom  # noqa: PLC0415

    lay = HG.derive(HG.HouseParams(n_beds=3, n_segments=2))
    with tempfile.TemporaryDirectory() as d:
        out = Path(d) / "h.usd"
        res = BL.build_world(lay.cfg, out, None, None)
        st = Usd.Stage.Open(str(out))
        bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
        floor = bc.ComputeWorldBound(st.GetPrimAtPath("/World/House/Floor")).ComputeAlignedRange()
        assert abs((floor.GetMax()[1] - floor.GetMin()[1]) - lay.cfg.house_width) < 1e-3
        rows = [p for p in st.GetPrimAtPath("/World/Farm").GetChildren() if p.GetName().startswith("Row_") and "_V2" not in p.GetName()]
        assert len(rows) == 3 * 2, [p.GetName() for p in rows]
        assert len(res["gt"]["harvest_zones"]) == lay.cfg.zones_per_aisle * len(lay.harvest_aisles)


if __name__ == "__main__":
    from test_longbed_layout import run_all  # noqa: E402

    sys.exit(run_all(globals()))
