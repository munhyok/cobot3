"""longbed_layout / build_longbed 단독 테스트 (pxr 없이). 기준 = 문혁님 통합 월드 베이스.

    python3 test_longbed_layout.py

pxr 이 있으면 (Isaac Sim python) 생성된 USD 의 베드·모종을 통합 월드와 직접 비교하는 시험도 돈다.
"""

from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "strawberry_transport"))

import yaml  # noqa: E402

import longbed_layout as LL  # noqa: E402
from strawberry_transport.core.road_graph import RoadGraph  # noqa: E402

WORLD = LL.REPO / "world"
INTEGRATION_BASE = WORLD / "longbed_mir250_integration_base.usda"
INTEGRATION_INFO = WORLD / "longbed_mir250_integration_info.json"
GT = WORLD / "greenhouse" / "longbed_4bed_gt.json"
ROADS = HERE.parent / "strawberry_transport" / "config" / "roads_longbed_4bed.yaml"
TAEWON_WP = LL.REPO / "ros_ws" / "src" / "taewon" / "taewon_nav_vision" / "config" / "nav_waypoints_4bed_130cm.yaml"


def _integration_plants() -> dict:
    """통합 월드 베이스(usda 텍스트)의 모종: (Row_XX_V2, Plant_XXXX) → (xyz, yaw, 변형 파일)."""
    out, group, plant, ref, xyz, yaw = {}, None, None, None, None, None
    for line in INTEGRATION_BASE.read_text(encoding="utf-8").splitlines():
        m = re.search(r'"(Row_\d+_V2)"', line)
        if m:
            group = m.group(1)
        m = re.search(r'"(Plant_\d+)"', line)
        if m:
            plant = m.group(1)
        m = re.search(r"@\./variants/v2/([^@]+)@", line)
        if m:
            ref = m.group(1)
        m = re.search(r"xformOp:translate = \(([^)]+)\)", line)
        if m and plant:
            xyz = tuple(float(v) for v in m.group(1).split(","))
        m = re.search(r"xformOp:rotateZ = (\S+)", line)
        if m and plant:
            yaw = float(m.group(1))
        if "xformOpOrder" in line and plant and (group, plant) not in out:  # 한 포기의 속성이 끝나는 줄 (translate · rotateZ 순서는 파일마다 다르다)
            out[(group, plant)] = (xyz, yaw, ref)
    return out


def test_config_matches_integration_yaml():
    c = LL.load_config()
    d = LL.LongbedConfig()
    for k in ("harvest_aisles", "berry_x", "zones_per_aisle", "zone_half_width", "plant_spacing", "dock_xy", "dock_yaw_deg"):
        assert getattr(c, k) == getattr(d, k), (k, getattr(c, k), getattr(d, k))
    assert c.harvest_aisles == ((1.92, 0.0), (-1.92, 180.0)) and c.dock_xy == (-4.8, 1.92)


def test_dock_matches_integration_world():
    if not INTEGRATION_INFO.exists():
        print(f"  (통합 월드 정보 없음 → 건너뜀: {INTEGRATION_INFO})")
        return
    info = json.loads(INTEGRATION_INFO.read_text(encoding="utf-8"))
    c = LL.load_config()
    assert info["station"]["dock_pos"][:2] == list(c.dock_xy) and info["station"]["dock_yaw_deg"] == c.dock_yaw_deg, info["station"]
    bd = info["robot"]["base_docked"]
    assert math.hypot(bd[0] - c.dock_base[0], bd[1] - c.dock_base[1]) < 1e-6, (bd, c.dock_base)


def test_plants_match_integration_world():
    """모종 80포기: 자리·변형이 통합 월드 베이스와 같다 (같은 규칙, 같은 난수)."""
    if not INTEGRATION_BASE.exists():
        print(f"  (통합 월드 베이스 없음 → 건너뜀: {INTEGRATION_BASE})")
        return
    ref = _integration_plants()
    spots = LL.plant_spots(LL.load_config())
    assert len(ref) == len(spots) == 80, (len(ref), len(spots))
    for s in spots:
        xyz, _yaw, var = ref[(f"Row_{s.group:02d}_V2", f"Plant_{s.index:04d}")]
        assert max(abs(a - b) for a, b in zip(xyz, s.xyz)) < 1e-6 and var == s.variant, (s, xyz, var)


def test_generated_plants_face_the_same_way():
    if not (INTEGRATION_BASE.exists() and GT.exists()):
        print("  (통합 월드 베이스 또는 생성된 GT 없음 → 건너뜀)")
        return
    ref = _integration_plants()
    gt = json.loads(GT.read_text(encoding="utf-8"))
    for p in gt["plants"]:
        _, _, _, group, _, plant = p["prim"].split("/")[:6]
        xyz, yaw, var = ref[(group, plant)]
        assert var == p["variant"] and abs(((yaw - p["yaw_deg"]) + 180) % 360 - 180) < 1e-3, (p, yaw)


def test_harvest_zones_and_route():
    c = LL.load_config()
    zones = LL.harvest_zones(c)
    assert [z["id"] for z in zones[:2]] == ["aisle1_z1", "aisle1_z2"] and zones[6]["id"] == "aisle2_z6"  # 서쪽으로 가는 통로는 거꾸로
    assert abs(zones[0]["x"] - (0.2 + 4.6 / 12)) < 1e-9 and all(z["y"] in (1.92, -1.92) for z in zones)
    assert LL.harvest_route(c) == [(-1.5, 1.92), (5.85, 1.92), (5.85, -1.92), (-0.9, -1.92)]


def test_roads_are_harvest_route_plus_loader_lines():
    c = LL.load_config()
    g = RoadGraph.from_config(LL.road_graph_config(c))
    route = LL.harvest_route(c)
    for p in route[1:] + [(z["x"], z["y"]) for z in LL.harvest_zones(c)]:  # 출발점(-1.5)은 서쪽 끝 도로 밖 spur 위
        assert g.project(p).dist < 1e-9, p
    assert g.project(route[0]).dist < 1e-9 and g.project(route[0]).edge == "spur2"
    lines = LL.road_lines(c)
    assert lines["loader"] and all(abs(a[0] - b[0]) < 1e-9 or abs(a[1] - b[1]) < 1e-9 for a, b in lines["loader"])
    total = sum(g.length(e) for e in g.edges if g.edges[e].kind != "dock")
    drawn = sum(math.dist(a, b) for a, b in lines["harvest"] + lines["loader"]) - math.dist(c.dock_base, (c.dock_base[0], c.link_y))
    assert abs(total - drawn) < 1e-6, (total, drawn)  # 그린 선 = 도로 전체 (겹침 없이)


def test_generated_road_map_is_current_and_clear():
    if not ROADS.exists():
        print(f"  (도로 지도 없음 → 건너뜀: {ROADS})")
        return
    data = yaml.safe_load(ROADS.read_text(encoding="utf-8"))
    st = next(k for k in data["road_graph"]["keepouts"] if k["id"] == "YStation")
    want = LL.road_graph_config(LL.load_config(), {"x": st["x"], "y": st["y"]})
    assert json.loads(json.dumps(want)) == json.loads(json.dumps(data)), "도로 지도가 설정과 다르다 → build_longbed.py 로 다시 만든다"
    g = RoadGraph.from_config(data)
    assert g.clearance_report(margin=0.05) == [], g.clearance_report(margin=0.05)
    gaps = {e: g.min_clearance(e) for e in g.edges}
    assert min(gaps[f"aisle{i}"] for i in range(3)) > 0.19, gaps
    assert -5.9 < st["x"][0] and st["x"][1] < -3.4 and st["y"][1] < 2.0, st


def test_taewon_waypoints_are_within_a_centimetre_of_the_roads():
    if not TAEWON_WP.exists():
        print(f"  (태원님 웨이포인트 없음 → 건너뜀: {TAEWON_WP})")
        return
    g = RoadGraph.from_config(LL.road_graph_config(LL.load_config()))
    for w in yaml.safe_load(TAEWON_WP.read_text(encoding="utf-8"))["patrol_waypoints"]["waypoints"]:
        assert g.project((w["x"], w["y"])).dist <= 0.01 + 1e-9, w  # 가운데 통로만 y 0.01 (태원님 0.00)


def test_generated_beds_match_integration_world():
    try:
        from pxr import Usd, UsdGeom
    except ImportError:
        print("  (pxr 없음 → 건너뜀. Isaac Sim python 으로 돌리면 확인한다)")
        return
    gen = WORLD / "greenhouse" / "longbed_4bed.usd"
    ref = WORLD / "longbed_mir250_integration.usda"
    if not (gen.exists() and ref.exists()):
        print("  (생성된 장면 또는 통합 월드 없음 → 건너뜀)")
        return
    out = []
    for path in (gen, ref):
        st = Usd.Stage.Open(str(path))
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render])
        boxes = {}
        for name, _r, _x in LL.bed_segments(LL.load_config()):
            for part in ("Gutter", "Substrate", "Posts"):
                b = cache.ComputeWorldBound(st.GetPrimAtPath(f"/World/Farm/{name}/{part}")).ComputeAlignedRange()
                boxes[(name, part)] = (*b.GetMin(), *b.GetMax())
        floor = cache.ComputeWorldBound(st.GetPrimAtPath("/World/House/Floor")).ComputeAlignedRange()
        boxes["floor"] = (*floor.GetMin(), *floor.GetMax())
        out.append(boxes)
    for k in out[1]:
        assert max(abs(a - b) for a, b in zip(out[0][k], out[1][k])) < 2e-3, (k, out[0][k], out[1][k])


def run_all(ns) -> int:
    fails = 0
    for name, fn in sorted(ns.items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn()
                print(f"PASS {name}")
            except Exception as e:  # noqa: BLE001
                fails += 1
                print(f"FAIL {name}: {e!r}")
    n = sum(1 for k in ns if k.startswith("test_"))
    print(f"\n{n - fails}/{n} 통과")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(run_all(globals()))
