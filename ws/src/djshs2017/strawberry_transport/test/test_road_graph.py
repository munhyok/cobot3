"""road_graph 단독 테스트.  python3 test/test_road_graph.py"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import yaml  # noqa: E402

from _common import CONFIG, graph, run_all  # noqa: E402
from strawberry_transport.core.road_graph import Edge, Node, RoadGraph  # noqa: E402


def test_map_has_expected_nodes_and_edges():
    g = graph()
    assert len(g.nodes) == 12 and len(g.edges) == 15, (len(g.nodes), len(g.edges))
    assert sorted(g.incident("W4")) == ["aisle4", "link", "west34"] and g.incident("D") == ["dock"]
    assert abs(g.length("aisle2") - 3.5) < 1e-9 and abs(g.length("west34") - 1.56) < 1e-9
    assert abs(g.heading("aisle2", "W2")) < 1e-9 and abs(abs(g.heading("aisle2", "E2")) - math.pi) < 1e-9
    assert abs(g.heading("dock", "S") + math.pi / 2) < 1e-9  # 접근점에서 남쪽을 보고 도킹한다
    assert {e.kind for e in g.edges.values()} == {"aisle", "road", "dock"}
    assert g.edges["aisle0"].v_max == 0.30 and g.edges["link"].v_max == 0.50 and not g.nodes["D"].can_turn


def test_aisle_y_matches_harvest_zone_config():
    zones = CONFIG.parents[5] / "ros_ws" / "src" / "integration" / "strawberry_zone_harvest" / "config" / "zones_v2.yaml"
    if not zones.exists():
        print(f"  (구역 설정 없음 → 건너뜀: {zones})")
        return
    ys = [a["y_m"] for a in yaml.safe_load(zones.read_text(encoding="utf-8"))["zone_harvest"]["aisles"]]
    g = graph()
    assert ys == [g.nodes[f"W{i}"].y for i in range(5)], ys


def test_projection():
    g = graph()
    p = g.project((0.9, -0.02))
    assert p.edge == "aisle2" and abs(p.s - 2.4) < 1e-9 and abs(p.dist - 0.04) < 1e-9
    p = g.project_on((5.0, -0.06), "aisle2")  # 끝을 넘어가면 끝점으로 잘린다
    assert abs(p.s - 3.5) < 1e-9 and abs(p.dist - 3.0) < 1e-9
    assert g.project((-4.8, 2.5), exclude_kinds=("dock",)).edge == "link"


def test_real_map_clears_beds_and_station():
    g = graph()
    assert g.clearance_report(margin=0.05) == [], g.clearance_report(margin=0.05)
    gaps = {e: g.min_clearance(e) for e in g.edges}
    assert abs(min(gaps[f"aisle{i}"] for i in range(5)) - 0.09) < 1e-6, gaps  # 가장 좁은 통로0: 차체 옆 9 cm
    assert all(v > 0.5 - 1e-9 for k, v in gaps.items() if not k.startswith("aisle")), gaps
    assert abs(g.footprint.turn_radius - math.hypot(0.42, 0.29)) < 1e-9


def test_clearance_check_catches_bad_maps():
    cfg = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    cfg["road_graph"]["aisles"]["y_m"][2] = 0.10  # 통로2 를 베드 쪽으로 16 cm 옮김
    assert any("aisle2 ↔ Row_02" in s for s in RoadGraph.from_config(cfg).clearance_report())
    cfg = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    cfg["road_graph"]["aisles"]["west_x_m"] = -0.55  # 베드 끝에서 0.39 m: 서쪽 도로는 지나가도 교차점에서 회전은 못 한다
    rep = RoadGraph.from_config(cfg).clearance_report()
    assert any("교차점 W1 회전" in s for s in rep) and not any(s.startswith("구간 west") for s in rep), rep
    cfg = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    cfg["road_graph"]["keepouts"][4]["allow_kinds"] = []  # 도킹 구간도 검사하면 교환대에 닿는다 (닿는 것이 맞다)
    assert any(s.startswith("구간 dock ↔ YStation") for s in RoadGraph.from_config(cfg).clearance_report())


def test_rejects_broken_definitions():
    a, b = Node("a", 0, 0), Node("b", 1, 0)
    for nodes, edges in (([a, a], []), ([a, b], [Edge("e", "a", "c")]), ([a, b], [Edge("e", "a", "a")]),
                         ([a, b], [Edge("a", "a", "b")]), ([a, b], [Edge("e", "a", "b", v_max=0.0)]),
                         ([a, Node("c", 0, 0)], [Edge("e", "a", "c")])):
        try:
            RoadGraph(nodes, edges)
        except ValueError:
            continue
        raise AssertionError(f"잘못된 지도를 받아들임: {nodes} {edges}")


if __name__ == "__main__":
    sys.exit(run_all(globals()))
