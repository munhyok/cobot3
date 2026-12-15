"""4베드 장면 도로 지도 단독 테스트: 수확 로봇 길 위에 있는가, 부딪히지 않는가, 두 로봇이 다녀올 수 있는가.

지도는 strawberry_sim/build_longbed.py 가 만든다 (기준 = 통합 월드 베이스, zones_mir250_4bed.yaml).

    python3 test/test_longbed_roads.py
"""

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import yaml  # noqa: E402

from _common import CONFIG, SOUTH, run_all, run_fleet  # noqa: E402
from strawberry_transport.core.path_follower import DiffDriveModel  # noqa: E402
from strawberry_transport.core.road_graph import RoadGraph  # noqa: E402
from strawberry_transport.core.traffic import TrafficManager  # noqa: E402
from strawberry_transport.core.transport import TransportController  # noqa: E402

ROADS = CONFIG.with_name("roads_longbed_4bed.yaml")
ZONES = CONFIG.parents[5] / "ros_ws" / "src" / "integration" / "integration_v2" / "config" / "zones_mir250_4bed.yaml"
HX, HY = 2.117, 1.92  # 수확 로봇 자리 = 통합 구역 aisle1_z3 의 정지점 (데모 기본값)


def test_every_harvest_zone_stop_is_on_our_roads():
    if not ZONES.exists():
        print(f"  (통합 구역 설정 없음 → 건너뜀: {ZONES})")
        return
    g = RoadGraph.load(ROADS)
    z = yaml.safe_load(ZONES.read_text(encoding="utf-8"))["zone_harvest"]
    x0, x1, n = z["segments"]["berry_x_min_m"], z["segments"]["berry_x_max_m"], z["segments"]["zones_per_aisle"]
    for a in z["aisles"]:
        for i in range(n):
            p = g.project((x0 + (i + 0.5) * (x1 - x0) / n, a["y_m"]))
            assert p.dist < 1e-6 and p.edge.startswith("aisle"), (a, i, p)


def test_map_clears_beds_station_and_house():
    g = RoadGraph.load(ROADS)
    assert g.clearance_report(margin=0.05) == [], g.clearance_report(margin=0.05)
    assert min(g.min_clearance(f"aisle{i}") for i in range(3)) > 0.19  # 늘어진 모종까지 차체 옆 약 20 cm


def _drive(start, harvest, other):
    g = RoadGraph.load(ROADS)
    tc = TransportController("loader", g, TrafficManager.for_graph(g))
    tc.start("S", SOUTH)
    run_fleet({"loader": tc}, {"loader": DiffDriveModel(start)}, statics=lambda t: {"harvest": harvest, "other": other})
    assert tc.arrived, (tc.error_code, tc.log[-3:])
    return tc.route.edges if tc.route else None


def test_both_loaders_reach_the_station_from_either_side_of_the_harvester():
    ax, bx = HX + 0.5865, HX - 1.0335  # 데모가 세우는 자리 (A 앞 = 동쪽, B 뒤 = 서쪽)
    harvest = (HX - 0.2235, HY, 0.37)
    _drive((ax, HY, math.pi), harvest, (bx, HY))
    _drive((bx, HY, 0.0), harvest, (ax, HY))


if __name__ == "__main__":
    sys.exit(run_all(globals()))
