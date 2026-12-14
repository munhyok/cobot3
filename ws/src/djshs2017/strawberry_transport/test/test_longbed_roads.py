"""4베드 장면 도로 지도 단독 테스트: 바닥에 그려진 길과 같은가, 부딪히지 않는가, 두 로봇이 다녀올 수 있는가.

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
WAYPOINTS = CONFIG.parents[5] / "ros_ws" / "src" / "taewon" / "taewon_nav_vision" / "config" / "nav_waypoints_4bed_130cm.yaml"
HX = 2.5  # 수확 로봇 자리 (통로 가운데 웨이포인트)


def test_every_painted_waypoint_is_on_our_roads():
    if not WAYPOINTS.exists():
        print(f"  (웨이포인트 설정 없음 → 건너뜀: {WAYPOINTS})")
        return
    g = RoadGraph.load(ROADS)
    for w in yaml.safe_load(WAYPOINTS.read_text(encoding="utf-8"))["patrol_waypoints"]["waypoints"]:
        p = g.project((w["x"], w["y"]))
        assert p.dist < 1e-6, (w, p)


def test_map_clears_beds_station_and_house():
    g = RoadGraph.load(ROADS)
    assert g.clearance_report(margin=0.05) == [], g.clearance_report(margin=0.05)
    assert min(g.min_clearance(f"aisle{i}") for i in range(3)) > 0.30


def _drive(start, harvest, other):
    g = RoadGraph.load(ROADS)
    tc = TransportController("loader", g, TrafficManager.for_graph(g))
    tc.start("S", SOUTH)
    run_fleet({"loader": tc}, {"loader": DiffDriveModel(start)}, statics=lambda t: {"harvest": harvest, "other": other})
    assert tc.arrived, (tc.error_code, tc.log[-3:])
    return tc.route.edges if tc.route else None


def test_both_loaders_reach_the_station_from_either_side_of_the_harvester():
    ax, bx = HX + 0.5865, HX - 1.0335  # 데모가 세우는 자리 (A 앞 = 동쪽, B 뒤 = 서쪽)
    harvest = (HX - 0.2235, 0.0, 0.37)
    _drive((ax, 0.0, math.pi), harvest, (bx, 0.0))
    _drive((bx, 0.0, 0.0), harvest, (ax, 0.0))


if __name__ == "__main__":
    sys.exit(run_all(globals()))
