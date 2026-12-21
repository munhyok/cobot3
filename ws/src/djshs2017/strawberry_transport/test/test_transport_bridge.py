"""transport_controller 노드의 ROS 없는 부분 단독 테스트:  python3 test/test_transport_bridge.py"""

from __future__ import annotations

import math
import sys

import numpy as np

from _common import START, DiffDriveModel, graph, run_all

from strawberry_transport import transport_bridge as tb
from strawberry_transport.core import exchange_mission as em
from strawberry_transport.core.traffic import TrafficManager


def _mission(exchange=None):
    g = graph()
    return em.ExchangeMission("robot_a", g, TrafficManager.for_graph(g), exchange or em.FakeExchange(duration_s=1.0))


def _run(ms, until=lambda ms: ms.done, max_s=300.0):
    m = DiffDriveModel(START)
    assert ms.start(m.pose, "crate-7", None)
    while not until(ms) and ms.t < max_s:
        v, w = ms.step(m.pose, m.v, m.w, {}, None, 1 / 60)
        m.step(v, w, 1 / 60)
    return m


def test_yaw_of():
    for yaw in (-3.0, -math.pi / 2, 0.0, 0.3, 2.5):
        assert abs(tb.yaw_of(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)) - yaw) < 1e-12


def test_odom_holder_goes_stale():
    h = tb.OdomHolder(max_age=0.3)
    assert h.pose(0.0) is None and h.twist(0.0) == (0.0, 0.0) and not h.stopped(0.0) and h.last_pose is None
    h.update(1.0, 0.5, -0.1, 0.2, 0.25, 0.0)
    assert np.allclose(h.pose(1.2), (0.5, -0.1, 0.2)) and h.twist(1.2) == (0.25, 0.0) and not h.stopped(1.2)
    assert h.pose(1.31) is None and h.twist(1.31) == (0.0, 0.0), "오래된 자세를 돌려줬다"
    assert np.allclose(h.last_pose, (0.5, -0.1, 0.2))
    assert h.pose(0.9) is None, "시각이 거꾸로 갔는데 자세를 돌려줬다"
    h.update(2.0, 0.5, -0.1, 0.2, 0.001, 0.0)
    assert h.stopped(2.0) and not h.stopped(2.5), "자세가 끊겼는데 정지라고 했다"
    h.update(2.1, math.nan, 0.0, 0.0, 0.0, 0.0)  # 깨진 값은 버린다
    assert np.allclose(h.pose(2.1), (0.5, -0.1, 0.2))
    p = h.pose(2.1)
    p[0] = 99.0
    assert h.pose(2.1)[0] == 0.5, "돌려준 배열을 고치니 안의 값이 바뀌었다"


def test_state_text():
    assert tb.state_text(None) == "IDLE"
    ms = _mission()
    assert tb.state_text(ms) == "IDLE"
    _run(ms, until=lambda ms: ms.t > 5.0)
    assert tb.state_text(ms) in ("TRANSPORT/DRIVING", "TRANSPORT/TURNING"), tb.state_text(ms)
    _ = _run(ms)
    assert tb.state_text(ms) == "DONE"


def test_result_fields_success():
    ms = _mission()
    _run(ms)
    r = tb.result_fields(ms)
    assert r["success"] and r["status"] == "DONE" and r["error_code"] == "" and r["final_transfer_phase"] == "DONE", r
    assert r["crate_id"] == "crate-7" and r["new_crate_id"] == "crate-7-next"
    assert r["docking_measurement_valid"] and 100.0 < r["duration_sec"] < 200.0 and 10.0 < r["travel_distance_m"] < 40.0, r


def test_result_fields_failure_and_cancel():
    ms = _mission(em.FakeExchange(duration_s=1.0, fail_code="CONVEYOR_JAM"))
    _run(ms)
    r = tb.result_fields(ms)
    assert not r["success"] and r["status"] == "FAILED" and r["error_code"] == "CONVEYOR_JAM", r
    assert r["final_transfer_phase"] == "EXCHANGE" and r["new_crate_id"] == "" and abs(r["docking_error_x_m"]) < 0.003, r

    ms = _mission()
    m = DiffDriveModel(START)
    assert ms.start(m.pose, "crate-7", None)
    for i in range(400):
        if i == 300:
            ms.cancel()
        v, w = ms.step(m.pose, m.v, m.w, {}, None, 1 / 60)
        m.step(v, w, 1 / 60)
    r = tb.result_fields(ms)
    assert r["status"] == "CANCELED" and r["error_code"] == "CANCELED" and r["final_transfer_phase"] == "TRANSPORT", r
    assert not r["docking_measurement_valid"] and r["docking_error_x_m"] == 0.0


def test_crate_ids_do_not_collide():
    c = tb.CrateIds()
    ids = [c.next("robot_a"), c.next("robot_b"), c.next("robot_a")]
    assert ids == ["robot_a-crate-001", "robot_b-crate-001", "robot_a-crate-002"], ids


if __name__ == "__main__":
    sys.exit(run_all(globals()))
