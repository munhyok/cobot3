"""isaac/crate_test_control.py 순수 함수 단독 테스트 (Isaac·ROS 없이, numpy만).

    python3 test/test_isaac_test_control.py      # pytest 없이 실행
    python3 -m pytest test/test_isaac_test_control.py -q
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
for p in (PKG_ROOT, PKG_ROOT / "isaac"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import numpy as np  # noqa: E402

import crate_test_control as C  # noqa: E402

ROBOTS = ["robot_a", "robot_b"]
CELLS = {0: [-0.10, 0.0, -0.05, 0.05], 1: [0.0, 0.10, -0.05, 0.05]}  # 이웃한 두 창


def _berry(cx, cy, top, r=0.015, n=400, seed=0):
    """반구 점 구름: 중심 (cx, cy), 바닥 z 0, 최고점 top (중심 위)."""
    rng = np.random.default_rng(seed)
    a = rng.uniform(0, 2 * math.pi, n)
    rr = r * np.sqrt(rng.uniform(0, 1, n))
    x, y = cx + rr * np.cos(a), cy + rr * np.sin(a)
    z = top * np.sqrt(np.clip(1 - (rr / r) ** 2, 0, 1))
    pts = np.c_[x, y, z]
    pts = np.vstack([pts, [cx, cy, top], [cx, cy, 0.0]])
    return pts


def _err(text):
    try:
        C.parse_cmd(text, ROBOTS, 15)
    except C.CmdError:
        return True
    return False


def test_parse_cmd():
    c = C.parse_cmd(json.dumps({"seq": 3, "op": "place", "robot": "robot_a", "zone": 7}), ROBOTS, 15)
    assert c == {"seq": 3, "op": "place", "robot": "robot_a", "zone": 7, "offset": [0.0, 0.0], "on_top": False,
                 "drop_m": 0.005}
    assert C.parse_cmd('{"op": "clear"}', ROBOTS, 15)["robot"] is None
    assert C.parse_cmd('{"op": "query", "robot": "robot_b", "seq": 9}', ROBOTS, 15)["seq"] == 9
    for bad in ("nope", "[1]", '{"op": "fly"}', '{"op": "place", "zone": 1}',
                '{"op": "place", "robot": "robot_c", "zone": 1}', '{"op": "place", "robot": "robot_a", "zone": 15}',
                '{"op": "place", "robot": "robot_a", "zone": true}', '{"op": "place", "robot": "robot_a", "zone": 1.0}',
                '{"op": "place", "robot": "robot_a", "zone": 1, "offset": [0.3, 0]}',
                '{"op": "place", "robot": "robot_a", "zone": 1, "offset": [0]}',
                '{"op": "place", "robot": "robot_a", "zone": 1, "drop_m": 0.2}', '{"op": "query"}'):
        assert _err(bad), bad


def test_zone_truth_clear_berry_and_empty():
    b = _berry(-0.05, 0.0, 0.030)  # 0번 창 한가운데
    zt = C.zone_truth([b], CELLS)
    assert abs(zt[0]["height_m"] - 0.030) < 1e-9 and zt[0]["clear"] and zt[0]["berry"] == 0
    assert zt[1] == {"height_m": 0.0, "clear": True, "berry": -1, "top_xy_m": None}  # 35 mm 떨어짐 → 명확한 빈 구역


def test_zone_truth_boundary():
    b = _berry(-0.008, 0.0, 0.030)  # 경계 x=0에서 8 mm: 최고점이 0번 창 경계 가까이 + 1번 창에 일부
    zt = C.zone_truth([b], CELLS)
    assert abs(zt[0]["height_m"] - 0.030) < 1e-9 and not zt[0]["clear"]
    assert 0.0 < zt[1]["height_m"] < 0.030 and not zt[1]["clear"]  # 1번 창에는 낮은 가장자리만
    # 빈 창이지만 딸기가 경계 10 mm 안 → 명확한 빈 구역 아님
    b2 = _berry(-0.025, 0.0, 0.030)  # 가장자리 x = −0.010
    zt2 = C.zone_truth([b2], CELLS)
    assert zt2[1]["height_m"] == 0.0 and not zt2[1]["clear"]


def test_zone_truth_stack_takes_max():
    low, high = _berry(-0.05, 0.0, 0.028, seed=1), _berry(-0.05, 0.0, 0.028, seed=2) + [0, 0, 0.025]
    zt = C.zone_truth([low, high], CELLS)
    assert abs(zt[0]["height_m"] - 0.053) < 1e-9 and zt[0]["berry"] == 1


def test_berry_summary_and_support():
    b = _berry(0.05, 0.01, 0.030)
    s = C.berry_summary(b, CELLS)
    assert s["zone"] == 1 and abs(s["top_z_m"] - 0.030) < 1e-9 and s["min_z_m"] == 0.0
    assert abs(s["top_xy_m"][0] - 0.05) < 1e-9
    assert s["zone_fraction"] == {"1": 1.0}
    edge = C.berry_summary(_berry(0.003, 0.0, 0.030), CELLS)  # 경계 x=0을 넘어 걸침
    assert edge["zone"] == 1 and set(edge["zone_fraction"]) == {"0", "1"}
    assert abs(sum(edge["zone_fraction"].values()) - 1.0) < 0.01 and edge["zone_fraction"]["1"] > 0.5
    assert abs(C.support_height([b], (0.05, 0.01), 0.02) - 0.030) < 1e-9
    assert C.support_height([b], (-0.05, 0.0), 0.02) == 0.0
    assert C.support_height([], (0, 0), 0.02) == 0.0


def test_place_transform():
    rng = np.random.default_rng(3)
    pts = rng.normal(size=(300, 3)) * [0.012, 0.012, 0.02] + [0, 0, -0.02]
    for _ in range(5):
        r = C.lying_rotation(rng)
        assert np.allclose(r @ r.T, np.eye(3)) and abs(np.linalg.det(r) - 1) < 1e-9
        tilt = math.degrees(math.acos(np.clip(r[2, 2], -1, 1)))
        assert 70 - 1e-6 <= tilt <= 110 + 1e-6
        t = C.place_transform(pts, r, (0.1, -0.05), 0.033)
        q = (t[:3, :3] @ pts.T).T + t[:3, 3]
        assert abs(q[:, 2].min() - 0.033) < 1e-12
        assert np.allclose(q[:, :2].mean(axis=0), [0.1, -0.05])


def test_settle_tracker():
    p = C.SettleParams()
    dt = 1 / 15
    base = np.array([[[0.0, 0, 0], [0.04, 0, 0], [0.02, 0, -0.01]]])
    tr = C.SettleTracker(0.0, p)
    # 2 mm/프레임으로 움직이는 동안은 안정 아님
    assert all(tr.update(i * dt, base + [0.002 * i, 0, 0]) == "settling" for i in range(1, 8))
    # 멈춘 뒤 0.5 s 지나야 안정
    still = base + [0.002 * 7, 0, 0]
    states = [tr.update(i * dt, still) for i in range(8, 30)]
    k = states.index("settled")
    assert abs((8 + k) * dt - 7 * dt - 0.5) < dt + 1e-9
    # 0.3 mm 떨림은 안정, 회전(한 점만 2 mm)은 아님
    tr = C.SettleTracker(0.0, p)
    jit = [tr.update(i * dt, base + [0.0003 * (i % 2), 0, 0]) for i in range(0, 12)]
    assert jit[-1] == "settled"
    tr = C.SettleTracker(0.0, p)
    for i in range(0, 12):
        q = base.copy()
        q[0, 1, 2] += 0.002 * i
        st = tr.update(i * dt, q)
    assert st == "settling"
    assert tr.update(3.0, q + [0, 0, 0.01]) == "timeout"
    # 딸기 수가 바뀌면 처음부터
    tr = C.SettleTracker(0.0, p)
    for i in range(10):
        tr.update(i * dt, base)
    two = np.concatenate([base, base + 0.1])
    assert tr.update(10 * dt, two) == "settling"
    # 딸기 없음 = window 뒤 안정
    tr = C.SettleTracker(0.0, p)
    assert tr.update(0.0, np.zeros((0, 3, 3))) == "settling" and tr.update(0.5, np.zeros((0, 3, 3))) == "settled"


def test_reference_points():
    rng = np.random.default_rng(4)
    pts = rng.normal(size=(200, 3))
    ref = C.reference_points(pts)
    assert ref.shape == (3, 3)
    assert ref[0, 0] == pts[:, 0].min() and ref[1, 0] == pts[:, 0].max() and ref[2, 2] == pts[:, 2].min()


if __name__ == "__main__":
    tests = [(n, f) for n, f in sorted(globals().items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {type(e).__name__}: {e}")
    print(f"{len(tests) - failed}/{len(tests)} 통과")
    sys.exit(1 if failed else 0)
