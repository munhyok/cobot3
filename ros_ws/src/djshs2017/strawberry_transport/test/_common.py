"""단독 테스트 공통: 경로 설정, 시험 지도, 여러 대를 같이 굴리는 도구, 실행 도구."""

from __future__ import annotations

import itertools
import math
import sys
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

import numpy as np  # noqa: E402

from strawberry_transport.core.path_follower import DiffDriveModel  # noqa: E402
from strawberry_transport.core.road_graph import RoadGraph  # noqa: E402

CONFIG = PKG_ROOT / "config" / "roads_1m_test_v2.yaml"
SOUTH = -math.pi / 2
START = (0.9, -0.06, 0.0)  # 통로2 에서 동쪽을 보고 선 적재 로봇
HARVESTER = {"harvest": (0.0, -0.06)}  # 같은 통로에서 바로 뒤(서쪽)에 있는 수확 로봇


def graph() -> RoadGraph:
    return RoadGraph.load(CONFIG)


def run_fleet(ctrls: dict, models: dict, statics=None, dt: float = 1 / 60, max_s: float = 400.0, on_step=None):
    """여러 대를 같은 시간축에서 굴린다. 각 로봇은 나머지 로봇의 좌표를 others 로 받는다.

    statics: 시간 t → {id: (x, y[, r])} (움직이지 않는 다른 로봇). 돌려주는 값: (끝난 시각, 로봇 사이 최소 거리).
    """
    statics = statics or (lambda t: {})
    t, dmin = 0.0, math.inf
    while t < max_s and not all(c.done for c in ctrls.values()):
        poses = {k: m.pose.copy() for k, m in models.items()}
        extra = statics(t)
        for k, c in ctrls.items():
            others = {j: (p[0], p[1], c.graph.footprint.turn_radius) for j, p in poses.items() if j != k}
            others.update(extra)
            v, w = c.step(poses[k], models[k].v, models[k].w, others, dt)
            models[k].step(v, w, dt)
        for a, b in itertools.combinations(models, 2):
            dmin = min(dmin, float(np.linalg.norm(models[a].pose[:2] - models[b].pose[:2])))
        for k, m in models.items():
            for o in extra.values():
                dmin = min(dmin, float(np.hypot(m.pose[0] - o[0], m.pose[1] - o[1])))
        if on_step:
            on_step(t)
        t += dt
    return t, dmin


def run_all(namespace: dict) -> int:
    tests = [(n, f) for n, f in sorted(namespace.items()) if n.startswith("test_") and callable(f)]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"PASS {name}")
        except Exception as e:  # noqa: BLE001
            failed += 1
            print(f"FAIL {name}: {e!r}")
    print(f"\n{len(tests) - failed}/{len(tests)} 통과")
    return 1 if failed else 0


__all__ = ["CONFIG", "DiffDriveModel", "HARVESTER", "SOUTH", "START", "graph", "run_all", "run_fleet"]
