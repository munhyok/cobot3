"""Isaac 상자 장면 실행 중 딸기 놓기 제어 (I3, 설계 6.3 DV5).

    /sim/crate_test/cmd     std_msgs/String JSON  시험 → Isaac
        {"seq": 3, "op": "place", "robot": "robot_a", "zone": 7, "offset": [0.0, 0.0], "on_top": false}
        {"seq": 4, "op": "clear"}                       # 상자 안 딸기를 모두 주차 구역으로 (robot을 주면 그 상자만)
        {"seq": 5, "op": "query", "robot": "robot_a"}   # 지금 상태만
    /sim/crate_test/result  std_msgs/String JSON  Isaac → 시험
        {"seq": 3, "op": "place", "ok": true, "error": "", "settle_sec": 0.9, "robot": "robot_a",
         "placed": {...딸기 하나...}, "berries": [...그 상자의 딸기...], "zones": {"7": {...}},
         "crate_seat_world": {"robot_a": [[4×4]], ...}}

Isaac 내장 rclpy(Python 3.11)는 이 패키지 메시지를 불러올 수 없으므로 표준 String(JSON)만 쓴다.
딸기는 시작할 때 만든 풀(--berry-pool)을 옮겨 쓴다 (재생 중에 강체 prim을 만들거나 지우지 않음).
결과는 안정된 뒤 hold_sec(기본 0.6 s) 더 렌더한 다음 낸다 — 측정 노드가 놓기 전 프레임(max_frame_age 0.5 s)을
쓰지 않도록.

정답 구역 높이는 높이맵(core/height_map.py j)과 같은 정의: 구역 측정 창(cell) xy 안에 드는 딸기 몸체 메시
꼭짓점의 최대 seat z. 그 최고점이 창 경계에서 edge_margin 이상 안쪽이면 "명확" 구역 (±5 mm 판정 대상).
딸기 꼭짓점이 창 + edge_margin 안에 하나도 없으면 명확한 빈 구역 (높이 0).

순수 함수(parse_cmd, zone_truth, berry_summary, support_height, place_transform, SettleTracker,
reference_points)는
test/test_isaac_test_control.py로 Isaac 없이 시험한다.
"""

from __future__ import annotations

import json
import math
from collections import deque
from dataclasses import dataclass
from typing import Any

import numpy as np

CMD_TOPIC = "/sim/crate_test/cmd"
RESULT_TOPIC = "/sim/crate_test/result"
OPS = ("place", "clear", "query")


class CmdError(ValueError):
    pass


# ---------------------------------------------------------------------------
# 명령
# ---------------------------------------------------------------------------
def parse_cmd(text: str, robots: list[str], n_zones: int) -> dict[str, Any]:
    """JSON 명령 검사 + 기본값. 잘못되면 CmdError."""
    try:
        c = json.loads(text)
    except ValueError as e:
        raise CmdError(f"JSON 아님: {e}") from e
    if not isinstance(c, dict):
        raise CmdError("JSON 객체가 아님")
    op = c.get("op")
    if op not in OPS:
        raise CmdError(f"op는 {OPS} 중 하나: {op!r}")
    out: dict[str, Any] = {"seq": int(c.get("seq", -1)), "op": op}
    robot = c.get("robot")
    if robot is not None and robot not in robots:
        raise CmdError(f"robot {robot!r}가 장면에 없음 ({robots})")
    if op == "place":
        if robot is None:
            raise CmdError("place에는 robot이 필요")
        zone = c.get("zone")
        if not isinstance(zone, int) or isinstance(zone, bool) or not 0 <= zone < n_zones:
            raise CmdError(f"zone은 0~{n_zones - 1} 정수: {zone!r}")
        off = c.get("offset", [0.0, 0.0])
        if not (isinstance(off, (list, tuple)) and len(off) == 2):
            raise CmdError(f"offset은 [dx, dy]: {off!r}")
        off = [float(off[0]), float(off[1])]
        if max(abs(v) for v in off) > 0.2:
            raise CmdError(f"offset이 너무 큼 (±0.2 m): {off}")
        out.update(zone=zone, offset=off, on_top=bool(c.get("on_top", False)),
                   drop_m=float(c.get("drop_m", 0.005)))
        if not 0.0 <= out["drop_m"] <= 0.05:
            raise CmdError(f"drop_m은 0~0.05 m: {out['drop_m']}")
    elif op == "query" and robot is None:
        raise CmdError("query에는 robot이 필요")
    out["robot"] = robot
    return out


# ---------------------------------------------------------------------------
# 정답
# ---------------------------------------------------------------------------
def _in_rect(xy: np.ndarray, rect, grow: float = 0.0) -> np.ndarray:
    x0, x1, y0, y1 = rect
    return (xy[:, 0] >= x0 - grow) & (xy[:, 0] <= x1 + grow) & (xy[:, 1] >= y0 - grow) & (xy[:, 1] <= y1 + grow)


def zone_truth(points_seat: list[np.ndarray], cells: dict[int, list[float]],
               edge_margin: float = 0.015) -> dict[int, dict[str, Any]]:
    """구역별 정답 높이. points_seat = 딸기마다 몸체 꼭짓점 (N, 3) crate_seat 좌표.

    반환 {zone: {"height_m", "clear", "berry"(그 최고점 딸기 번호, 없으면 −1), "top_xy_m"}}
    """
    out = {}
    for zid, rect in cells.items():
        best_h, best_i, best_xy, near = 0.0, -1, None, False
        for i, pts in enumerate(points_seat):
            pts = np.asarray(pts, dtype=float)
            if _in_rect(pts[:, :2], rect, edge_margin).any():
                near = True
            m = _in_rect(pts[:, :2], rect)
            if not m.any():
                continue
            k = int(np.argmax(np.where(m, pts[:, 2], -np.inf)))
            if pts[k, 2] > best_h or best_i < 0:
                best_h, best_i, best_xy = float(pts[k, 2]), i, pts[k, :2]
        if best_i < 0:
            out[zid] = {"height_m": 0.0, "clear": not near, "berry": -1, "top_xy_m": None}
            continue
        x0, x1, y0, y1 = rect
        inset = min(best_xy[0] - x0, x1 - best_xy[0], best_xy[1] - y0, y1 - best_xy[1])
        out[zid] = {"height_m": max(best_h, 0.0), "clear": bool(inset >= edge_margin), "berry": best_i,
                    "top_xy_m": [float(best_xy[0]), float(best_xy[1])]}
    return out


def berry_summary(pts: np.ndarray, cells: dict[int, list[float]]) -> dict[str, Any]:
    """딸기 하나 (seat 좌표 꼭짓점) → 중심 구역, 최고점·최저점, 구역별 꼭짓점 비율 (경계에 걸친 딸기 판정용)."""
    pts = np.asarray(pts, dtype=float)
    c = pts.mean(axis=0)
    top = pts[int(np.argmax(pts[:, 2]))]
    zone = -1
    frac = {}
    for zid, rect in cells.items():
        x0, x1, y0, y1 = rect
        if zone < 0 and x0 <= c[0] <= x1 and y0 <= c[1] <= y1:
            zone = zid
        f = float(_in_rect(pts[:, :2], rect).mean())
        if f > 0:
            frac[str(zid)] = round(f, 3)
    return {"zone": zone, "centroid_m": [float(v) for v in c], "top_z_m": float(top[2]),
            "top_xy_m": [float(top[0]), float(top[1])], "min_z_m": float(pts[:, 2].min()),
            "zone_fraction": frac}


def support_height(points_seat: list[np.ndarray], xy, radius: float) -> float:
    """xy 둘레 radius 안에 있는 기존 딸기 꼭짓점의 최대 z (없으면 0 = 바닥)."""
    h = 0.0
    xy = np.asarray(xy, dtype=float)
    for pts in points_seat:
        pts = np.asarray(pts, dtype=float)
        m = np.linalg.norm(pts[:, :2] - xy, axis=1) <= radius
        if m.any():
            h = max(h, float(pts[m, 2].max()))
    return h


def place_transform(points_local: np.ndarray, rot: np.ndarray, target_xy, bottom_z: float) -> np.ndarray:
    """딸기 몸체 꼭짓점(로컬)을 rot로 돌렸을 때 xy 중심이 target_xy, 최저점이 bottom_z가 되는 4×4 (seat 좌표)."""
    p = (np.asarray(rot, dtype=float) @ np.asarray(points_local, dtype=float).T).T
    t = np.eye(4)
    t[:3, :3] = rot
    t[0, 3] = float(target_xy[0]) - p[:, 0].mean()
    t[1, 3] = float(target_xy[1]) - p[:, 1].mean()
    t[2, 3] = float(bottom_z) - p[:, 2].min()
    return t


def lying_rotation(rng: np.random.Generator) -> np.ndarray:
    """옆으로 누운 자세: x축 70~110° 뒤 무작위 yaw (crate_scene.py 초기 딸기와 같은 분포)."""
    tilt = math.radians(float(rng.uniform(70, 110)))
    yaw = math.radians(float(rng.uniform(0, 360)))
    rx = np.array([[1, 0, 0], [0, math.cos(tilt), -math.sin(tilt)], [0, math.sin(tilt), math.cos(tilt)]])
    rz = np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]])
    return rz @ rx


@dataclass
class SettleParams:
    window_sec: float = 0.5
    tol_m: float = 0.001  # 창 동안 딸기 기준점 이동 한계
    timeout_sec: float = 3.0


class SettleTracker:
    """자세 기반 안정 판정: 모든 딸기의 기준점(로컬 꼭짓점 몇 개의 world 위치)이 window 동안 tol 미만으로 움직이면 안정.

    Isaac RigidPrim 속도는 정지한 딸기도 선속도 약 0.045 m/s, 각속도 7~49°/s로 읽혀서 (I3 시험) 쓰지 않는다.
    """

    def __init__(self, t0: float, params: SettleParams | None = None) -> None:
        self.p = params or SettleParams()
        self.t0 = float(t0)
        self._hist: deque[tuple[float, np.ndarray]] = deque()
        self.last_motion_m = float("nan")

    def update(self, t: float, pts: np.ndarray) -> str:
        """pts (N, K, 3): 딸기 N개 × 기준점 K개. 반환 'settling' / 'settled' / 'timeout'."""
        pts = np.asarray(pts, dtype=float)
        if self._hist and self._hist[-1][1].shape != pts.shape:
            self._hist.clear()  # 딸기 수가 바뀜
        self._hist.append((float(t), pts))
        while len(self._hist) > 1 and self._hist[1][0] <= t - self.p.window_sec + 1e-9:
            self._hist.popleft()
        span = t - self._hist[0][0]
        motion = max((float(np.linalg.norm(q - pts, axis=-1).max()) if pts.size else 0.0) for _, q in self._hist)
        self.last_motion_m = motion
        if span >= self.p.window_sec - 1e-9 and motion < self.p.tol_m:
            return "settled"
        if t - self.t0 >= self.p.timeout_sec:
            return "timeout"
        return "settling"


def reference_points(points_local: np.ndarray) -> np.ndarray:
    """안정 판정 기준점: 몸체 꼭짓점 중 서로 먼 3개 (x 최소, x 최대, z 최소) — 회전도 잡힌다."""
    p = np.asarray(points_local, dtype=float)
    return p[[int(np.argmin(p[:, 0])), int(np.argmax(p[:, 0])), int(np.argmin(p[:, 2]))]]


# ---------------------------------------------------------------------------
# Isaac 안의 ROS 연결 (CrateRosPublisher의 노드를 같이 쓴다)
# ---------------------------------------------------------------------------
class CommandChannel:
    """명령 구독 → 대기열, 결과 발행. 처리 자체는 crate_scene.py 반복문이 한다."""

    def __init__(self, node) -> None:
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String

        self._String = String
        q = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
        self.node = node
        self.queue: deque[str] = deque()
        node.create_subscription(String, CMD_TOPIC, lambda m: self.queue.append(m.data), q)
        self._pub = node.create_publisher(String, RESULT_TOPIC, q)

    def spin(self) -> None:
        import rclpy

        for _ in range(10):  # 쌓인 명령 몇 개까지
            n = len(self.queue)
            rclpy.spin_once(self.node, timeout_sec=0.0)
            if len(self.queue) == n:
                break

    def publish(self, result: dict[str, Any]) -> None:
        self._pub.publish(self._String(data=json.dumps(result, ensure_ascii=False)))
