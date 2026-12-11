"""Isaac 상자 장면 → ROS 2 발행 (설계 4.3, I2).

영상 (OmniGraph, Isaac 시뮬레이션 시각 stamp — 컬러·깊이·semantic이 같은 렌더·같은 stamp)
    /<r>/crate_cam/color/image_raw                          rgb8
    /<r>/crate_cam/aligned_depth_to_color/image_raw_clean   32FC1 m (depth_noise_injector가 노이즈를 넣어 image_raw로)
    /<r>/crate_cam/semantic_segmentation                    32SC1 정수 라벨 (+ crate_cam/semantic_labels JSON)
    /clock                                                  ROS2PublishClock + IsaacReadSimulationTime

나머지 (Isaac 안의 rclpy, 렌더 스텝마다, stamp = 같은 시뮬레이션 시각)
    /<r>/crate_cam/color/camera_info    직접 계산한 K. Isaac helper는 주점을 W/2, H/2로 내지만
                                        렌더 영상은 (W−1)/2, (H−1)/2와 맞는다 (I1 확인, 0.5 px 차이)
    /sim/ground_truth/<이름>/pose       PoseStamped, frame_id = map (= Isaac world)
    /<r>/mir_stopped, crate_locked, motion_locked   std_msgs/Bool (⚠ 임시 토픽)
    /<r>/mir_moved                      std_msgs/Empty, 정지 → 움직임 순간 1번 (⚠ 임시 토픽)

순수 함수(camera_info_fields, StillDetector, MovedEdge, pose_fields)는 Isaac·ROS 없이
test/test_isaac_ros_logic.py로 시험한다.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Any

import numpy as np

CAMERA_TOPICS = {
    "rgb": "crate_cam/color/image_raw",
    "depth": "crate_cam/aligned_depth_to_color/image_raw_clean",
    "semantic_segmentation": "crate_cam/semantic_segmentation",
}
SEMANTIC_LABELS_TOPIC = "crate_cam/semantic_labels"
CAMERA_INFO_TOPIC = "crate_cam/color/camera_info"
GT_TOPIC = "/sim/ground_truth/{name}/pose"
STATUS_TOPICS = ("mir_stopped", "crate_locked", "motion_locked")


def optical_frame(robot: str) -> str:
    return f"{robot}/crate_cam_color_optical_frame"


# ---------------------------------------------------------------------------
# 순수 함수
# ---------------------------------------------------------------------------
def camera_info_fields(intr) -> dict[str, Any]:
    """Intrinsics(camera_model) → CameraInfo 필드. 왜곡 없음 (plumb_bob, D = 0)."""
    fx, fy, cx, cy = float(intr.fx), float(intr.fy), float(intr.cx), float(intr.cy)
    return {
        "width": int(intr.width), "height": int(intr.height), "distortion_model": "plumb_bob",
        "d": [0.0] * 5,
        "k": [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
        "r": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "p": [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
    }


def matrix_to_quat_xyzw(r: np.ndarray) -> tuple[float, float, float, float]:
    """회전행렬 → quaternion (x, y, z, w), w ≥ 0."""
    r = np.asarray(r, dtype=float)
    tr = np.trace(r)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        w, x, y, z = (r[2, 1] - r[1, 2]) / s, 0.25 * s, (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        w, x, y, z = (r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s, 0.25 * s, (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        w, x, y, z = (r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s, (r[1, 2] + r[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    q /= np.linalg.norm(q)
    if q[3] < 0:
        q = -q
    return tuple(float(v) for v in q)


def pose_fields(t: np.ndarray) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    """4×4 → (위치 xyz, quaternion xyzw)."""
    t = np.asarray(t, dtype=float)
    return tuple(float(v) for v in t[:3, 3]), matrix_to_quat_xyzw(t[:3, :3])


def stamp_fields(sim_time: float) -> tuple[int, int]:
    """초 → (sec, nanosec)."""
    ns = int(round(float(sim_time) * 1e9))
    return ns // 1_000_000_000, ns % 1_000_000_000


@dataclass
class StillParams:
    window_sec: float = 0.5
    translation_m: float = 0.005
    rotation_deg: float = 0.3


class StillDetector:
    """최근 window 동안 이동 < translation, 회전 < rotation이면 정지 (crate_pose.yaml과 같은 기준).

    기록이 window보다 짧으면 정지로 보지 않는다 (시작 직후는 False).
    """

    def __init__(self, params: StillParams | None = None) -> None:
        self.p = params or StillParams()
        self._hist: deque[tuple[float, np.ndarray]] = deque()

    def update(self, t: float, pose: np.ndarray) -> bool:
        pose = np.asarray(pose, dtype=float)
        self._hist.append((float(t), pose))
        while len(self._hist) > 1 and self._hist[1][0] <= t - self.p.window_sec:
            self._hist.popleft()
        if t - self._hist[0][0] < self.p.window_sec - 1e-9:
            return False
        for _, q in self._hist:
            if np.linalg.norm(q[:3, 3] - pose[:3, 3]) >= self.p.translation_m:
                return False
            c = (np.trace(q[:3, :3].T @ pose[:3, :3]) - 1) / 2
            if math.degrees(math.acos(float(np.clip(c, -1.0, 1.0)))) >= self.p.rotation_deg:
                return False
        return True


class MovedEdge:
    """정지 → 움직임으로 바뀌는 순간만 True (mir_moved). 처음 값은 기준으로만 쓴다."""

    def __init__(self) -> None:
        self._prev: bool | None = None

    def update(self, stopped: bool) -> bool:
        fired = self._prev is True and not stopped
        self._prev = bool(stopped)
        return fired


# ---------------------------------------------------------------------------
# Isaac (OmniGraph)
# ---------------------------------------------------------------------------
def build_camera_graph(robot: str, render_product_path: str, graph_path: str | None = None) -> str:
    """로봇 하나의 카메라 발행 그래프: OnPlaybackTick → ROS2CameraHelper × 3 (같은 render product)."""
    import omni.graph.core as og

    graph_path = graph_path or f"/World/ROS/{robot}_crate_cam"
    keys = og.Controller.Keys
    nodes = [("OnTick", "omni.graph.action.OnPlaybackTick")]
    values = []
    connects = []
    for name, (kind, topic) in {"Rgb": ("rgb", CAMERA_TOPICS["rgb"]),
                                "Depth": ("depth", CAMERA_TOPICS["depth"]),
                                "Semantic": ("semantic_segmentation", CAMERA_TOPICS["semantic_segmentation"])}.items():
        nodes.append((name, "isaacsim.ros2.bridge.ROS2CameraHelper"))
        values += [(f"{name}.inputs:type", kind), (f"{name}.inputs:topicName", topic),
                   (f"{name}.inputs:nodeNamespace", robot), (f"{name}.inputs:frameId", optical_frame(robot)),
                   (f"{name}.inputs:renderProductPath", render_product_path),
                   (f"{name}.inputs:frameSkipCount", 0)]
        if kind == "semantic_segmentation":
            values += [(f"{name}.inputs:enableSemanticLabels", True),
                       (f"{name}.inputs:semanticLabelsTopicName", SEMANTIC_LABELS_TOPIC)]
        connects.append(("OnTick.outputs:tick", f"{name}.inputs:execIn"))
    og.Controller.edit({"graph_path": graph_path, "evaluator_name": "execution"},
                       {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: connects})
    return graph_path


def build_clock_graph(graph_path: str = "/World/ROS/clock") -> str:
    import omni.graph.core as og

    keys = og.Controller.Keys
    og.Controller.edit({"graph_path": graph_path, "evaluator_name": "execution"}, {
        keys.CREATE_NODES: [("OnTick", "omni.graph.action.OnPlaybackTick"),
                            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                            ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock")],
        keys.CONNECT: [("OnTick.outputs:tick", "Clock.inputs:execIn"),
                       ("SimTime.outputs:simulationTime", "Clock.inputs:timeStamp")],
    })
    return graph_path


# ---------------------------------------------------------------------------
# Isaac 안의 rclpy 발행기
# ---------------------------------------------------------------------------
class CrateRosPublisher:
    """camera_info, 정답 pose, 임시 상태 토픽. publish()를 렌더 스텝마다 부른다."""

    def __init__(self, robots: list[str], gt_names: list[str], intr, motion_locked: bool = True,
                 still: StillParams | None = None, node_name: str = "isaac_crate_sim") -> None:
        import rclpy
        from geometry_msgs.msg import PoseStamped
        from sensor_msgs.msg import CameraInfo
        from std_msgs.msg import Bool, Empty

        if not rclpy.ok():
            rclpy.init()
        self._msgs = {"PoseStamped": PoseStamped, "CameraInfo": CameraInfo, "Bool": Bool, "Empty": Empty}
        self.node = rclpy.create_node(node_name)
        self.robots = list(robots)
        self.motion_locked = bool(motion_locked)
        self._info = camera_info_fields(intr)
        self._pub_info = {r: self.node.create_publisher(CameraInfo, f"/{r}/{CAMERA_INFO_TOPIC}", 10) for r in robots}
        self._pub_gt = {n: self.node.create_publisher(PoseStamped, GT_TOPIC.format(name=n), 10) for n in gt_names}
        self._pub_status = {(r, k): self.node.create_publisher(Bool, f"/{r}/{k}", 10)
                            for r in robots for k in STATUS_TOPICS}
        self._pub_moved = {r: self.node.create_publisher(Empty, f"/{r}/mir_moved", 10) for r in robots}
        self._still = {r: StillDetector(still) for r in robots}
        self._edge = {r: MovedEdge() for r in robots}
        self.stopped: dict[str, bool] = {r: False for r in robots}
        self.moved_count: dict[str, int] = {r: 0 for r in robots}

    def publish(self, sim_time: float, poses: dict[str, np.ndarray]) -> None:
        """poses: 이름(robot_a, robot_b, harvest) → world(= map) 기준 base_link 4×4."""
        sec, nsec = stamp_fields(sim_time)
        Bool, Empty = self._msgs["Bool"], self._msgs["Empty"]
        for r in self.robots:
            m = self._msgs["CameraInfo"]()
            m.header.stamp.sec, m.header.stamp.nanosec = sec, nsec
            m.header.frame_id = optical_frame(r)
            for k, v in self._info.items():
                setattr(m, k, v)
            self._pub_info[r].publish(m)
        for name, pub in self._pub_gt.items():
            if name not in poses:
                continue
            (x, y, z), (qx, qy, qz, qw) = pose_fields(poses[name])
            m = self._msgs["PoseStamped"]()
            m.header.stamp.sec, m.header.stamp.nanosec = sec, nsec
            m.header.frame_id = "map"
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = qx, qy, qz, qw
            pub.publish(m)
        for r in self.robots:
            if r in poses:
                self.stopped[r] = self._still[r].update(sim_time, poses[r])
                if self._edge[r].update(self.stopped[r]):
                    self.moved_count[r] += 1
                    self._pub_moved[r].publish(Empty())
            for k, val in (("mir_stopped", self.stopped[r]), ("crate_locked", True),
                           ("motion_locked", self.motion_locked)):
                self._pub_status[(r, k)].publish(Bool(data=bool(val)))

    def close(self) -> None:
        try:
            self.node.destroy_node()
        except Exception:  # noqa: BLE001 — 종료 중 오류는 무시
            pass
