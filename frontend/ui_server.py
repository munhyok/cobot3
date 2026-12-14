"""딸기농장 관제 Web UI 서버 & ROS 2 / FastAPI 브리지.

실행:
  ~/cobot3-taewon/backend/.venv/bin/uvicorn ui_server:app --app-dir ~/cobot3-taewon/frontend --host 0.0.0.0 --port 8080
"""

import asyncio
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any, Dict, Optional
import urllib.request

if "/usr/lib/python3/dist-packages" not in sys.path:
    sys.path.append("/usr/lib/python3/dist-packages")

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

try:
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import Bool, Int32, String
    from std_srvs.srv import Trigger

    ROS_AVAILABLE = True
except ImportError as exc:
    print(f"[ui_server] ROS 2 비활성 모드 (ImportError: {exc})", flush=True)
    ROS_AVAILABLE = False

FRONTEND_DIR = Path(__file__).resolve().parent
BACKEND_HEALTH_URL = "http://127.0.0.1:8000/api/v1/health"


class CommandPayload(BaseModel):
    action: str
    linear_x: float = 0.0
    angular_z: float = 0.0
    view: str = "iso"


class SharedTelemetry:
    """ROS 2 스레드와 FastAPI 비동기 루프 간 상태 공유 객체."""

    def __init__(self) -> None:
        self.ros_connected = False
        self.x = -1.50
        self.y = 1.92
        self.yaw_deg = 0.0
        self.vel = 0.0
        self.zone_active = False
        self.exception_code = 0
        self.joints = [78, -25, 95, 0, 50, 90]
        self.latest_jpeg: Optional[bytes] = None
        self.latest_overview_jpeg: Optional[bytes] = None
        self.last_ros_rx = 0.0


telemetry = SharedTelemetry()
ros_bridge_node: Optional[Any] = None


if ROS_AVAILABLE:

    class UiBridgeNode(Node):
        """ROS 2 토픽/서비스를 웹 UI와 연결하는 경량 브리지 노드."""

        def __init__(self) -> None:
            super().__init__("ui_bridge_node")
            qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=2,
            )
            self._cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self._manual_pub = self.create_publisher(Bool, "/nav/manual_override", 10)
            self._joint_cmd_pub = self.create_publisher(JointState, "/joint_command", 10)
            self._ov_view_pub = self.create_publisher(String, "/sim/overview_view", 10)
            self._resume_cli = self.create_client(Trigger, "/nav/resume_patrol")
            self._right_cli = self.create_client(Trigger, "/arm/switch_to_right_scan")
            self._left_cli = self.create_client(Trigger, "/arm/restore_left_scan")

            self.create_subscription(Odometry, "/odom", self._on_odom, qos)
            self.create_subscription(Bool, "/zone/active", self._on_zone, 10)
            self.create_subscription(Int32, "/nav/exception_code", self._on_exc, 10)
            self.create_subscription(JointState, "/joint_states", self._on_joints, qos)
            self.create_subscription(Image, "/camera/color/image_raw", self._on_image, qos)
            self.create_subscription(Image, "/sim/overview/image_raw", self._on_overview, qos)

        def _on_odom(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            telemetry.x = float(p.x)
            telemetry.y = float(p.y)
            telemetry.yaw_deg = math.degrees(math.atan2(siny, cosy))
            telemetry.vel = abs(float(msg.twist.twist.linear.x))
            telemetry.last_ros_rx = time.monotonic()

        def _on_zone(self, msg: Bool) -> None:
            telemetry.zone_active = bool(msg.data)

        def _on_exc(self, msg: Int32) -> None:
            telemetry.exception_code = int(msg.data)

        def _on_joints(self, msg: JointState) -> None:
            name_map = dict(zip(msg.name, msg.position))
            names = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
            if all(n in name_map for n in names):
                telemetry.joints = [round(math.degrees(name_map[n])) for n in names]

        def _encode_jpeg(self, msg: Image, quality: int = 75) -> Optional[bytes]:
            try:
                import cv2  # type: ignore
                import numpy as np

                arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
                if msg.encoding == "rgb8":
                    arr = arr[:, :, ::-1]
                ok, enc = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
                return enc.tobytes() if ok else None
            except Exception:
                return None

        def _on_image(self, msg: Image) -> None:
            jpg = self._encode_jpeg(msg, 75)
            if jpg:
                telemetry.latest_jpeg = jpg

        def _on_overview(self, msg: Image) -> None:
            jpg = self._encode_jpeg(msg, 80)
            if jpg:
                telemetry.latest_overview_jpeg = jpg

        def publish_overview_view(self, view: str) -> None:
            self._ov_view_pub.publish(String(data=view))

        def publish_cmd_vel(self, linear_x: float, angular_z: float) -> None:
            self._manual_pub.publish(Bool(data=True))
            t = Twist()
            t.linear.x = float(linear_x)
            t.angular.z = float(angular_z)
            self._cmd_vel_pub.publish(t)

        def publish_joints_deg(self, degs: list) -> None:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
            msg.position = [math.radians(float(d)) for d in degs]
            self._joint_cmd_pub.publish(msg)

        def publish_gripper(self, pos_rad: float) -> None:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = ["finger_joint"]
            msg.position = [float(pos_rad)]
            self._joint_cmd_pub.publish(msg)

        def call_trigger(self, target: str) -> bool:
            cli = {
                "resume_patrol": self._resume_cli,
                "arm_right": self._right_cli,
                "arm_left": self._left_cli,
            }.get(target)
            if cli and cli.service_is_ready():
                cli.call_async(Trigger.Request())
                return True
            return False


def _start_ros_thread() -> None:
    global ros_bridge_node
    if not ROS_AVAILABLE:
        return
    try:
        rclpy.init()
        ros_bridge_node = UiBridgeNode()
        rclpy.spin(ros_bridge_node)
    except Exception:
        pass


app = FastAPI(title="딸기농장 관제 HMI")


@app.on_event("startup")
async def startup_event() -> None:
    if ROS_AVAILABLE:
        threading.Thread(target=_start_ros_thread, daemon=True).start()


def _check_backend_ok() -> bool:
    try:
        with urllib.request.urlopen(BACKEND_HEALTH_URL, timeout=0.3) as resp:
            return resp.status == 200
    except Exception:
        return False


@app.get("/")
async def index() -> FileResponse:
    return FileResponse(FRONTEND_DIR / "index.html")


@app.post("/api/command")
async def handle_command(payload: CommandPayload) -> Dict[str, Any]:
    if ros_bridge_node is not None:
        if payload.action == "estop":
            ros_bridge_node.publish_cmd_vel(0.0, 0.0)
        elif payload.action == "cmd_vel":
            ros_bridge_node.publish_cmd_vel(payload.linear_x, payload.angular_z)
        elif payload.action == "resume_patrol":
            ros_bridge_node.call_trigger("resume_patrol")
        elif payload.action == "arm_left":
            if not ros_bridge_node.call_trigger("arm_left"):
                ros_bridge_node.publish_joints_deg([78.0, -25.0, 95.0, 0.0, 50.0, 90.0])
        elif payload.action == "arm_right":
            if not ros_bridge_node.call_trigger("arm_right"):
                ros_bridge_node.publish_joints_deg([-78.0, -25.0, 95.0, 0.0, 50.0, 90.0])
        elif payload.action == "arm_home":
            ros_bridge_node.publish_joints_deg([0.0, 0.0, 90.0, 0.0, 90.0, 0.0])
        elif payload.action == "gripper_open":
            ros_bridge_node.publish_gripper(0.0)
        elif payload.action == "gripper_cut":
            ros_bridge_node.publish_gripper(1.15)
        elif payload.action == "set_view":
            ros_bridge_node.publish_overview_view(payload.view)
    return {"ok": True, "action": payload.action, "ros_active": ros_bridge_node is not None}


@app.get("/api/camera.mjpeg")
async def camera_mjpeg() -> StreamingResponse:
    async def gen():
        while True:
            if telemetry.latest_jpeg:
                yield (
                    b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                    + telemetry.latest_jpeg
                    + b"\r\n"
                )
            await asyncio.sleep(0.08)

    return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")


@app.get("/api/overview.mjpeg")
async def overview_mjpeg() -> StreamingResponse:
    async def gen():
        while True:
            if telemetry.latest_overview_jpeg:
                yield (
                    b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                    + telemetry.latest_overview_jpeg
                    + b"\r\n"
                )
            await asyncio.sleep(0.08)

    return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")


@app.websocket("/ws/telemetry")
async def ws_telemetry(ws: WebSocket) -> None:
    await ws.accept()
    try:
        while True:
            ros_ok = (time.monotonic() - telemetry.last_ros_rx) < 2.0
            await ws.send_json(
                {
                    "ros_connected": ros_ok,
                    "x": telemetry.x,
                    "y": telemetry.y,
                    "yaw_deg": telemetry.yaw_deg,
                    "vel": telemetry.vel,
                    "zone_active": telemetry.zone_active,
                    "exception_code": telemetry.exception_code,
                    "joints": telemetry.joints,
                    "has_camera": telemetry.latest_jpeg is not None,
                    "has_overview": telemetry.latest_overview_jpeg is not None,
                    "backend_ok": _check_backend_ok(),
                }
            )
            await asyncio.sleep(0.15)
    except WebSocketDisconnect:
        pass


app.mount("/", StaticFiles(directory=FRONTEND_DIR), name="static")
