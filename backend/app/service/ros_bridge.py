from dataclasses import dataclass
import json
import logging
import math
import sys
import threading
import time
from typing import Any

from app.core.config import settings
from app.schema.hmi import HmiCommandRequest

logger = logging.getLogger(__name__)

for extra_path in settings.ROS_EXTRA_SYS_PATHS:
    if extra_path and extra_path not in sys.path:
        sys.path.append(extra_path)

try:
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import Bool, Int32, String
    from std_srvs.srv import Trigger

    ROS_AVAILABLE = True
except ImportError as exc:
    logger.info("ROS 2 bridge disabled (ImportError: %s)", exc)
    ROS_AVAILABLE = False

ARM_JOINT_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
ARM_LEFT_PRESET_DEG = [78.0, -25.0, 95.0, 0.0, 50.0, 90.0]
ARM_RIGHT_PRESET_DEG = [-78.0, -25.0, 95.0, 0.0, 50.0, 90.0]
ARM_HOME_PRESET_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]


@dataclass(slots=True)
class RawImageFrame:
    data: bytes
    width: int
    height: int
    encoding: str
    seq: int


def encode_jpeg_frame(frame: RawImageFrame, quality: int = 75) -> bytes | None:
    """Encode a raw ROS Image frame to JPEG bytes on demand."""
    try:
        import cv2  # type: ignore
        import numpy as np

        encoding = frame.encoding.lower()
        if encoding in ("rgb8", "bgr8"):
            channels = 3
        elif encoding in ("rgba8", "bgra8"):
            channels = 4
        elif encoding == "mono8":
            channels = 1
        else:
            return None

        expected = frame.width * frame.height * channels
        if len(frame.data) < expected:
            return None

        if channels == 1:
            arr = np.frombuffer(frame.data, dtype=np.uint8, count=expected).reshape(
                frame.height, frame.width
            )
        else:
            arr = np.frombuffer(frame.data, dtype=np.uint8, count=expected).reshape(
                frame.height, frame.width, channels
            )
            if encoding == "rgb8":
                arr = arr[:, :, ::-1]
            elif encoding == "rgba8":
                arr = cv2.cvtColor(arr, cv2.COLOR_RGBA2BGR)
            elif encoding == "bgra8":
                arr = cv2.cvtColor(arr, cv2.COLOR_BGRA2BGR)

        ok, enc = cv2.imencode(".jpg", arr, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        return enc.tobytes() if ok else None
    except Exception:
        logger.debug("JPEG encoding failed", exc_info=True)
        return None


class TelemetryStore:
    """Thread-safe shared state between the ROS 2 executor thread and FastAPI loop."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._x = -1.50
        self._y = 1.92
        self._yaw_deg = 0.0
        self._vel = 0.0
        self._zone_active = False
        self._exception_code = 0
        self._joints = [78, -25, 95, 0, 50, 90]
        self._last_ros_rx = 0.0

        self._camera_raw: RawImageFrame | None = None
        self._camera_seq = 0
        self._camera_jpeg_cache: tuple[int, bytes] | None = None

        self._overview_raw: RawImageFrame | None = None
        self._overview_seq = 0
        self._overview_jpeg_cache: tuple[int, bytes] | None = None

        self._order_raw: RawImageFrame | None = None
        self._order_seq = 0
        self._order_jpeg_cache: tuple[int, bytes] | None = None
        self._ystation_top_raw: RawImageFrame | None = None
        self._ystation_top_seq = 0
        self._ystation_top_jpeg_cache: tuple[int, bytes] | None = None
        self._loaders: dict[str, dict[str, Any]] = {}

    def update_odom(self, x: float, y: float, yaw_deg: float, vel: float) -> None:
        with self._lock:
            self._x = x
            self._y = y
            self._yaw_deg = yaw_deg
            self._vel = vel
            self._last_ros_rx = time.monotonic()

    def update_zone(self, active: bool) -> None:
        with self._lock:
            self._zone_active = active

    def update_exception_code(self, code: int) -> None:
        with self._lock:
            self._exception_code = code

    def update_joints(self, joints: list[int]) -> None:
        with self._lock:
            self._joints = joints

    def update_camera_raw(self, data: bytes, width: int, height: int, encoding: str) -> None:
        with self._lock:
            self._camera_seq += 1
            self._camera_raw = RawImageFrame(
                data=data,
                width=width,
                height=height,
                encoding=encoding,
                seq=self._camera_seq,
            )

    def update_overview_raw(self, data: bytes, width: int, height: int, encoding: str) -> None:
        with self._lock:
            self._overview_seq += 1
            self._overview_raw = RawImageFrame(
                data=data,
                width=width,
                height=height,
                encoding=encoding,
                seq=self._overview_seq,
            )

    def update_order_raw(self, data: bytes, width: int, height: int, encoding: str) -> None:
        with self._lock:
            self._order_seq += 1
            self._order_raw = RawImageFrame(
                data=data,
                width=width,
                height=height,
                encoding=encoding,
                seq=self._order_seq,
            )

    def update_ystation_top_raw(self, data: bytes, width: int, height: int, encoding: str) -> None:
        with self._lock:
            self._ystation_top_seq += 1
            self._ystation_top_raw = RawImageFrame(
                data=data,
                width=width,
                height=height,
                encoding=encoding,
                seq=self._ystation_top_seq,
            )

    def update_loader(
        self,
        robot_id: str,
        x: float,
        y: float,
        yaw: float,
        state: str | None = None,
        slot: str | None = None,
    ) -> None:
        key = "front" if robot_id == "loader_front" else ("back" if robot_id == "loader_back" else None)
        if key is None:
            return
        with self._lock:
            prev = self._loaders.get(key) or {}
            self._loaders[key] = {
                "x": x,
                "y": y,
                "yaw": yaw,
                "state": state or prev.get("state") or "FOLLOW",
                "slot": slot if slot is not None else prev.get("slot"),
                "rx_mono": time.monotonic(),
            }

    def is_ros_connected(self) -> bool:
        with self._lock:
            return (time.monotonic() - self._last_ros_rx) < settings.ROS_CONNECTED_TIMEOUT_SEC

    def snapshot(self, mongo_ok: bool) -> dict[str, Any]:
        now_mono = time.monotonic()
        with self._lock:
            ros_ok = (now_mono - self._last_ros_rx) < settings.ROS_CONNECTED_TIMEOUT_SEC
            loaders_out: dict[str, Any] = {}
            for key, info in self._loaders.items():
                age = now_mono - float(info.get("rx_mono", 0.0))
                if age < 5.0:
                    loaders_out[key] = {
                        "x": info["x"],
                        "y": info["y"],
                        "yaw": info["yaw"],
                        "state": info["state"],
                        "slot": info["slot"],
                        "age_ms": int(age * 1000),
                    }
            return {
                "ros_connected": ros_ok,
                "x": self._x,
                "y": self._y,
                "yaw_deg": self._yaw_deg,
                "vel": self._vel,
                "zone_active": self._zone_active,
                "exception_code": self._exception_code,
                "joints": list(self._joints),
                "loaders": loaders_out,
                "has_camera": self._camera_seq > 0,
                "has_overview": self._overview_seq > 0,
                "has_harvest_order": self._order_seq > 0,
                "has_ystation_top": self._ystation_top_seq > 0,
                "backend_ok": True,
                "mongo_ok": mongo_ok,
            }

    def get_encoded_frame(
        self, stream: str, last_seq: int, quality: int
    ) -> tuple[bytes | None, int]:
        """Return (jpeg_bytes, new_seq) if a newer frame is available; lazily encodes & caches."""
        with self._lock:
            if stream == "overview":
                raw, cache = self._overview_raw, self._overview_jpeg_cache
            elif stream == "harvest_order":
                raw, cache = self._order_raw, self._order_jpeg_cache
            elif stream == "ystation_top":
                raw, cache = self._ystation_top_raw, self._ystation_top_jpeg_cache
            else:
                raw, cache = self._camera_raw, self._camera_jpeg_cache
            if raw is None or raw.seq == last_seq:
                return None, last_seq
            if cache is not None and cache[0] == raw.seq:
                return cache[1], cache[0]
            frame_to_encode = raw

        jpeg = encode_jpeg_frame(frame_to_encode, quality=quality)
        if jpeg is None:
            return None, last_seq

        with self._lock:
            if stream == "overview":
                self._overview_jpeg_cache = (frame_to_encode.seq, jpeg)
            elif stream == "harvest_order":
                self._order_jpeg_cache = (frame_to_encode.seq, jpeg)
            elif stream == "ystation_top":
                self._ystation_top_jpeg_cache = (frame_to_encode.seq, jpeg)
            else:
                self._camera_jpeg_cache = (frame_to_encode.seq, jpeg)
        return jpeg, frame_to_encode.seq


if ROS_AVAILABLE:

    class UiBridgeNode(Node):
        """Lightweight ROS 2 bridge node connecting topics/services to the FastAPI HMI."""

        def __init__(self, store: TelemetryStore) -> None:
            super().__init__(settings.ROS_NODE_NAME)
            self._store = store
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
            self.create_subscription(
                Odometry,
                "/loader_front/odom",
                lambda msg: self._on_loader_odom("loader_front", msg),
                qos,
            )
            self.create_subscription(
                Odometry,
                "/loader_back/odom",
                lambda msg: self._on_loader_odom("loader_back", msg),
                qos,
            )
            self.create_subscription(Bool, "/zone/active", self._on_zone, 10)
            self.create_subscription(String, "/zone/active_id", self._on_zone_id, 10)
            self.create_subscription(Int32, "/nav/exception_code", self._on_exc, 10)
            self.create_subscription(JointState, "/joint_states", self._on_joints, qos)
            self.create_subscription(Image, "/camera/color/image_raw", self._on_image, qos)
            self.create_subscription(Image, "/sim/overview/image_raw", self._on_overview, qos)
            self.create_subscription(Image, "/sim/ystation_top/image_raw", self._on_ystation_top, qos)
            self.create_subscription(Image, "/zone/harvest_order_image", self._on_harvest_order, 10)
            self.create_subscription(String, "/db/exchange_event", self._on_exchange_event, 20)

        def _on_exchange_event(self, msg: String) -> None:
            try:
                ev = json.loads(msg.data)
            except ValueError:
                return
            kind = ev.get("event")
            rid = str(ev.get("robot_id") or "")
            if kind == "LOADER_NAV":
                nav_map = {
                    "LOADER_FORMATION": "FOLLOW",
                    "LOADER_TO_STATION": "GO_STATION",
                    "LOADER_WAIT_STATION": "WAIT_STATION",
                    "LOADER_DOCKING": "DOCK",
                    "LOADER_EXCHANGING": "TRANSFER",
                    "LOADER_RETURNING": "RETURN",
                }
                st = nav_map.get(str(ev.get("nav_state_code") or ""), None)
                try:
                    self._store.update_loader(
                        rid, float(ev["x"]), float(ev["y"]), float(ev["yaw"]), state=st
                    )
                except (KeyError, TypeError, ValueError):
                    pass
            elif kind == "ROBOT_STATUS":
                pose = ev.get("pose")
                if isinstance(pose, dict) and all(k in pose for k in ("x", "y", "yaw")):
                    try:
                        self._store.update_loader(
                            rid,
                            float(pose["x"]),
                            float(pose["y"]),
                            float(pose["yaw"]),
                            state=str(ev.get("state") or "FOLLOW"),
                            slot=ev.get("formation_position"),
                        )
                    except (TypeError, ValueError):
                        pass

        def _on_loader_odom(self, robot_id: str, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            self._store.update_loader(
                robot_id,
                float(p.x),
                float(p.y),
                math.atan2(siny, cosy),
            )

        def _on_odom(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            siny = 2.0 * (q.w * q.z + q.x * q.y)
            cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            self._store.update_odom(
                x=float(p.x),
                y=float(p.y),
                yaw_deg=math.degrees(math.atan2(siny, cosy)),
                vel=abs(float(msg.twist.twist.linear.x)),
            )

        def _on_zone(self, msg: Bool) -> None:
            self._store.update_zone(bool(msg.data))

        def _on_zone_id(self, msg: String) -> None:
            self._store.update_zone(bool(msg.data.strip()))

        def _on_exc(self, msg: Int32) -> None:
            self._store.update_exception_code(int(msg.data))

        def _on_joints(self, msg: JointState) -> None:
            name_map = dict(zip(msg.name, msg.position))
            if all(n in name_map for n in ARM_JOINT_NAMES):
                self._store.update_joints(
                    [round(math.degrees(name_map[n])) for n in ARM_JOINT_NAMES]
                )

        def _on_image(self, msg: Image) -> None:
            self._store.update_camera_raw(
                data=bytes(msg.data),
                width=int(msg.width),
                height=int(msg.height),
                encoding=str(msg.encoding),
            )

        def _on_overview(self, msg: Image) -> None:
            self._store.update_overview_raw(
                data=bytes(msg.data),
                width=int(msg.width),
                height=int(msg.height),
                encoding=str(msg.encoding),
            )

        def _on_harvest_order(self, msg: Image) -> None:
            self._store.update_order_raw(
                data=bytes(msg.data),
                width=int(msg.width),
                height=int(msg.height),
                encoding=str(msg.encoding),
            )

        def _on_ystation_top(self, msg: Image) -> None:
            self._store.update_ystation_top_raw(
                data=bytes(msg.data),
                width=int(msg.width),
                height=int(msg.height),
                encoding=str(msg.encoding),
            )

        def publish_overview_view(self, view: str) -> None:
            self._ov_view_pub.publish(String(data=view))

        def publish_cmd_vel(self, linear_x: float, angular_z: float) -> None:
            self._manual_pub.publish(Bool(data=True))
            t = Twist()
            t.linear.x = float(linear_x)
            t.angular.z = float(angular_z)
            self._cmd_vel_pub.publish(t)

        def publish_joints_deg(self, degs: list[float]) -> None:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(ARM_JOINT_NAMES)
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


class RosBridgeService:
    """Manages the lifecycle of the background ROS 2 bridge node and command dispatch."""

    def __init__(self) -> None:
        self.store = TelemetryStore()
        self.ros_available = ROS_AVAILABLE
        self._node: Any = None
        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()

    @property
    def ros_active(self) -> bool:
        return self._node is not None

    def update_loader(
        self,
        robot_id: str,
        x: float,
        y: float,
        yaw: float,
        state: str | None = None,
        slot: str | None = None,
    ) -> None:
        key = "front" if robot_id == "loader_front" else ("back" if robot_id == "loader_back" else None)
        if key is None:
            return
        with self._lock:
            prev = self._loaders.get(key) or {}
            self._loaders[key] = {
                "x": x,
                "y": y,
                "yaw": yaw,
                "state": state or prev.get("state") or "FOLLOW",
                "slot": slot if slot is not None else prev.get("slot"),
                "rx_mono": time.monotonic(),
            }

    def is_ros_connected(self) -> bool:
        return self.store.is_ros_connected()

    def start(self) -> None:
        if not settings.ENABLE_ROS_BRIDGE:
            logger.info("ROS 2 bridge disabled by configuration (ENABLE_ROS_BRIDGE=false).")
            return
        if not ROS_AVAILABLE:
            logger.info("ROS 2 runtime not available; HMI running without ROS 2 bridge.")
            return
        if self._thread is not None and self._thread.is_alive():
            return

        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._spin_loop,
            name="ros2-ui-bridge",
            daemon=True,
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._thread = None

    def _spin_loop(self) -> None:
        initialized_here = False
        executor: Any = None
        node: Any = None
        try:
            if not rclpy.ok():
                rclpy.init()
                initialized_here = True
            node = UiBridgeNode(self.store)
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            self._node = node
            logger.info("ROS 2 UI bridge node '%s' started.", settings.ROS_NODE_NAME)

            while not self._stop_event.is_set() and rclpy.ok():
                executor.spin_once(timeout_sec=0.1)
        except Exception:
            logger.exception("ROS 2 UI bridge thread exited with error.")
        finally:
            self._node = None
            if executor is not None:
                if node is not None:
                    try:
                        executor.remove_node(node)
                    except Exception:
                        pass
                try:
                    executor.shutdown()
                except Exception:
                    pass
            if node is not None:
                try:
                    node.destroy_node()
                except Exception:
                    pass
            if initialized_here:
                try:
                    if rclpy.ok():
                        rclpy.shutdown()
                except Exception:
                    pass
            logger.info("ROS 2 UI bridge node stopped.")

    def dispatch_command(self, payload: HmiCommandRequest) -> bool:
        node = self._node
        if node is None:
            return False

        action = payload.action
        if action == "estop":
            node.publish_cmd_vel(0.0, 0.0)
        elif action == "cmd_vel":
            node.publish_cmd_vel(payload.linear_x, payload.angular_z)
        elif action == "resume_patrol":
            node.call_trigger("resume_patrol")
        elif action == "arm_left":
            if not node.call_trigger("arm_left"):
                node.publish_joints_deg(ARM_LEFT_PRESET_DEG)
        elif action == "arm_right":
            if not node.call_trigger("arm_right"):
                node.publish_joints_deg(ARM_RIGHT_PRESET_DEG)
        elif action == "arm_home":
            node.publish_joints_deg(ARM_HOME_PRESET_DEG)
        elif action == "gripper_open":
            node.publish_gripper(0.0)
        elif action == "gripper_cut":
            node.publish_gripper(1.15)
        elif action == "outrigger_down":
            # sim_bridge_node auto-deploys outriggers when base velocity is zero
            node.publish_cmd_vel(0.0, 0.0)
        elif action == "outrigger_up":
            logger.debug("outrigger_up acknowledged (sim_bridge auto-retracts on /cmd_vel).")
        elif action == "set_view":
            node.publish_overview_view(payload.view)
        else:
            return False
        return True


ros_bridge_service = RosBridgeService()
