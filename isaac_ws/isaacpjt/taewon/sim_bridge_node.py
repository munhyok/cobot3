"""Isaac Sim 1단계 시뮬레이션 시작, M0609 홈 포즈 초기화 및 /sim/ready 발행 브리지 노드.

실행: ~/isaacsim/python.sh isaac_ws/isaacpjt/taewon/sim_bridge_node.py
"""

import argparse
from pathlib import Path

# ============================================================
# 1. 앱 시작 (Isaac 모듈보다 먼저)
# ============================================================
_parser = argparse.ArgumentParser(description="Isaac Sim 1단계 ROS 2 브리지 노드")
_parser.add_argument("--headless", action="store_true", help="헤드리스 모드로 실행")
_parser.add_argument("--max-steps", type=int, default=0, help="최대 스텝 수 (0이면 무제한)")
_parser.add_argument(
    "--scene",
    type=str,
    default="world/1m_test_integration1.usd",
    help="로드할 USD 씬 경로 (저장소 루트 기준 상대 경로 또는 절대 경로)",
)
_args, _ = _parser.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": _args.headless})

# ============================================================
# 2. Isaac 모듈 및 ROS 2 브리지 로드
# ============================================================
import numpy as np  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import Articulation  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import rclpy  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from pxr import Gf, Usd, UsdGeom  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

# ============================================================
# 3. 상수
# ============================================================
REPO_ROOT = Path(__file__).resolve().parents[3]
_scene_arg = Path(_args.scene)
SCENE_USD = _scene_arg if _scene_arg.is_absolute() else (REPO_ROOT / _scene_arg)
ARTICULATION_PRIM = "/World/NovaCarter/chassis_link"
M0609_BASE_PRIM = "/World/M0609/base_link"
CAMERA_PRIM = "/World/M0609/angle_bracket/realsense_d455/RSD455/Camera_Pseudo_Depth"
M0609_JOINT_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
HOME_POSE_RAD = [
    0.0,
    float(np.radians(-25.0)),
    float(np.radians(95.0)),
    0.0,
    float(np.radians(-5.0)),
    float(np.pi / 2.0),
]  # rad (전방 진입 홈 포즈, 카메라 상향)
STABILIZE_STEPS = 60  # 약 1~2초 안정화 대기 스텝
READY_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


# ============================================================
# 4. ROS 2 노드 클래스
# ============================================================
class SimBridgeNode(Node):
    """시뮬레이션 안정화 완료 후 /sim/ready 신호를 발행한다."""

    def __init__(self) -> None:
        super().__init__("sim_bridge_node")
        self._ready_pub = self.create_publisher(Bool, "sim/ready", READY_QOS)
        self._tf_pub = self.create_publisher(TFMessage, "/tf", 10)
        self._joint_state_pub = self.create_publisher(JointState, "/joint_states", 10)

    def publish_joint_states(self, dof_names: list, positions: np.ndarray, velocities: np.ndarray) -> None:
        """현재 Articulation 관절 상태를 /joint_states로 발행한다."""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(dof_names)
        msg.position = [float(v) for v in positions.reshape(-1)]
        msg.velocity = [float(v) for v in velocities.reshape(-1)]
        self._joint_state_pub.publish(msg)

    def publish_camera_tf(self, m_rel: "Gf.Matrix4d") -> None:
        """m0609_base -> camera_color_optical_frame 동적 TF를 /tf에 발행한다."""
        tr = m_rel.ExtractTranslation()
        quat = m_rel.ExtractRotationQuat()
        imag = quat.GetImaginary()

        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = "m0609_base"
        tf_msg.child_frame_id = "camera_color_optical_frame"
        tf_msg.transform.translation.x = float(tr[0])
        tf_msg.transform.translation.y = float(tr[1])
        tf_msg.transform.translation.z = float(tr[2])
        tf_msg.transform.rotation.x = float(imag[0])
        tf_msg.transform.rotation.y = float(imag[1])
        tf_msg.transform.rotation.z = float(imag[2])
        tf_msg.transform.rotation.w = float(quat.GetReal())
        self._tf_pub.publish(TFMessage(transforms=[tf_msg]))

    def publish_ready(self, ready: bool) -> None:
        """시뮬레이션 준비 완료 상태를 발행한다."""
        self._ready_pub.publish(Bool(data=ready))
        self.get_logger().info(f"sim/ready 발행: {ready}")
        print(f"[sim_bridge_node] sim/ready 발행: {ready}", flush=True)


# ============================================================
# 5. 메인 루프
# ============================================================
def _apply_home_pose(art: Articulation, joint_indices: list) -> None:
    """M0609 관절을 초기 홈 포즈(rad)로 유지한다."""
    home_rad = np.array(HOME_POSE_RAD, dtype=np.float32).reshape(1, -1)
    art.set_joint_position_targets(home_rad, joint_indices=joint_indices)


def main() -> None:
    """USD 씬을 열고 물리 스텝과 ROS 2 콜백을 병행 실행한다."""
    if not SCENE_USD.exists():
        raise FileNotFoundError(f"씬 파일을 찾을 수 없습니다: {SCENE_USD}")

    print(f"[sim_bridge_node] 씬 로드: {SCENE_USD}", flush=True)
    omni.usd.get_context().open_stage(str(SCENE_USD))
    world = World(stage_units_in_meters=1.0)
    world.reset()

    art = Articulation(ARTICULATION_PRIM)
    art.initialize()
    dof_names = list(art.dof_names)
    m0609_indices = [dof_names.index(name) for name in M0609_JOINT_NAMES if name in dof_names]
    print(f"[sim_bridge_node] M0609 관절 인덱스: {m0609_indices}", flush=True)

    rclpy.init()
    node = SimBridgeNode()
    stage = omni.usd.get_context().get_stage()
    m0609_prim = stage.GetPrimAtPath(M0609_BASE_PRIM)
    cam_prim = stage.GetPrimAtPath(CAMERA_PRIM)
    xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    opt_to_usd = Gf.Matrix4d(Gf.Vec4d(1.0, -1.0, -1.0, 1.0))
    print("[sim_bridge_node] rclpy 초기화 완료, is_running=", simulation_app.is_running(), flush=True)
    step_count = 0
    ready_sent = False

    try:
        while simulation_app.is_running():
            if not ready_sent and len(m0609_indices) == len(M0609_JOINT_NAMES):
                _apply_home_pose(art, m0609_indices)

            world.step(render=not _args.headless)
            step_count += 1
            if step_count == 1:
                print("[sim_bridge_node] 첫 스텝 완료", flush=True)

            if m0609_prim.IsValid() and cam_prim.IsValid():
                xform_cache.Clear()
                m_m0609 = xform_cache.GetLocalToWorldTransform(m0609_prim)
                m_cam = xform_cache.GetLocalToWorldTransform(cam_prim)
                node.publish_camera_tf(opt_to_usd * m_cam * m_m0609.GetInverse())

            pos = art.get_joint_positions()
            vel = art.get_joint_velocities()
            if pos is not None and vel is not None:
                node.publish_joint_states(dof_names, pos, vel)

            if not ready_sent and step_count >= STABILIZE_STEPS:
                node.publish_ready(True)
                ready_sent = True

            rclpy.spin_once(node, timeout_sec=0.0)

            if _args.max_steps > 0 and step_count >= _args.max_steps:
                break
    except Exception:
        import traceback
        traceback.print_exc()
    finally:
        node.destroy_node()
        rclpy.shutdown()
        simulation_app.close()


if __name__ == "__main__":
    main()
