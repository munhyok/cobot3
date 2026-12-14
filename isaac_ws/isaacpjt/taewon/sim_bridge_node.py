"""Isaac Sim 1단계 시뮬레이션 시작, M0609 홈 포즈 초기화 및 /sim/ready 발행 브리지 노드.

실행: ~/isaacsim/python.sh isaac_ws/isaacpjt/taewon/sim_bridge_node.py
"""

import argparse
import time
from pathlib import Path
from typing import Optional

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
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.prims import Articulation  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

enable_extension("isaacsim.ros2.bridge")
simulation_app.update()

import rclpy  # noqa: E402
from geometry_msgs.msg import TransformStamped, Twist  # noqa: E402
from pxr import Gf, Usd, UsdGeom  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import Image, JointState  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

# ============================================================
# 3. 상수
# ============================================================
REPO_ROOT = Path(__file__).resolve().parents[3]
_scene_arg = Path(_args.scene)
SCENE_USD = _scene_arg if _scene_arg.is_absolute() else (REPO_ROOT / _scene_arg)
ARTICULATION_CANDIDATES = ("/World/MiR250", "/World/NovaCarter/chassis_link")
M0609_BASE_PRIM = "/World/M0609/base_link"
LINK6_PRIM = "/World/M0609/link_6"
RIGHT_TIP_PRIM = "/World/M0609/right_inner_finger/right_nipper_tip"
LEFT_TIP_PRIM = "/World/M0609/left_inner_finger/left_nipper_tip"
CAMERA_PRIM = "/World/M0609/angle_bracket/realsense_d455/RSD455/Camera_Pseudo_Depth"
M0609_JOINT_NAMES = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
OUTRIGGER_JOINT_NAMES = [
    "outrigger_FL_joint",
    "outrigger_FR_joint",
    "outrigger_RL_joint",
    "outrigger_RR_joint",
]
OUTRIGGER_RETRACT_M = 0.055
OUTRIGGER_EXTEND_M = -0.004
OUTRIGGER_STOP_DELAY_SEC = 0.20
FINGER_JOINT_NAME = "finger_joint"
CUT_TRIGGER_RAD = 1.130
RELEASE_THRESHOLD_RAD = 0.95
CUT_SEARCH_RADIUS_M = 0.12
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
        ov_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self._overview_pub = self.create_publisher(Image, "/sim/overview/image_raw", ov_qos)
        self.overview_view = "iso"
        self._last_moving_time: Optional[float] = None
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(String, "/sim/overview_view", self._on_overview_view, 10)

    def _on_overview_view(self, msg: String) -> None:
        if msg.data in ("iso", "top", "follow"):
            self.overview_view = msg.data

    def publish_overview_image(self, rgba: np.ndarray) -> None:
        """3D 온실 전경 RGB 프레임을 /sim/overview/image_raw로 발행한다."""
        rgb = np.ascontiguousarray(rgba[:, :, :3], dtype=np.uint8)
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "overview_camera"
        msg.height = int(rgb.shape[0])
        msg.width = int(rgb.shape[1])
        msg.encoding = "rgb8"
        msg.is_bigendian = False
        msg.step = int(rgb.shape[1] * 3)
        msg.data = rgb.tobytes()
        self._overview_pub.publish(msg)

    def _on_cmd_vel(self, msg: Twist) -> None:
        """주행 속도 명령이 0이 아닐 때 마지막 이동 시각을 갱신한다."""
        if (
            abs(msg.linear.x) > 0.01
            or abs(msg.linear.y) > 0.01
            or abs(msg.angular.z) > 0.01
        ):
            self._last_moving_time = time.monotonic()

    @property
    def is_stationary(self) -> bool:
        """로봇이 정지 상태인지 여부를 반환한다."""
        if self._last_moving_time is None:
            return True
        return (time.monotonic() - self._last_moving_time) >= OUTRIGGER_STOP_DELAY_SEC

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


class _CutJointController:
    """그리퍼 절단 각도(>= 1.130 rad) 감지 시 근접 딸기의 CutJoint 해제 및 파지/방출을 처리한다."""

    def __init__(self, stage: "Usd.Stage") -> None:
        self._stage = stage
        self._right_tip = stage.GetPrimAtPath(RIGHT_TIP_PRIM)
        self._left_tip = stage.GetPrimAtPath(LEFT_TIP_PRIM)
        self._link6 = stage.GetPrimAtPath(LINK6_PRIM)
        self._berries: list[tuple[str, "Usd.Prim", "Usd.Prim"]] = []
        for prim in stage.Traverse():
            if prim.GetName() != "CutJoint":
                continue
            parent = prim.GetParent()
            fruit = parent.GetChild("Fruit") if parent.IsValid() else None
            if fruit is not None and fruit.IsValid() and prim.HasAttribute("physics:jointEnabled"):
                self._berries.append((str(prim.GetPath()), prim, fruit))

        self._cut_done: set[str] = set()
        self._held: tuple[str, "Usd.Prim", np.ndarray] | None = None
        print(f"[sim_bridge_node] CutJoint 감시 대상 딸기: {len(self._berries)}개", flush=True)

    def _get_tip_world_pos(self, xform_cache: "UsdGeom.XformCache") -> np.ndarray | None:
        if self._right_tip.IsValid() and self._left_tip.IsValid():
            p_r = xform_cache.GetLocalToWorldTransform(self._right_tip).ExtractTranslation()
            p_l = xform_cache.GetLocalToWorldTransform(self._left_tip).ExtractTranslation()
            return 0.5 * (np.array([p_r[0], p_r[1], p_r[2]]) + np.array([p_l[0], p_l[1], p_l[2]]))
        if self._link6.IsValid():
            m = xform_cache.GetLocalToWorldTransform(self._link6)
            p = m.Transform(Gf.Vec3d(0.0, 0.0, 0.244))
            return np.array([p[0], p[1], p[2]])
        return None

    def step(self, finger_rad: float, xform_cache: "UsdGeom.XformCache") -> None:
        tip_pos = self._get_tip_world_pos(xform_cache)
        if tip_pos is None:
            return

        if self._held is not None:
            berry_path, fruit_prim, offset_world = self._held
            if finger_rad < RELEASE_THRESHOLD_RAD:
                fruit_prim.GetAttribute("physics:kinematicEnabled").Set(False)
                print(f"[sim_bridge_node] 딸기 방출(release): {berry_path}", flush=True)
                self._held = None
            else:
                target_world = tip_pos + offset_world
                m_parent = xform_cache.GetLocalToWorldTransform(fruit_prim.GetParent())
                p_local = m_parent.GetInverse().Transform(Gf.Vec3d(*target_world))
                fruit_prim.GetAttribute("xformOp:translate").Set(p_local)
            return

        if finger_rad < CUT_TRIGGER_RAD:
            return

        best: tuple[float, str, "Usd.Prim", "Usd.Prim", np.ndarray] | None = None
        for path_str, cut_prim, fruit_prim in self._berries:
            if path_str in self._cut_done:
                continue
            if not bool(cut_prim.GetAttribute("physics:jointEnabled").Get()):
                continue
            fp = xform_cache.GetLocalToWorldTransform(fruit_prim).ExtractTranslation()
            fruit_pos = np.array([fp[0], fp[1], fp[2]])
            dist = float(np.linalg.norm(fruit_pos - tip_pos))
            if dist <= CUT_SEARCH_RADIUS_M and (best is None or dist < best[0]):
                best = (dist, path_str, cut_prim, fruit_prim, fruit_pos - tip_pos)

        if best is not None:
            dist, path_str, cut_prim, fruit_prim, offset_world = best
            fruit_prim.GetAttribute("physics:kinematicEnabled").Set(True)
            cut_prim.GetAttribute("physics:jointEnabled").Set(False)
            self._cut_done.add(path_str)
            self._held = (path_str, fruit_prim, offset_world)
            print(f"[sim_bridge_node] 딸기 절단 및 파지: {path_str} (dist={dist*100:.1f} cm)", flush=True)


def main() -> None:
    """USD 씬을 열고 물리 스텝과 ROS 2 콜백을 병행 실행한다."""
    if not SCENE_USD.exists():
        raise FileNotFoundError(f"씬 파일을 찾을 수 없습니다: {SCENE_USD}")

    print(f"[sim_bridge_node] 씬 로드: {SCENE_USD}", flush=True)
    omni.usd.get_context().open_stage(str(SCENE_USD))
    world = World(stage_units_in_meters=1.0)
    world.reset()

    stage = omni.usd.get_context().get_stage()
    art_prim = next(
        (p for p in ARTICULATION_CANDIDATES if stage.GetPrimAtPath(p).IsValid()),
        ARTICULATION_CANDIDATES[-1],
    )
    print(f"[sim_bridge_node] Articulation prim: {art_prim}", flush=True)
    art = Articulation(art_prim)
    art.initialize()
    dof_names = list(art.dof_names)
    m0609_indices = [dof_names.index(name) for name in M0609_JOINT_NAMES if name in dof_names]
    outrigger_indices = [
        dof_names.index(name) for name in OUTRIGGER_JOINT_NAMES if name in dof_names
    ]
    finger_idx = dof_names.index(FINGER_JOINT_NAME) if FINGER_JOINT_NAME in dof_names else None
    print(
        f"[sim_bridge_node] M0609 관절 인덱스: {m0609_indices}, "
        f"finger_idx={finger_idx}, outrigger_indices={outrigger_indices}",
        flush=True,
    )

    rclpy.init()
    node = SimBridgeNode()
    cut_ctrl = _CutJointController(stage)
    m0609_prim = stage.GetPrimAtPath(M0609_BASE_PRIM)
    cam_prim = stage.GetPrimAtPath(CAMERA_PRIM)
    robot_base_prim = stage.GetPrimAtPath("/World/MiR250/base_link")
    if not robot_base_prim.IsValid():
        robot_base_prim = stage.GetPrimAtPath("/World/NovaCarter/chassis_link")

    # 3D 디지털 트윈 전경 카메라 (/World/OverviewCamera -> /sim/overview/image_raw)
    ov_cam = UsdGeom.Camera.Define(stage, "/World/OverviewCamera")
    ov_cam.GetFocalLengthAttr().Set(16.0)
    ov_xf = UsdGeom.Xformable(ov_cam.GetPrim())
    ov_xf.ClearXformOpOrder()
    ov_mat_op = ov_xf.AddTransformOp()
    ov_mat_op.Set(
        Gf.Matrix4d().SetLookAt(
            Gf.Vec3d(-3.2, -5.2, 4.6), Gf.Vec3d(2.3, 0.2, 0.5), Gf.Vec3d(0.0, 0.0, 1.0)
        ).GetInverse()
    )
    ov_rp = rep.create.render_product("/World/OverviewCamera", (854, 480))
    ov_ann = rep.AnnotatorRegistry.get_annotator("rgb")
    ov_ann.attach([ov_rp])
    last_ov_view = "iso"

    xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    opt_to_usd = Gf.Matrix4d(Gf.Vec4d(1.0, -1.0, -1.0, 1.0))
    print("[sim_bridge_node] rclpy 초기화 완료, is_running=", simulation_app.is_running(), flush=True)
    step_count = 0
    ready_sent = False
    outrigger_deployed: Optional[bool] = None

    try:
        while simulation_app.is_running():
            if not ready_sent and len(m0609_indices) == len(M0609_JOINT_NAMES):
                _apply_home_pose(art, m0609_indices)
            if len(outrigger_indices) == len(OUTRIGGER_JOINT_NAMES):
                want_deploy = node.is_stationary
                if want_deploy != outrigger_deployed:
                    target = OUTRIGGER_EXTEND_M if want_deploy else OUTRIGGER_RETRACT_M
                    art.set_joint_position_targets(
                        np.full((1, len(outrigger_indices)), target, dtype=np.float32),
                        joint_indices=outrigger_indices,
                    )
                    outrigger_deployed = want_deploy
                    state_str = "전개(고정)" if want_deploy else "수납(주행)"
                    print(f"[sim_bridge_node] 아웃리거 {state_str}: {target:+.3f} m", flush=True)

            world.step(render=True)
            step_count += 1
            if step_count == 1:
                print("[sim_bridge_node] 첫 스텝 완료", flush=True)

            if step_count >= 4 and step_count % 4 == 0:
                if node.overview_view != last_ov_view or node.overview_view == "follow":
                    if node.overview_view == "top":
                        ov_mat_op.Set(
                            Gf.Matrix4d().SetLookAt(
                                Gf.Vec3d(2.1, 0.0, 9.8),
                                Gf.Vec3d(2.1, 0.0, 0.0),
                                Gf.Vec3d(0.0, 1.0, 0.0),
                            ).GetInverse()
                        )
                    elif node.overview_view == "follow" and robot_base_prim.IsValid():
                        xform_cache.Clear()
                        r_pos = xform_cache.GetLocalToWorldTransform(robot_base_prim).ExtractTranslation()
                        ov_mat_op.Set(
                            Gf.Matrix4d().SetLookAt(
                                Gf.Vec3d(r_pos[0] - 2.3, r_pos[1] - 2.3, 2.3),
                                Gf.Vec3d(r_pos[0] + 0.5, r_pos[1], 0.5),
                                Gf.Vec3d(0.0, 0.0, 1.0),
                            ).GetInverse()
                        )
                    else:
                        ov_mat_op.Set(
                            Gf.Matrix4d().SetLookAt(
                                Gf.Vec3d(-3.2, -5.2, 4.6),
                                Gf.Vec3d(2.3, 0.2, 0.5),
                                Gf.Vec3d(0.0, 0.0, 1.0),
                            ).GetInverse()
                        )
                    last_ov_view = node.overview_view

                ov_data = ov_ann.get_data()
                if ov_data is not None and getattr(ov_data, "ndim", 0) == 3:
                    node.publish_overview_image(ov_data)

            if m0609_prim.IsValid() and cam_prim.IsValid():
                xform_cache.Clear()
                m_m0609 = xform_cache.GetLocalToWorldTransform(m0609_prim)
                m_cam = xform_cache.GetLocalToWorldTransform(cam_prim)
                node.publish_camera_tf(opt_to_usd * m_cam * m_m0609.GetInverse())

            pos = art.get_joint_positions()
            vel = art.get_joint_velocities()
            if pos is not None and vel is not None:
                node.publish_joint_states(dof_names, pos, vel)
                if finger_idx is not None:
                    cut_ctrl.step(float(pos.reshape(-1)[finger_idx]), xform_cache)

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
