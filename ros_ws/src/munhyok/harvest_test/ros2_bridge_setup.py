"""ROS2 OmniGraph Bridge setup for M0609 RG2 Cutter harvest unit tests.

Matches existing project conventions (pick_place_cube_ros.usd & Hoteasik grasp_point_detector.py):
  - Publishes  : /clock, /joint_states
                 (when enable_camera=True): /rgb (rgb8 640x640), /depth (32FC1, m),
                 /camera_info, /tf (base_link -> sim_camera optical frame)
  - Subscribes : /joint_command (sensor_msgs/JointState, matched by joint name so
                 all sponge variants including Prismatic (+2 DOFs) work identically!)
"""

from __future__ import annotations

import carb
import omni.graph.core as og
import omni.kit.app
import omni.usd
from pxr import Gf, UsdGeom


def enable_ros2_bridge_extension() -> bool:
    ext_mgr = omni.kit.app.get_app().get_extension_manager()
    for ext_name in ("isaacsim.ros2.bridge", "omni.isaac.ros2_bridge"):
        if ext_mgr.is_extension_enabled(ext_name):
            return True
        try:
            ext_mgr.set_extension_enabled_immediate(ext_name, True)
            if ext_mgr.is_extension_enabled(ext_name):
                return True
        except Exception:
            continue
    carb.log_warn("[ros2_bridge_setup] Could not enable isaacsim.ros2.bridge extension.")
    return False


def _find_wrist_color_camera(stage, robot_prim_path: str) -> str | None:
    """Dynamically locate the wrist D455 color camera prim under robot_prim_path."""
    robot_prim = stage.GetPrimAtPath(robot_prim_path)
    if not robot_prim.IsValid():
        return None
    fallback = None
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not path.startswith(robot_prim_path + "/"):
            continue
        if prim.IsA(UsdGeom.Camera):
            if "Color" in path or "color" in path or "OV9782" in path:
                return path
            if fallback is None:
                fallback = path
    return fallback


def _ensure_optical_frame_prim(stage, camera_prim_path: str, optical_name: str = "sim_camera") -> str:
    """Create child Xform rotated 180 deg around X (USD cam +X/-Y/-Z -> ROS optical +X/+Y/+Z)."""
    opt_path = f"{camera_prim_path}/{optical_name}"
    opt_xf = UsdGeom.Xform.Define(stage, opt_path)
    xf = UsdGeom.Xformable(opt_xf.GetPrim())
    xf.ClearXformOpOrder()
    xf.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Quatf(0.0, 1.0, 0.0, 0.0))
    return opt_path


def create_ros2_harvest_graph(
    robot_prim_path: str = "/World/m0609_rg2_cutter",
    graph_path: str = "/World/Graph/ROS2_HarvestBridge",
    joint_states_topic: str = "/joint_states",
    joint_command_topic: str = "/joint_command",
    clock_topic: str = "/clock",
    enable_camera: bool = False,
    camera_width: int = 640,
    camera_height: int = 640,
    camera_frame_id: str = "sim_camera",
) -> bool:
    """Create OmniGraph connecting M0609 articulation (and optional wrist D455 camera/TF) to ROS2."""
    if not enable_ros2_bridge_extension():
        return False

    articulation_root = f"{robot_prim_path}/root_joint"
    base_link_path = f"{robot_prim_path}/base_link"

    create_nodes = [
        ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
        ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("Context", "isaacsim.ros2.bridge.ROS2Context"),
        ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
        ("PublishJointState", "isaacsim.ros2.bridge.ROS2PublishJointState"),
        ("SubscribeJointState", "isaacsim.ros2.bridge.ROS2SubscribeJointState"),
        ("ArticulationController", "isaacsim.core.nodes.IsaacArticulationController"),
    ]
    set_values = [
        ("Context.inputs:useDomainIDEnvVar", True),
        ("PublishClock.inputs:topicName", clock_topic),
        ("PublishJointState.inputs:topicName", joint_states_topic),
        ("PublishJointState.inputs:targetPrim", [articulation_root]),
        ("SubscribeJointState.inputs:topicName", joint_command_topic),
        ("ArticulationController.inputs:robotPath", articulation_root),
    ]
    connect = [
        ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
        ("OnPlaybackTick.outputs:tick", "PublishJointState.inputs:execIn"),
        ("OnPlaybackTick.outputs:tick", "SubscribeJointState.inputs:execIn"),
        ("OnPlaybackTick.outputs:tick", "ArticulationController.inputs:execIn"),
        ("Context.outputs:context", "PublishClock.inputs:context"),
        ("Context.outputs:context", "PublishJointState.inputs:context"),
        ("Context.outputs:context", "SubscribeJointState.inputs:context"),
        ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
        ("ReadSimTime.outputs:simulationTime", "PublishJointState.inputs:timeStamp"),
        ("SubscribeJointState.outputs:jointNames", "ArticulationController.inputs:jointNames"),
        ("SubscribeJointState.outputs:positionCommand", "ArticulationController.inputs:positionCommand"),
        ("SubscribeJointState.outputs:velocityCommand", "ArticulationController.inputs:velocityCommand"),
        ("SubscribeJointState.outputs:effortCommand", "ArticulationController.inputs:effortCommand"),
    ]

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: create_nodes,
            keys.SET_VALUES: set_values,
            keys.CONNECT: connect,
        },
    )

    cam_prim_path = None
    if enable_camera:
        try:
            stage = omni.usd.get_context().get_stage()
            cam_prim_path = _find_wrist_color_camera(stage, robot_prim_path)
            if cam_prim_path is not None:
                opt_prim_path = _ensure_optical_frame_prim(stage, cam_prim_path, optical_name=camera_frame_id)
                cam_graph_path = f"{graph_path}_Camera"
                og.Controller.edit(
                    {"graph_path": cam_graph_path, "evaluator_name": "execution"},
                    {
                        keys.CREATE_NODES: [
                            ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                            ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                            ("CreateRenderProduct", "isaacsim.core.nodes.IsaacCreateRenderProduct"),
                            ("CameraRgb", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                            ("CameraDepth", "isaacsim.ros2.bridge.ROS2CameraHelper"),
                            ("CameraInfo", "isaacsim.ros2.bridge.ROS2CameraInfoHelper"),
                            ("PublishCameraTF", "isaacsim.ros2.bridge.ROS2PublishTransformTree"),
                        ],
                        keys.SET_VALUES: [
                            ("Context.inputs:useDomainIDEnvVar", True),
                            ("CreateRenderProduct.inputs:cameraPrim", [cam_prim_path]),
                            ("CreateRenderProduct.inputs:width", int(camera_width)),
                            ("CreateRenderProduct.inputs:height", int(camera_height)),
                            ("CameraRgb.inputs:topicName", "/rgb"),
                            ("CameraRgb.inputs:type", "rgb"),
                            ("CameraRgb.inputs:frameId", camera_frame_id),
                            ("CameraDepth.inputs:topicName", "/depth"),
                            ("CameraDepth.inputs:type", "depth"),
                            ("CameraDepth.inputs:frameId", camera_frame_id),
                            ("CameraInfo.inputs:topicName", "/camera_info"),
                            ("CameraInfo.inputs:frameId", camera_frame_id),
                            ("PublishCameraTF.inputs:topicName", "/tf"),
                            ("PublishCameraTF.inputs:parentPrim", [base_link_path]),
                            ("PublishCameraTF.inputs:targetPrims", [opt_prim_path]),
                        ],
                        keys.CONNECT: [
                            ("OnPlaybackTick.outputs:tick", "CreateRenderProduct.inputs:execIn"),
                            ("CreateRenderProduct.outputs:execOut", "CameraRgb.inputs:execIn"),
                            ("CreateRenderProduct.outputs:execOut", "CameraDepth.inputs:execIn"),
                            ("CreateRenderProduct.outputs:execOut", "CameraInfo.inputs:execIn"),
                            ("CreateRenderProduct.outputs:renderProductPath", "CameraRgb.inputs:renderProductPath"),
                            ("CreateRenderProduct.outputs:renderProductPath", "CameraDepth.inputs:renderProductPath"),
                            ("CreateRenderProduct.outputs:renderProductPath", "CameraInfo.inputs:renderProductPath"),
                            ("Context.outputs:context", "CameraRgb.inputs:context"),
                            ("Context.outputs:context", "CameraDepth.inputs:context"),
                            ("Context.outputs:context", "CameraInfo.inputs:context"),
                            ("OnPlaybackTick.outputs:tick", "PublishCameraTF.inputs:execIn"),
                            ("Context.outputs:context", "PublishCameraTF.inputs:context"),
                            ("ReadSimTime.outputs:simulationTime", "PublishCameraTF.inputs:timeStamp"),
                        ],
                    },
                )
            else:
                carb.log_warn(f"[ros2_bridge_setup] No wrist camera prim found under {robot_prim_path}")
        except Exception as exc:
            carb.log_error(f"[ros2_bridge_setup] Camera/TF graph setup failed: {exc}")
            cam_prim_path = None

    cam_msg = (
        f"\n  Cam: /rgb, /depth, /camera_info ({camera_width}x{camera_height}, frame_id={camera_frame_id})"
        f"\n  TF : /tf (base_link -> {camera_frame_id} from {cam_prim_path})"
        if cam_prim_path
        else ""
    )
    print(
        f"[ROS2] Bridge ready at {graph_path}\n"
        f"  Pub: {clock_topic}, {joint_states_topic}\n"
        f"  Sub: {joint_command_topic} (by joint name: joint_1..6, finger_joint){cam_msg}"
    )
    return True
