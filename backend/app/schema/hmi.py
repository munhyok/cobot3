from typing import Literal

from pydantic import BaseModel, Field

HmiAction = Literal[
    "estop",
    "cmd_vel",
    "resume_patrol",
    "arm_left",
    "arm_right",
    "arm_home",
    "gripper_open",
    "gripper_cut",
    "outrigger_up",
    "outrigger_down",
    "set_view",
]

OverviewView = Literal["iso", "top", "follow", "2d"]


class HmiCommandRequest(BaseModel):
    """HMI web console control command payload."""

    action: HmiAction
    linear_x: float = 0.0
    angular_z: float = 0.0
    view: OverviewView = "iso"


class HmiCommandResponse(BaseModel):
    ok: bool = True
    action: HmiAction
    ros_active: bool
    dispatched: bool = False


class HmiTelemetryPayload(BaseModel):
    """Real-time robot telemetry pushed over WebSocket to the HMI."""

    ros_connected: bool
    x: float
    y: float
    yaw_deg: float
    vel: float
    zone_active: bool
    exception_code: int
    joints: list[int] = Field(min_length=6, max_length=6)
    has_camera: bool
    has_overview: bool
    backend_ok: bool = True
    mongo_ok: bool = False
