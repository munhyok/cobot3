from datetime import datetime
from pydantic import BaseModel, Field


class SimSessionCreate(BaseModel):
    session_id: str = Field(..., max_length=64)
    world_file: str
    start_time: datetime | int
    init_duration_ms: float | None = Field(default=None, ge=0)
    status: str = "STARTED"
    error_code: str | None = None


class SimSessionUpdate(BaseModel):
    init_duration_ms: float | None = Field(default=None, ge=0)
    status: str | None = None
    error_code: str | None = None


class NavLogCreate(BaseModel):
    session_id: str = Field(..., max_length=64)
    robot_id: str | None = Field(default=None, max_length=64)
    timestamp: int | datetime
    robot_x: float
    robot_y: float
    yaw: float
    linear_vel: float
    cte_m: float | None = None
    nav_state_code: str


class ZoneEventCreate(BaseModel):
    session_id: str = Field(..., max_length=64)
    zone_id: str = Field(..., max_length=64)
    enter_time: int | datetime
    exit_time: int | datetime | None = None
    frame_count: int | None = Field(default=None, ge=0)
    dropped_frames: int | None = Field(default=None, ge=0)


class DetectionEventCreate(BaseModel):
    session_id: str = Field(..., max_length=64)
    zone_id: str = Field(..., max_length=64)
    timestamp: int | datetime
    detected: bool
    is_ripe: bool | None = None
    in_robot_workspace: bool | None = None
    confidence: float | None = Field(default=None, ge=0, le=1)
    bbox_xywh: list[float] | None = Field(default=None, min_length=4, max_length=4)
    k_of_n_passed: bool | None = None
    inference_ms: float | None = Field(default=None, ge=0)


class StopPoseLogCreate(BaseModel):
    session_id: str = Field(..., max_length=64)
    zone_id: str = Field(..., max_length=64)
    timestamp: int | datetime
    stop_x: float
    stop_y: float
    stop_yaw: float
    target_depth_m: float | None = Field(default=None, ge=0)
    stop_error_mm: float | None = Field(default=None, ge=0)
    is_reachable: bool
    status: str


class ArmLogCreate(BaseModel):
    session_id: str = Field(..., max_length=64)
    robot_id: str | None = Field(default="m0609", max_length=64)
    timestamp: int | datetime
    joint_names: list[str] | None = None
    joint_positions: list[float] = Field(..., min_length=6, max_length=8)
    joint_velocities: list[float] | None = None
    gripper_rad: float | None = None
    zone_id: str | None = Field(default=None, max_length=64)
