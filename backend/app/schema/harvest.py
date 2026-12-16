from typing import Any
from pydantic import BaseModel, Field

from app.model.enums import (
    CrateStatus,
    DamageLabelBy,
    DamageSource,
    DamageType,
    FormationPosition,
    QualityStatus,
    RobotState,
    Severity,
    SlotState,
    WorkStatus,
    WorkType,
)
from app.schema.common import EventEnvelope


class HarvestLogCreate(BaseModel):
    session_id: str
    berry_id: str = Field(..., max_length=64)
    zone_id: str | None = Field(default=None, max_length=64)
    ripeness: float | None = Field(default=None, ge=0, le=1)
    confidence: float | None = Field(default=None, ge=0, le=1)
    bbox: list[float] | None = Field(default=None, min_length=4, max_length=4)
    target_image_ref: str | None = None
    stem_pose_cam: dict[str, Any] | None = None
    stem_pose_base: dict[str, Any] | None = None
    planned_joints: list[float] | None = Field(default=None, min_length=6, max_length=6)
    bbox_offset_px: list[float] | None = Field(default=None, min_length=2, max_length=2)
    reapproach_count: int = Field(default=0, ge=0)
    shake_retry_count: int = Field(default=0, ge=0)
    recompute_count: int = Field(default=0, ge=0, le=3)
    status: str | None = None
    fail_reason: str | None = None
    cycle_time_sec: float | None = Field(default=None, ge=0)
    cut_success: bool | None = None
    place_success: bool | None = None
    quality_status: QualityStatus = QualityStatus.UNKNOWN
    damage_type: DamageType | None = None
    damage_source: DamageSource | None = None
    grip_force_n: float | None = Field(default=None, ge=0)
    grip_force_valid: bool | None = None
    damage_label_by: DamageLabelBy | None = None
    approach_mode: str | None = None
    cut_retry_count: int | None = Field(default=None, ge=0)
    in_transit_dropped: bool | None = None
    loader_slot: str | None = None
    place_surface_z_m: float | None = None
    bed_wall_y_m: float | None = None


class RobotStatusUpsert(BaseModel):
    robot_id: str = Field(..., max_length=64)
    session_id: str | None = Field(default=None, max_length=64)
    robot_type: str | None = None
    formation_position: FormationPosition | None = None
    assigned_slot: str | None = None
    state: RobotState = RobotState.ERROR
    pose: dict[str, Any] | None = None
    twist: dict[str, Any] | None = None
    stopped: bool = False
    motion_locked: bool = True
    lock_owner: str | None = None
    arm_clear: bool = False
    healthy: bool = False
    comm_ok: bool = False
    active_crate_id: str | None = None
    state_version: int = Field(default=-1, ge=-1)


class CrateCreate(BaseModel):
    crate_id: str = Field(..., max_length=64)
    session_id: str | None = Field(default=None, max_length=64)
    robot_id: str | None = None
    status: CrateStatus = CrateStatus.EMPTY
    capacity: int = Field(..., ge=1, le=65535)
    is_locked: bool = False
    state_version: int = Field(default=0, ge=-1)


class WorkItemUpsert(BaseModel):
    work_id: str = Field(..., max_length=64)
    work_type: WorkType
    session_id: str
    robot_id: str | None = None
    status: WorkStatus = WorkStatus.PENDING
    success: bool | None = None
    current_stage: str | None = None
    progress_ratio: float | None = Field(default=None, ge=0, le=1)
    attempt_count: int = Field(default=0, ge=0)
    error_code: str | None = None
    state_version: int = Field(default=0, ge=-1)


class CutDoneEventRequest(BaseModel):
    event: EventEnvelope
    berry_id: str = Field(..., max_length=64)
    cut_success: bool = True


class PlaceResultEventRequest(BaseModel):
    event: EventEnvelope
    task_id: str
    berry_id: str
    robot_id: str | None = None
    crate_id: str | None = None
    slot_index: int | None = Field(default=None, ge=0)
    success: bool
    status: str  # SUCCESS | FAILED | CANCELLED
    error_code: str | None = None
    inside_crate: bool | None = None
    quality_status: QualityStatus = QualityStatus.UNKNOWN
    damage_type: DamageType | None = None
    damage_source: DamageSource | None = None
    drop_height_m: float | None = Field(default=None, ge=0)
    contact_force_n: float | None = Field(default=None, ge=0)
    grip_force_n: float | None = Field(default=None, ge=0)
    drop_height_valid: bool = False
    contact_force_valid: bool = False
    grip_force_valid: bool = False
    damage_label_by: DamageLabelBy | None = None
    post_place_image_ref: str | None = None
    arm_clear: bool
    slot_state: SlotState
    duration_sec: float = Field(..., ge=0)
    completed_stamp_ns: int


class ExchangeResultEventRequest(BaseModel):
    event: EventEnvelope
    mission_id: str
    robot_id: str
    crate_id: str
    new_crate_id: str | None = None
    station_id: str
    formation_position: FormationPosition
    departed_slot: str | None = None
    assigned_slot: str | None = None
    exit_direction: int
    success: bool
    status: str  # SUCCESS | FAILED | CANCELLED
    error_code: str | None = None
    retry_count: int = Field(..., ge=0, le=3)
    duration_sec: float = Field(..., ge=0)
    travel_distance_m: float = Field(..., ge=0)
    docking_error_x_m: float | None = None
    docking_error_y_m: float | None = None
    docking_error_yaw_rad: float | None = None
    final_transfer_phase: str
    completed_stamp_ns: int


class ErrorLogCreate(BaseModel):
    error_id: str
    last_event_id: str
    session_id: str
    robot_id: str | None = None
    task_id: str | None = None
    mission_id: str | None = None
    error_code: str
    severity: Severity
    description: str
    resolved: bool = False
    first_stamp_ns: int
    last_stamp_ns: int
    last_source_seq: int = Field(..., ge=0)


class ErrorResolveRequest(BaseModel):
    source_seq: int = Field(..., ge=0)
    last_event_id: str
    last_stamp_ns: int
