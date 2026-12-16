from typing import Any
from pydantic import BaseModel, Field


class WorldReferenceCreate(BaseModel):
    session_id: str = Field(..., max_length=64)
    zone_id: str = Field(..., max_length=64)
    stamp: int
    T_world_base: dict[str, Any]
    world_pose: dict[str, Any]
    rosbag_uri: str | None = None
    bag_time_ns: int | None = None


class CaptureCreate(BaseModel):
    capture_id: str = Field(..., max_length=64)
    session_id: str = Field(..., max_length=64)
    zone_id: str = Field(..., max_length=64)
    image_file_id: str | None = None
    depth_file_id: str | None = None
    joint_state: list[float] | None = None
    T_base_cam: dict[str, Any] | None = None
    pose_valid: bool
    rosbag_uri: str | None = None
    bag_time_ns: int | None = None
    stamp: int


class DetectionCreate(BaseModel):
    detection_id: str = Field(..., max_length=64)
    capture_id: str = Field(..., max_length=64)
    session_id: str | None = Field(default=None, max_length=64)
    model_versions: dict[str, Any] | None = None
    bbox: list[float] | None = None
    class_name: str | None = Field(default=None, alias="class")
    confidence: float = Field(..., ge=0, le=1)
    ripeness: float | int | str | bool | None = None
    cut_uv_A: list[float] | None = None
    cut_uv_B: list[float] | None = None
    stem_valid: bool | None = None
    mask_file_id: str | None = None
    reject_reason: str | None = None


class StrawberryCreate(BaseModel):
    berry_id: str = Field(..., max_length=64)
    session_id: str = Field(..., max_length=64)
    zone_id: str = Field(..., max_length=64)
    detection_id: str | None = Field(default=None, max_length=64)
    capture_id: str | None = Field(default=None, max_length=64)
    n_frames: int | None = Field(default=None, ge=0)
    sigma_mm: float | None = Field(default=None, ge=0)
    xyz_cam: list[float] | None = Field(default=None, min_length=3, max_length=3)
    xyz_base: list[float] | None = Field(default=None, min_length=3, max_length=3)
    xyz_world: list[float] | None = Field(default=None, min_length=3, max_length=3)
    status: str


class StemTargetCreate(BaseModel):
    berry_id: str = Field(..., max_length=64)
    session_id: str | None = Field(default=None, max_length=64)
    attempt: int = Field(..., ge=0, le=3)
    target_pose: dict[str, Any]
    confidence: float = Field(..., ge=0, le=1)
    stamp: int


class PerceptionBundleCreate(BaseModel):
    capture: CaptureCreate
    detections: list[DetectionCreate] = Field(default_factory=list)
    strawberries: list[StrawberryCreate] = Field(default_factory=list)
    stem_targets: list[StemTargetCreate] = Field(default_factory=list)


class PerceptionFaultCreate(BaseModel):
    capture_id: str = Field(..., max_length=64)
    session_id: str | None = Field(default=None, max_length=64)
    error_code: str = Field(..., max_length=64)
    retry_count: int = Field(..., ge=0)
    result: str
