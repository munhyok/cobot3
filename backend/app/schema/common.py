from typing import Any
from pydantic import BaseModel, Field


class Pose3D(BaseModel):
    x: float
    y: float
    z: float


class Quaternion(BaseModel):
    x: float
    y: float
    z: float
    w: float


class PoseStampedData(BaseModel):
    frame_id: str
    stamp_ns: int
    position: Pose3D
    orientation: Quaternion


class EventEnvelope(BaseModel):
    event_id: str = Field(..., max_length=64)
    schema_version: int = 1
    event_type: str = Field(..., max_length=64)
    session_id: str = Field(..., max_length=64)
    source_id: str = Field(..., max_length=128)
    source_seq: int = Field(..., ge=0)
    event_stamp_ns: int
    simulated_time: bool = True
    task_id: str | None = Field(default=None, max_length=64)
    mission_id: str | None = Field(default=None, max_length=64)
    payload_hash: str = Field(..., min_length=64, max_length=64)
    payload: dict[str, Any]


class StatusResponse(BaseModel):
    ok: bool = True
    message: str = "OK"
    data: dict[str, Any] | list[Any] | None = None
