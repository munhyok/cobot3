from datetime import datetime
from typing import Any
from pydantic import BaseModel, Field

from app.model.enums import ModelTarget


class CalibrationCreate(BaseModel):
    calibration_id: str = Field(..., max_length=64)
    method: str
    T_tcp_cam: dict[str, Any]
    rmse_mm: float | None = Field(default=None, ge=0)
    residual_mm: float | None = Field(default=None, ge=0)
    valid: bool
    created_at: datetime | None = None


class TrainImageCreate(BaseModel):
    sample_id: str = Field(..., max_length=64)
    file_id: str
    capture_id: str | None = Field(default=None, max_length=64)
    source: str
    model_target: ModelTarget
    sha256: str = Field(..., min_length=64, max_length=64)
    status: str = "OK"


class AnnotationCreate(BaseModel):
    sample_id: str = Field(..., max_length=64)
    annotation_id: str = Field(..., max_length=64)
    class_id: int
    bbox: list[float] | None = None
    keypoints: list[Any] | None = None
    mask_file_id: str | None = None
    annotator: str | None = None
    reviewed: bool = False


class DatasetVersionCreate(BaseModel):
    dataset_version: str = Field(..., max_length=64)
    model_target: ModelTarget
    split: dict[str, Any]
    sample_ids: list[str]


class TrainingRunCreate(BaseModel):
    run_id: str = Field(..., max_length=64)
    model_target: ModelTarget
    epoch: int = Field(..., ge=0)
    loss: float = Field(..., ge=0)
    hyperparameters: dict[str, Any] | None = None
    checkpoint_file_id: str | None = None


class ModelRegistryCreate(BaseModel):
    model_version: str = Field(..., max_length=64)
    model_target: ModelTarget
    artifact_file_id: str
    sha256: str = Field(..., min_length=64, max_length=64)
    metrics: dict[str, Any] | None = None
    approved: bool = False
    active: bool = False


class MetricCreate(BaseModel):
    session_id: str | None = Field(default=None, max_length=64)
    metric_name: str = Field(..., max_length=64)
    period: str = Field(..., max_length=64)
    model_version: str = Field(..., max_length=64)
    metric_value: float
    numerator: float | None = None
    denominator: float | None = None
    unit: str | None = Field(default=None, max_length=32)
