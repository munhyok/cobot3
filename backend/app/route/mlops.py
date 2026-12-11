from fastapi import APIRouter

from app.model.enums import ModelTarget
from app.schema.common import StatusResponse
from app.schema.mlops import (
    AnnotationCreate,
    CalibrationCreate,
    DatasetVersionCreate,
    MetricCreate,
    ModelRegistryCreate,
    TrainImageCreate,
    TrainingRunCreate,
)
from app.service.mlops_service import mlops_service

router = APIRouter(tags=["Calibration & MLOps"])


@router.post("/calibrations", response_model=StatusResponse)
async def create_calibration(req: CalibrationCreate) -> StatusResponse:
    await mlops_service.record_calibration(req)
    return StatusResponse(message="calibration saved", data={"calibration_id": req.calibration_id})


@router.get("/calibrations/latest", response_model=StatusResponse)
async def get_latest_calibration() -> StatusResponse:
    doc = await mlops_service.get_latest_calibration()
    return StatusResponse(data=doc)


@router.post("/train-images", response_model=StatusResponse)
async def register_train_image(req: TrainImageCreate) -> StatusResponse:
    await mlops_service.register_train_image(req)
    return StatusResponse(message="train image registered", data={"sample_id": req.sample_id})


@router.patch("/train-images/{sample_id}/status", response_model=StatusResponse)
async def update_train_image_status(sample_id: str, status: str) -> StatusResponse:
    await mlops_service.update_train_image_status(sample_id, status)
    return StatusResponse(message="train image status updated")


@router.post("/annotations", response_model=StatusResponse)
async def upsert_annotation(req: AnnotationCreate) -> StatusResponse:
    await mlops_service.upsert_annotation(req)
    return StatusResponse(message="annotation saved")


@router.post("/dataset-versions", response_model=StatusResponse)
async def create_dataset_version(req: DatasetVersionCreate) -> StatusResponse:
    await mlops_service.create_dataset_version(req)
    return StatusResponse(message="dataset version created")


@router.post("/training-runs", response_model=StatusResponse)
async def record_training_run(req: TrainingRunCreate) -> StatusResponse:
    await mlops_service.record_training_run(req)
    return StatusResponse(message="training run recorded")


@router.post("/models", response_model=StatusResponse)
async def register_model(req: ModelRegistryCreate) -> StatusResponse:
    await mlops_service.register_model(req)
    return StatusResponse(message="model registered", data={"model_version": req.model_version})


@router.patch("/models/{model_version}/approve", response_model=StatusResponse)
async def approve_model(model_version: str, model_target: ModelTarget) -> StatusResponse:
    await mlops_service.activate_model(model_version, model_target.value)
    return StatusResponse(message="model activated", data={"model_version": model_version})


@router.get("/models/active", response_model=StatusResponse)
async def get_active_models(model_target: ModelTarget | None = None) -> StatusResponse:
    docs = await mlops_service.get_active_models(model_target.value if model_target else None)
    return StatusResponse(data=docs)


@router.post("/metrics", response_model=StatusResponse)
async def upsert_metric(req: MetricCreate) -> StatusResponse:
    await mlops_service.upsert_metric(req)
    return StatusResponse(message="metric saved")


@router.get("/metrics", response_model=StatusResponse)
async def get_metrics(model_version: str | None = None) -> StatusResponse:
    docs = await mlops_service.get_metrics(model_version)
    return StatusResponse(data=docs)
