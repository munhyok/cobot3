from datetime import datetime, timezone
from typing import Any
from bson import ObjectId

from app.core.exceptions import ReferenceNotFoundError
from app.repository.mlops_repo import mlops_repo
from app.schema.mlops import (
    AnnotationCreate,
    CalibrationCreate,
    DatasetVersionCreate,
    MetricCreate,
    ModelRegistryCreate,
    TrainImageCreate,
    TrainingRunCreate,
)


class MLOpsService:
    async def record_calibration(self, req: CalibrationCreate) -> None:
        doc = req.model_dump()
        if doc["created_at"] is None:
            doc["created_at"] = datetime.now(timezone.utc)
        await mlops_repo.insert_calibration(doc)

    async def get_latest_calibration(self) -> dict[str, Any]:
        doc = await mlops_repo.get_latest_calibration()
        if doc is None:
            raise ReferenceNotFoundError("No valid calibration found")
        return doc

    async def register_train_image(self, req: TrainImageCreate) -> None:
        doc = req.model_dump()
        doc["file_id"] = ObjectId(req.file_id)
        await mlops_repo.insert_train_image(doc)

    async def update_train_image_status(self, sample_id: str, status: str) -> None:
        matched = await mlops_repo.update_train_image_status(sample_id, status)
        if matched == 0:
            raise ReferenceNotFoundError(f"sample_id={sample_id} not found")

    async def upsert_annotation(self, req: AnnotationCreate) -> None:
        doc = req.model_dump()
        doc["mask_file_id"] = ObjectId(req.mask_file_id) if req.mask_file_id else None
        await mlops_repo.upsert_annotation(doc)

    async def create_dataset_version(self, req: DatasetVersionCreate) -> None:
        await mlops_repo.insert_dataset_version(req.model_dump())

    async def record_training_run(self, req: TrainingRunCreate) -> None:
        doc = req.model_dump()
        doc["checkpoint_file_id"] = (
            ObjectId(req.checkpoint_file_id) if req.checkpoint_file_id else None
        )
        await mlops_repo.insert_training_run(doc)

    async def register_model(self, req: ModelRegistryCreate) -> None:
        doc = req.model_dump()
        doc["artifact_file_id"] = ObjectId(req.artifact_file_id)
        await mlops_repo.insert_model(doc)

    async def activate_model(self, model_version: str, model_target: str) -> None:
        matched = await mlops_repo.activate_model(model_version, model_target)
        if matched == 0:
            raise ReferenceNotFoundError(
                f"model_version={model_version} (target={model_target}) not found"
            )

    async def get_active_models(self, model_target: str | None = None) -> list[dict[str, Any]]:
        return await mlops_repo.get_active_models(model_target)

    async def upsert_metric(self, req: MetricCreate) -> None:
        await mlops_repo.upsert_metric(req.model_dump())

    async def get_metrics(self, model_version: str | None = None) -> list[dict[str, Any]]:
        return await mlops_repo.get_metrics(model_version)


mlops_service = MLOpsService()
