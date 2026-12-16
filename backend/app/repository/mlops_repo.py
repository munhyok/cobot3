from typing import Any

from app.core.database import mongo_manager
from app.repository.navigation_repo import _clean_doc


class MLOpsRepository:
    async def insert_calibration(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["calibration"].insert_one(doc)

    async def get_latest_calibration(self) -> dict[str, Any] | None:
        doc = await mongo_manager.get_db()["calibration"].find_one(
            {"valid": True}, sort=[("created_at", -1)]
        )
        return _clean_doc(doc)

    async def insert_train_image(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["train_images"].insert_one(doc)

    async def update_train_image_status(self, sample_id: str, status: str) -> int:
        res = await mongo_manager.get_db()["train_images"].update_one(
            {"sample_id": sample_id}, {"$set": {"status": status}}
        )
        return res.matched_count

    async def upsert_annotation(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["annotations"].update_one(
            {"sample_id": doc["sample_id"], "annotation_id": doc["annotation_id"]},
            {"$set": doc},
            upsert=True,
        )

    async def insert_dataset_version(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["dataset_versions"].insert_one(doc)

    async def insert_training_run(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["training_runs"].insert_one(doc)

    async def insert_model(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["model_registry"].insert_one(doc)

    async def activate_model(self, model_version: str, model_target: str) -> int:
        db = mongo_manager.get_db()
        await db["model_registry"].update_many(
            {"model_target": model_target}, {"$set": {"active": False}}
        )
        res = await db["model_registry"].update_one(
            {"model_version": model_version, "model_target": model_target},
            {"$set": {"approved": True, "active": True}},
        )
        return res.matched_count

    async def get_active_models(self, model_target: str | None = None) -> list[dict[str, Any]]:
        query: dict[str, Any] = {"active": True}
        if model_target:
            query["model_target"] = model_target
        cursor = mongo_manager.get_db()["model_registry"].find(query)
        return [_clean_doc(d) async for d in cursor if d is not None]

    async def upsert_metric(self, doc: dict[str, Any]) -> None:
        from datetime import datetime, timezone

        payload = dict(doc)
        payload.setdefault("computed_at", datetime.now(timezone.utc))
        await mongo_manager.get_db()["metrics"].update_one(
            {
                "session_id": payload.get("session_id"),
                "metric_name": payload["metric_name"],
                "period": payload["period"],
                "model_version": payload["model_version"],
            },
            {"$set": payload},
            upsert=True,
        )

    async def get_metrics(self, model_version: str | None = None) -> list[dict[str, Any]]:
        query: dict[str, Any] = {}
        if model_version:
            query["model_version"] = model_version
        cursor = mongo_manager.get_db()["metrics"].find(query)
        return [_clean_doc(d) async for d in cursor if d is not None]


mlops_repo = MLOpsRepository()
