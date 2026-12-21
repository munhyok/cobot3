from typing import Any
from pymongo.asynchronous.client_session import AsyncClientSession

from app.core.database import mongo_manager
from app.repository.navigation_repo import _clean_doc


class PerceptionRepository:
    async def insert_world_reference(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["world_reference"].insert_one(doc)

    async def insert_capture(self, doc: dict[str, Any], session: AsyncClientSession | None = None) -> None:
        await mongo_manager.get_db()["capture"].insert_one(doc, session=session)

    async def insert_detections(self, docs: list[dict[str, Any]], session: AsyncClientSession | None = None) -> None:
        if docs:
            await mongo_manager.get_db()["detection"].insert_many(docs, session=session)

    async def upsert_strawberries(self, docs: list[dict[str, Any]], session: AsyncClientSession | None = None) -> None:
        col = mongo_manager.get_db()["strawberry"]
        for doc in docs:
            await col.update_one({"berry_id": doc["berry_id"]}, {"$set": doc}, upsert=True, session=session)

    async def insert_stem_targets(self, docs: list[dict[str, Any]], session: AsyncClientSession | None = None) -> None:
        if docs:
            await mongo_manager.get_db()["stem_targets"].insert_many(docs, session=session)

    async def get_capture_with_detections(self, capture_id: str) -> dict[str, Any] | None:
        db = mongo_manager.get_db()
        capture = await db["capture"].find_one({"capture_id": capture_id})
        if capture is None:
            return None
        dets = [_clean_doc(d) async for d in db["detection"].find({"capture_id": capture_id})]
        return {"capture": _clean_doc(capture), "detections": dets}

    async def update_strawberry_status(self, berry_id: str, status: str) -> int:
        res = await mongo_manager.get_db()["strawberry"].update_one(
            {"berry_id": berry_id}, {"$set": {"status": status}}
        )
        return res.matched_count

    async def insert_perception_fault(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["perception_fault"].insert_one(doc)


perception_repo = PerceptionRepository()
