from typing import Any
from bson import ObjectId

from app.core.database import mongo_manager


def _clean_doc(doc: dict[str, Any] | None) -> dict[str, Any] | None:
    if doc is None:
        return None
    doc = dict(doc)
    if "_id" in doc and isinstance(doc["_id"], ObjectId):
        doc["_id"] = str(doc["_id"])
    return doc


class NavigationRepository:
    async def create_session(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["sim_sessions"].insert_one(doc)

    async def update_session(self, session_id: str, updates: dict[str, Any]) -> int:
        res = await mongo_manager.get_db()["sim_sessions"].update_one(
            {"session_id": session_id}, {"$set": updates}
        )
        return res.matched_count

    async def get_session(self, session_id: str) -> dict[str, Any] | None:
        doc = await mongo_manager.get_db()["sim_sessions"].find_one({"session_id": session_id})
        return _clean_doc(doc)

    async def insert_nav_logs(self, docs: list[dict[str, Any]]) -> int:
        res = await mongo_manager.get_db()["nav_logs"].insert_many(docs)
        return len(res.inserted_ids)

    async def get_nav_logs(self, session_id: str, limit: int = 500) -> list[dict[str, Any]]:
        cursor = (
            mongo_manager.get_db()["nav_logs"]
            .find({"session_id": session_id})
            .sort("timestamp", 1)
            .limit(limit)
        )
        return [_clean_doc(d) async for d in cursor if d is not None]

    async def insert_zone_event(self, doc: dict[str, Any]) -> None:
        key = {
            "session_id": doc["session_id"],
            "zone_id": doc["zone_id"],
            "enter_time": doc["enter_time"],
        }
        set_fields = {k: v for k, v in doc.items() if k not in key and v is not None}
        insert_only_fields = {k: v for k, v in doc.items() if k not in key and v is None}
        update_op: dict[str, Any] = {"$setOnInsert": {**key, **insert_only_fields}}
        if set_fields:
            update_op["$set"] = set_fields
        await mongo_manager.get_db()["zone_events"].update_one(key, update_op, upsert=True)

    async def insert_detection_event(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["detection_events"].insert_one(doc)

    async def insert_stop_pose_log(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["stop_pose_logs"].insert_one(doc)

    async def insert_arm_logs(self, docs: list[dict[str, Any]]) -> int:
        res = await mongo_manager.get_db()["arm_logs"].insert_many(docs)
        return len(res.inserted_ids)

    async def get_arm_logs(self, session_id: str, limit: int = 1000) -> list[dict[str, Any]]:
        cursor = (
            mongo_manager.get_db()["arm_logs"]
            .find({"session_id": session_id})
            .sort("timestamp", 1)
            .limit(limit)
        )
        return [_clean_doc(d) async for d in cursor if d is not None]


navigation_repo = NavigationRepository()
