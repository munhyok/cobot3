from typing import Any
from pymongo.asynchronous.client_session import AsyncClientSession

from app.core.database import mongo_manager
from app.repository.navigation_repo import _clean_doc


class HarvestRepository:
    async def find_processed_event(
        self, event_id: str, session: AsyncClientSession | None = None
    ) -> dict[str, Any] | None:
        doc = await mongo_manager.get_db()["processed_events"].find_one(
            {"event_id": event_id}, session=session
        )
        return _clean_doc(doc)

    async def find_processed_event_by_source_seq(
        self, source_id: str, source_seq: int, session: AsyncClientSession | None = None
    ) -> dict[str, Any] | None:
        doc = await mongo_manager.get_db()["processed_events"].find_one(
            {"source_id": source_id, "source_seq": source_seq}, session=session
        )
        return _clean_doc(doc)

    async def insert_processed_event(
        self, doc: dict[str, Any], session: AsyncClientSession | None = None
    ) -> None:
        await mongo_manager.get_db()["processed_events"].insert_one(doc, session=session)

    async def upsert_harvest_log(
        self, berry_id: str, doc: dict[str, Any], session: AsyncClientSession | None = None
    ) -> None:
        await mongo_manager.get_db()["harvest_logs"].update_one(
            {"berry_id": berry_id}, {"$set": doc}, upsert=True, session=session
        )

    async def get_harvest_log(
        self, berry_id: str, session: AsyncClientSession | None = None
    ) -> dict[str, Any] | None:
        doc = await mongo_manager.get_db()["harvest_logs"].find_one(
            {"berry_id": berry_id}, session=session
        )
        return _clean_doc(doc)

    async def get_robot(
        self, robot_id: str, session: AsyncClientSession | None = None
    ) -> dict[str, Any] | None:
        doc = await mongo_manager.get_db()["robots"].find_one(
            {"robot_id": robot_id}, session=session
        )
        return _clean_doc(doc)

    async def list_robots(self) -> list[dict[str, Any]]:
        cursor = mongo_manager.get_db()["robots"].find({})
        return [_clean_doc(d) async for d in cursor if d is not None]

    async def upsert_robot(
        self, robot_id: str, doc: dict[str, Any], session: AsyncClientSession | None = None
    ) -> None:
        await mongo_manager.get_db()["robots"].update_one(
            {"robot_id": robot_id}, {"$set": doc}, upsert=True, session=session
        )

    async def get_crate(
        self, crate_id: str, session: AsyncClientSession | None = None
    ) -> dict[str, Any] | None:
        doc = await mongo_manager.get_db()["crates"].find_one(
            {"crate_id": crate_id}, session=session
        )
        return _clean_doc(doc)

    async def insert_crate(
        self, doc: dict[str, Any], session: AsyncClientSession | None = None
    ) -> None:
        await mongo_manager.get_db()["crates"].insert_one(doc, session=session)

    async def update_crate(
        self, crate_id: str, updates: dict[str, Any], session: AsyncClientSession | None = None
    ) -> None:
        await mongo_manager.get_db()["crates"].update_one(
            {"crate_id": crate_id}, {"$set": updates}, session=session
        )

    async def clear_robot_crates(
        self, robot_id: str, session: AsyncClientSession | None = None
    ) -> None:
        await mongo_manager.get_db()["crates"].update_many(
            {"robot_id": robot_id}, {"$set": {"robot_id": None}}, session=session
        )

    async def insert_crate_slots(
        self, docs: list[dict[str, Any]], session: AsyncClientSession | None = None
    ) -> None:
        if docs:
            await mongo_manager.get_db()["crate_slots"].insert_many(docs, session=session)

    async def get_crate_slots(self, crate_id: str) -> list[dict[str, Any]]:
        cursor = (
            mongo_manager.get_db()["crate_slots"]
            .find({"crate_id": crate_id})
            .sort("slot_index", 1)
        )
        return [_clean_doc(d) async for d in cursor if d is not None]

    async def update_crate_slot(
        self,
        crate_id: str,
        slot_index: int,
        updates: dict[str, Any],
        session: AsyncClientSession | None = None,
    ) -> None:
        await mongo_manager.get_db()["crate_slots"].update_one(
            {"crate_id": crate_id, "slot_index": slot_index},
            {"$set": updates},
            session=session,
        )

    async def upsert_work_item(
        self, work_id: str, doc: dict[str, Any], session: AsyncClientSession | None = None
    ) -> None:
        await mongo_manager.get_db()["work_items"].update_one(
            {"work_id": work_id}, {"$set": doc}, upsert=True, session=session
        )

    async def insert_harvest_result(
        self, doc: dict[str, Any], session: AsyncClientSession | None = None
    ) -> None:
        await mongo_manager.get_db()["harvest_results"].insert_one(doc, session=session)

    async def insert_exchange_mission(
        self, doc: dict[str, Any], session: AsyncClientSession | None = None
    ) -> None:
        await mongo_manager.get_db()["exchange_missions"].insert_one(doc, session=session)

    async def insert_error_log(self, doc: dict[str, Any]) -> None:
        await mongo_manager.get_db()["error_logs"].insert_one(doc)

    async def get_error_log(self, error_id: str) -> dict[str, Any] | None:
        doc = await mongo_manager.get_db()["error_logs"].find_one({"error_id": error_id})
        return _clean_doc(doc)

    async def resolve_error_log(self, error_id: str, updates: dict[str, Any]) -> None:
        await mongo_manager.get_db()["error_logs"].update_one(
            {"error_id": error_id}, {"$set": updates}
        )


harvest_repo = HarvestRepository()
