from datetime import datetime, timezone
from typing import Any
from bson import ObjectId
from pymongo.asynchronous.client_session import AsyncClientSession

from app.core.database import mongo_manager
from app.core.exceptions import ReferenceNotFoundError, ValidationConflictError
from app.model.enums import QualityStatus, SlotState
from app.repository.harvest_repo import harvest_repo
from app.schema.harvest import (
    CrateCreate,
    CutDoneEventRequest,
    ErrorLogCreate,
    ErrorResolveRequest,
    ExchangeResultEventRequest,
    HarvestLogCreate,
    PlaceResultEventRequest,
    RobotStatusUpsert,
    WorkItemUpsert,
)
from app.service.data_validator import data_validator


class HarvestService:
    async def upsert_harvest_log(self, req: HarvestLogCreate) -> None:
        doc = req.model_dump()
        if doc.get("target_image_ref"):
            doc["target_image_ref"] = ObjectId(doc["target_image_ref"])
        else:
            doc.pop("target_image_ref", None)
        if doc.get("bbox") is None:
            doc.pop("bbox", None)
        await harvest_repo.upsert_harvest_log(req.berry_id, doc)

    async def get_harvest_log(self, berry_id: str) -> dict[str, Any]:
        doc = await harvest_repo.get_harvest_log(berry_id)
        if doc is None:
            raise ReferenceNotFoundError(f"berry_id={berry_id} not found")
        return doc

    async def upsert_robot_status(self, req: RobotStatusUpsert) -> None:
        stored = await harvest_repo.get_robot(req.robot_id)
        data_validator.validate_state_version(req.state_version, stored)
        doc = req.model_dump()
        doc["updated_at"] = datetime.now(timezone.utc)
        await harvest_repo.upsert_robot(req.robot_id, doc)

    async def list_robots(self) -> list[dict[str, Any]]:
        return await harvest_repo.list_robots()

    async def create_crate(self, req: CrateCreate) -> None:
        async def _tx(session: AsyncClientSession) -> None:
            now = datetime.now(timezone.utc)
            crate_doc = {
                "crate_id": req.crate_id,
                "session_id": req.session_id,
                "robot_id": req.robot_id,
                "status": req.status.value,
                "capacity": req.capacity,
                "loaded_count": 0,
                "damaged_count": 0,
                "reserved_count": 0,
                "quarantined_count": 0,
                "remaining_slots": req.capacity,
                "is_locked": req.is_locked,
                "state_version": req.state_version,
            }
            await harvest_repo.insert_crate(crate_doc, session=session)
            slots = [
                {
                    "crate_id": req.crate_id,
                    "session_id": req.session_id,
                    "slot_index": idx,
                    "slot_state": SlotState.FREE.value,
                    "task_id": None,
                    "berry_id": None,
                    "quality_status": QualityStatus.UNKNOWN.value,
                    "updated_at": now,
                }
                for idx in range(req.capacity)
            ]
            await harvest_repo.insert_crate_slots(slots, session=session)

        await mongo_manager.run_transaction(_tx)

    async def get_crate_detail(self, crate_id: str) -> dict[str, Any]:
        crate = await harvest_repo.get_crate(crate_id)
        if crate is None:
            raise ReferenceNotFoundError(f"crate_id={crate_id} not found")
        slots = await harvest_repo.get_crate_slots(crate_id)
        return {"crate": crate, "slots": slots}

    async def upsert_work_item(self, req: WorkItemUpsert) -> None:
        doc = req.model_dump()
        doc["updated_at"] = datetime.now(timezone.utc)
        await harvest_repo.upsert_work_item(req.work_id, doc)

    async def process_cut_done(self, req: CutDoneEventRequest) -> dict[str, Any]:
        async def _tx(session: AsyncClientSession) -> dict[str, Any]:
            is_dup = await data_validator.check_or_record_event(req.event, session)
            if is_dup:
                return {"duplicate": True, "event_id": req.event.event_id}

            existing_log = await harvest_repo.get_harvest_log(req.berry_id, session=session)
            if existing_log is None:
                raise ReferenceNotFoundError(f"harvest_logs berry_id={req.berry_id} not found")

            await harvest_repo.upsert_harvest_log(
                req.berry_id, {"cut_success": req.cut_success}, session=session
            )
            return {"duplicate": False, "event_id": req.event.event_id}

        return await mongo_manager.run_transaction(_tx)

    async def process_place_result(self, req: PlaceResultEventRequest) -> dict[str, Any]:
        async def _tx(session: AsyncClientSession) -> dict[str, Any]:
            is_dup = await data_validator.check_or_record_event(req.event, session)
            if is_dup:
                return {"duplicate": True, "event_id": req.event.event_id}

            now = datetime.now(timezone.utc)
            result_doc = req.model_dump(exclude={"event"})
            result_doc["event_id"] = req.event.event_id
            result_doc["session_id"] = req.event.session_id
            result_doc["post_place_image_ref"] = (
                ObjectId(req.post_place_image_ref) if req.post_place_image_ref else None
            )
            await harvest_repo.insert_harvest_result(result_doc, session=session)

            if req.crate_id and req.slot_index is not None:
                crate = await data_validator.validate_slot_range(req.crate_id, req.slot_index, session)
                if req.slot_state != SlotState.NOT_RESERVED:
                    await harvest_repo.update_crate_slot(
                        req.crate_id,
                        req.slot_index,
                        {
                            "slot_state": req.slot_state.value,
                            "task_id": req.task_id,
                            "berry_id": req.berry_id if req.inside_crate else None,
                            "quality_status": req.quality_status.value,
                            "updated_at": now,
                        },
                        session=session,
                    )
                if req.inside_crate:
                    new_loaded = crate["loaded_count"] + 1
                    new_damaged = crate["damaged_count"] + (
                        1 if req.quality_status == QualityStatus.DAMAGED else 0
                    )
                    new_remaining = max(0, crate["remaining_slots"] - 1)
                    await harvest_repo.update_crate(
                        req.crate_id,
                        {
                            "loaded_count": new_loaded,
                            "damaged_count": new_damaged,
                            "remaining_slots": new_remaining,
                        },
                        session=session,
                    )

            existing_log = await harvest_repo.get_harvest_log(req.berry_id, session=session)
            cut_ok = bool(existing_log and existing_log.get("cut_success"))
            final_status = "SUCCESS" if (cut_ok and req.success) else "FAIL"
            await harvest_repo.upsert_harvest_log(
                req.berry_id,
                {
                    "place_success": req.success,
                    "status": final_status,
                    "quality_status": req.quality_status.value,
                    "damage_type": req.damage_type.value if req.damage_type else None,
                    "damage_source": req.damage_source.value if req.damage_source else None,
                    "grip_force_n": req.grip_force_n,
                    "grip_force_valid": req.grip_force_valid,
                    "damage_label_by": req.damage_label_by.value if req.damage_label_by else None,
                },
                session=session,
            )

            return {"duplicate": False, "task_id": req.task_id, "harvest_status": final_status}

        return await mongo_manager.run_transaction(_tx)

    async def process_exchange_result(self, req: ExchangeResultEventRequest) -> dict[str, Any]:
        async def _tx(session: AsyncClientSession) -> dict[str, Any]:
            is_dup = await data_validator.check_or_record_event(req.event, session)
            if is_dup:
                return {"duplicate": True, "event_id": req.event.event_id}

            mission_doc = req.model_dump(exclude={"event"})
            mission_doc["event_id"] = req.event.event_id
            mission_doc["session_id"] = req.event.session_id
            await harvest_repo.insert_exchange_mission(mission_doc, session=session)

            if req.success and req.new_crate_id:
                await harvest_repo.clear_robot_crates(req.robot_id, session=session)
                await harvest_repo.update_crate(
                    req.crate_id, {"robot_id": None, "status": "AT_STATION"}, session=session
                )
                await harvest_repo.update_crate(
                    req.new_crate_id, {"robot_id": req.robot_id, "status": "ACTIVE"}, session=session
                )
                robot_patch: dict[str, Any] = {
                    "active_crate_id": req.new_crate_id,
                    "updated_at": datetime.now(timezone.utc),
                }
                if req.assigned_slot in ("front", "back"):
                    robot_patch["assigned_slot"] = req.assigned_slot
                    robot_patch["formation_position"] = "FRONT" if req.assigned_slot == "front" else "REAR"
                await harvest_repo.upsert_robot(req.robot_id, robot_patch, session=session)

            return {"duplicate": False, "mission_id": req.mission_id}

        return await mongo_manager.run_transaction(_tx)

    async def record_error(self, req: ErrorLogCreate) -> None:
        doc = req.model_dump()
        doc["updated_at"] = datetime.now(timezone.utc)
        await harvest_repo.insert_error_log(doc)

    async def resolve_error(self, error_id: str, req: ErrorResolveRequest) -> None:
        existing = await harvest_repo.get_error_log(error_id)
        if existing is None:
            raise ReferenceNotFoundError(f"error_id={error_id} not found")
        if req.source_seq < existing.get("last_source_seq", 0):
            raise ValidationConflictError("Out-of-order source_seq cannot resolve newer error")
        await harvest_repo.resolve_error_log(
            error_id,
            {
                "resolved": True,
                "last_event_id": req.last_event_id,
                "last_stamp_ns": req.last_stamp_ns,
                "last_source_seq": req.source_seq,
                "updated_at": datetime.now(timezone.utc),
            },
        )


harvest_service = HarvestService()
