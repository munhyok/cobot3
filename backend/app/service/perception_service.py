from typing import Any
from bson import ObjectId
from pymongo.asynchronous.client_session import AsyncClientSession

from app.core.database import mongo_manager
from app.core.exceptions import ReferenceNotFoundError
from app.repository.perception_repo import perception_repo
from app.schema.perception import (
    PerceptionBundleCreate,
    PerceptionFaultCreate,
    StemTargetCreate,
    WorldReferenceCreate,
)


def _to_oid(val: str | None) -> ObjectId | None:
    return ObjectId(val) if val else None


class PerceptionService:
    async def record_world_reference(self, req: WorldReferenceCreate) -> None:
        await perception_repo.insert_world_reference(req.model_dump())

    async def save_bundle(self, req: PerceptionBundleCreate) -> dict[str, Any]:
        async def _tx(session: AsyncClientSession) -> dict[str, Any]:
            cap_doc = req.capture.model_dump()
            cap_doc["image_file_id"] = _to_oid(cap_doc.get("image_file_id"))
            cap_doc["depth_file_id"] = _to_oid(cap_doc.get("depth_file_id"))
            await perception_repo.insert_capture(cap_doc, session=session)

            det_docs = []
            for d in req.detections:
                item = d.model_dump(by_alias=True)
                item["session_id"] = item.get("session_id") or req.capture.session_id
                item["mask_file_id"] = _to_oid(item.get("mask_file_id"))
                det_docs.append(item)
            await perception_repo.insert_detections(det_docs, session=session)

            berry_docs = [b.model_dump() for b in req.strawberries]
            await perception_repo.upsert_strawberries(berry_docs, session=session)

            target_docs = []
            for t in req.stem_targets:
                tdoc = t.model_dump()
                tdoc["session_id"] = tdoc.get("session_id") or req.capture.session_id
                target_docs.append(tdoc)
            await perception_repo.insert_stem_targets(target_docs, session=session)

            return {
                "capture_id": req.capture.capture_id,
                "detections": len(det_docs),
                "strawberries": len(berry_docs),
                "stem_targets": len(target_docs),
            }

        return await mongo_manager.run_transaction(_tx)

    async def get_capture(self, capture_id: str) -> dict[str, Any]:
        doc = await perception_repo.get_capture_with_detections(capture_id)
        if doc is None:
            raise ReferenceNotFoundError(f"capture_id={capture_id} not found")
        return doc

    async def update_strawberry_status(self, berry_id: str, status: str) -> None:
        matched = await perception_repo.update_strawberry_status(berry_id, status)
        if matched == 0:
            raise ReferenceNotFoundError(f"berry_id={berry_id} not found")

    async def add_stem_target(self, req: StemTargetCreate) -> None:
        await perception_repo.insert_stem_targets([req.model_dump()])

    async def record_fault(self, req: PerceptionFaultCreate) -> None:
        await perception_repo.insert_perception_fault(req.model_dump())


perception_service = PerceptionService()
