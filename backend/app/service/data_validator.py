from datetime import datetime, timezone
from typing import Any
from pymongo.asynchronous.client_session import AsyncClientSession
from pymongo.errors import DuplicateKeyError

from app.core.exceptions import EventConflictError, ReferenceNotFoundError, ValidationConflictError
from app.repository.harvest_repo import harvest_repo
from app.schema.common import EventEnvelope


class DataValidator:
    """App-level integrity checks that MongoDB $jsonSchema cannot enforce alone."""

    async def check_or_record_event(
        self, event: EventEnvelope, session: AsyncClientSession
    ) -> bool:
        """
        Return True if event is already processed with identical payload_hash (idempotent).
        Return False if newly inserted and caller should proceed.
        Raise EventConflictError if event_id or (source_id, source_seq) exists with a different payload_hash.
        """
        existing = await harvest_repo.find_processed_event(event.event_id, session=session)
        if existing is not None:
            if existing["payload_hash"] != event.payload_hash:
                raise EventConflictError(
                    f"event_id={event.event_id} already exists with different payload_hash"
                )
            return True

        existing_seq = await harvest_repo.find_processed_event_by_source_seq(
            event.source_id, event.source_seq, session=session
        )
        if existing_seq is not None:
            if existing_seq["payload_hash"] != event.payload_hash:
                raise EventConflictError(
                    f"(source_id={event.source_id}, source_seq={event.source_seq}) "
                    "already exists with different payload_hash"
                )
            return True

        now = datetime.now(timezone.utc)
        doc = event.model_dump()
        doc["received_at"] = now
        doc["processed_at"] = now
        try:
            await harvest_repo.insert_processed_event(doc, session=session)
        except DuplicateKeyError as exc:
            raise EventConflictError(
                f"Duplicate event_id={event.event_id} or "
                f"(source_id={event.source_id}, source_seq={event.source_seq})"
            ) from exc
        return False

    def validate_state_version(self, incoming_version: int, stored_doc: dict[str, Any] | None) -> None:
        if stored_doc is None:
            return
        stored_version = stored_doc.get("state_version", -1)
        if incoming_version <= stored_version:
            raise ValidationConflictError(
                f"Stale state_version: incoming={incoming_version} <= stored={stored_version}"
            )

    async def validate_slot_range(
        self, crate_id: str, slot_index: int, session: AsyncClientSession
    ) -> dict[str, Any]:
        crate = await harvest_repo.get_crate(crate_id, session=session)
        if crate is None:
            raise ReferenceNotFoundError(f"crate_id={crate_id} not found")
        if slot_index >= crate["capacity"]:
            raise ValidationConflictError(
                f"slot_index={slot_index} exceeds capacity={crate['capacity']} for crate={crate_id}"
            )
        return crate


data_validator = DataValidator()
