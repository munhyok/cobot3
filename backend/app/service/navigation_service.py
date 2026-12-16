from typing import Any

from app.core.exceptions import ReferenceNotFoundError
from app.repository.navigation_repo import navigation_repo
from app.schema.navigation import (
    ArmLogCreate,
    DetectionEventCreate,
    NavLogCreate,
    SimSessionCreate,
    SimSessionUpdate,
    StopPoseLogCreate,
    ZoneEventCreate,
)


class NavigationService:
    async def create_session(self, req: SimSessionCreate) -> None:
        await navigation_repo.create_session(req.model_dump())

    async def update_session(self, session_id: str, req: SimSessionUpdate) -> None:
        updates = {k: v for k, v in req.model_dump().items() if v is not None}
        if not updates:
            return
        matched = await navigation_repo.update_session(session_id, updates)
        if matched == 0:
            raise ReferenceNotFoundError(f"session_id={session_id} not found")
        if updates.get("status") == "STOPPED":
            from app.repository.analytics_repo import analytics_repo
            await analytics_repo.compute_session_metrics(session_id, save=True)

    async def get_session(self, session_id: str) -> dict[str, Any]:
        doc = await navigation_repo.get_session(session_id)
        if doc is None:
            raise ReferenceNotFoundError(f"session_id={session_id} not found")
        return doc

    async def record_nav_logs(self, logs: list[NavLogCreate]) -> int:
        if not logs:
            return 0
        return await navigation_repo.insert_nav_logs([item.model_dump() for item in logs])

    async def get_nav_logs(self, session_id: str, limit: int = 500) -> list[dict[str, Any]]:
        return await navigation_repo.get_nav_logs(session_id, limit=limit)

    async def record_zone_event(self, req: ZoneEventCreate) -> None:
        await navigation_repo.insert_zone_event(req.model_dump())

    async def record_detection_event(self, req: DetectionEventCreate) -> None:
        await navigation_repo.insert_detection_event(req.model_dump())

    async def record_stop_pose_log(self, req: StopPoseLogCreate) -> None:
        await navigation_repo.insert_stop_pose_log(req.model_dump())

    async def record_arm_logs(self, logs: list[ArmLogCreate]) -> int:
        if not logs:
            return 0
        return await navigation_repo.insert_arm_logs([item.model_dump() for item in logs])

    async def get_arm_logs(self, session_id: str, limit: int = 1000) -> list[dict[str, Any]]:
        return await navigation_repo.get_arm_logs(session_id, limit=limit)


navigation_service = NavigationService()
