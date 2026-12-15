from fastapi import APIRouter

from app.core.config import settings
from app.core.database import mongo_manager
from app.schema.common import StatusResponse
from app.service.ros_bridge import ros_bridge_service

router = APIRouter(tags=["Health"])


@router.get("/health", response_model=StatusResponse)
async def health_check() -> StatusResponse:
    mongo_ok = await mongo_manager.ping()
    return StatusResponse(
        ok=True,
        message="healthy" if mongo_ok else "degraded (mongo unavailable)",
        data={
            "mongo_ok": mongo_ok,
            "db": settings.MONGO_DB_NAME if mongo_ok else None,
            "ros_available": ros_bridge_service.ros_available,
            "ros_active": ros_bridge_service.ros_active,
            "ros_connected": ros_bridge_service.is_ros_connected(),
        },
    )
