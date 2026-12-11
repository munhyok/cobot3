from fastapi import APIRouter

from app.core.database import mongo_manager
from app.schema.common import StatusResponse

router = APIRouter(tags=["Health"])


@router.get("/health", response_model=StatusResponse)
async def health_check() -> StatusResponse:
    db = mongo_manager.get_db()
    ping = await db.command("ping")
    return StatusResponse(
        message="healthy",
        data={"mongo_ok": ping.get("ok") == 1.0, "db": db.name},
    )
