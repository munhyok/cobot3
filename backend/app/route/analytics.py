from fastapi import APIRouter

from app.repository.analytics_repo import analytics_repo
from app.schema.common import StatusResponse

router = APIRouter(prefix="/analytics", tags=["Analytics"])


@router.get("/damage-rate", response_model=StatusResponse)
async def get_damage_rate(session_id: str | None = None) -> StatusResponse:
    docs = await analytics_repo.get_damage_rate(session_id=session_id)
    return StatusResponse(data=docs)
