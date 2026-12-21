from fastapi import APIRouter

from app.core.exceptions import ReferenceNotFoundError
from app.repository.analytics_repo import analytics_repo
from app.schema.common import StatusResponse

router = APIRouter(prefix="/analytics", tags=["Analytics"])


@router.get("/damage-rate", response_model=StatusResponse)
async def get_damage_rate(session_id: str | None = None) -> StatusResponse:
    docs = await analytics_repo.get_damage_rate(session_id=session_id)
    return StatusResponse(data=docs)


@router.get("/sessions/{session_id}/summary", response_model=StatusResponse)
async def get_session_summary(session_id: str, model_version: str = "best.pt") -> StatusResponse:
    summary = await analytics_repo.compute_session_metrics(
        session_id=session_id, model_version=model_version, save=False
    )
    return StatusResponse(data=summary)


@router.post("/sessions/{session_id}/metrics/compute", response_model=StatusResponse)
async def compute_and_save_session_metrics(session_id: str, model_version: str = "best.pt") -> StatusResponse:
    summary = await analytics_repo.compute_session_metrics(
        session_id=session_id, model_version=model_version, save=True
    )
    return StatusResponse(message="session metrics computed", data=summary)


@router.get("/sessions/compare", response_model=StatusResponse)
async def compare_sessions(limit: int = 10) -> StatusResponse:
    rows = await analytics_repo.compare_sessions(limit=limit)
    return StatusResponse(data=rows)


@router.get("/sessions/{session_id}/crates", response_model=StatusResponse)
async def get_session_crates_trace(session_id: str) -> StatusResponse:
    rows = await analytics_repo.get_session_crates_trace(session_id=session_id)
    return StatusResponse(data=rows)


@router.get("/sessions/{session_id}/breakdown", response_model=StatusResponse)
async def get_session_breakdown(session_id: str) -> StatusResponse:
    data = await analytics_repo.get_session_breakdown(session_id=session_id)
    return StatusResponse(data=data)


@router.get("/berries/{berry_id}/trace", response_model=StatusResponse)
async def get_berry_trace(berry_id: str) -> StatusResponse:
    data = await analytics_repo.get_berry_trace(berry_id=berry_id)
    if data is None:
        raise ReferenceNotFoundError(f"berry_id={berry_id} not found")
    return StatusResponse(data=data)
