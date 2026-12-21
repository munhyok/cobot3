from fastapi import APIRouter

from app.schema.common import StatusResponse
from app.schema.navigation import (
    ArmLogCreate,
    DetectionEventCreate,
    NavLogCreate,
    SimSessionCreate,
    SimSessionUpdate,
    StopPoseLogCreate,
    ZoneEventCreate,
)
from app.service.navigation_service import navigation_service

router = APIRouter(tags=["Navigation & Simulation"])


@router.post("/sessions", response_model=StatusResponse)
async def create_session(req: SimSessionCreate) -> StatusResponse:
    await navigation_service.create_session(req)
    return StatusResponse(message="session created", data={"session_id": req.session_id})


@router.patch("/sessions/{session_id}", response_model=StatusResponse)
async def update_session(session_id: str, req: SimSessionUpdate) -> StatusResponse:
    await navigation_service.update_session(session_id, req)
    return StatusResponse(message="session updated", data={"session_id": session_id})


@router.get("/sessions/{session_id}", response_model=StatusResponse)
async def get_session(session_id: str) -> StatusResponse:
    doc = await navigation_service.get_session(session_id)
    return StatusResponse(data=doc)


@router.post("/nav-logs", response_model=StatusResponse)
async def create_nav_logs(req: NavLogCreate | list[NavLogCreate]) -> StatusResponse:
    items = req if isinstance(req, list) else [req]
    count = await navigation_service.record_nav_logs(items)
    return StatusResponse(message="nav logs recorded", data={"inserted": count})


@router.get("/sessions/{session_id}/nav-logs", response_model=StatusResponse)
async def get_nav_logs(session_id: str, limit: int = 500) -> StatusResponse:
    docs = await navigation_service.get_nav_logs(session_id, limit=limit)
    return StatusResponse(data=docs)


@router.post("/zone-events", response_model=StatusResponse)
async def create_zone_event(req: ZoneEventCreate) -> StatusResponse:
    await navigation_service.record_zone_event(req)
    return StatusResponse(message="zone event recorded")


@router.post("/detection-events", response_model=StatusResponse)
async def create_detection_event(req: DetectionEventCreate) -> StatusResponse:
    await navigation_service.record_detection_event(req)
    return StatusResponse(message="detection event recorded")


@router.post("/stop-pose-logs", response_model=StatusResponse)
async def create_stop_pose_log(req: StopPoseLogCreate) -> StatusResponse:
    await navigation_service.record_stop_pose_log(req)
    return StatusResponse(message="stop pose log recorded")


@router.post("/arm-logs", response_model=StatusResponse)
async def create_arm_logs(req: ArmLogCreate | list[ArmLogCreate]) -> StatusResponse:
    items = req if isinstance(req, list) else [req]
    count = await navigation_service.record_arm_logs(items)
    return StatusResponse(message="arm logs recorded", data={"inserted": count})


@router.get("/sessions/{session_id}/arm-logs", response_model=StatusResponse)
async def get_arm_logs(session_id: str, limit: int = 1000) -> StatusResponse:
    docs = await navigation_service.get_arm_logs(session_id, limit=limit)
    return StatusResponse(data=docs)
