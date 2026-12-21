from fastapi import APIRouter

from app.schema.common import StatusResponse
from app.schema.perception import (
    PerceptionBundleCreate,
    PerceptionFaultCreate,
    StemTargetCreate,
    WorldReferenceCreate,
)
from app.service.perception_service import perception_service

router = APIRouter(tags=["Perception"])


@router.post("/world-references", response_model=StatusResponse)
async def create_world_reference(req: WorldReferenceCreate) -> StatusResponse:
    await perception_service.record_world_reference(req)
    return StatusResponse(message="world reference recorded")


@router.post("/perception/bundle", response_model=StatusResponse)
async def save_perception_bundle(req: PerceptionBundleCreate) -> StatusResponse:
    res = await perception_service.save_bundle(req)
    return StatusResponse(message="perception bundle saved", data=res)


@router.get("/captures/{capture_id}", response_model=StatusResponse)
async def get_capture(capture_id: str) -> StatusResponse:
    doc = await perception_service.get_capture(capture_id)
    return StatusResponse(data=doc)


@router.patch("/strawberries/{berry_id}", response_model=StatusResponse)
async def update_strawberry(berry_id: str, status: str) -> StatusResponse:
    await perception_service.update_strawberry_status(berry_id, status)
    return StatusResponse(message="strawberry updated", data={"berry_id": berry_id})


@router.post("/stem-targets", response_model=StatusResponse)
async def add_stem_target(req: StemTargetCreate) -> StatusResponse:
    await perception_service.add_stem_target(req)
    return StatusResponse(message="stem target recorded")


@router.post("/perception-faults", response_model=StatusResponse)
async def create_perception_fault(req: PerceptionFaultCreate) -> StatusResponse:
    await perception_service.record_fault(req)
    return StatusResponse(message="perception fault recorded")
