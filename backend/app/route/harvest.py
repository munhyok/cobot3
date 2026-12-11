from fastapi import APIRouter

from app.schema.common import StatusResponse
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
from app.service.harvest_service import harvest_service

router = APIRouter(tags=["Harvest & Fleet"])


@router.post("/harvest-logs", response_model=StatusResponse)
async def upsert_harvest_log(req: HarvestLogCreate) -> StatusResponse:
    await harvest_service.upsert_harvest_log(req)
    return StatusResponse(message="harvest log saved", data={"berry_id": req.berry_id})


@router.get("/harvest-logs/{berry_id}", response_model=StatusResponse)
async def get_harvest_log(berry_id: str) -> StatusResponse:
    doc = await harvest_service.get_harvest_log(berry_id)
    return StatusResponse(data=doc)


@router.put("/robots/{robot_id}/status", response_model=StatusResponse)
async def upsert_robot_status(robot_id: str, req: RobotStatusUpsert) -> StatusResponse:
    req.robot_id = robot_id
    await harvest_service.upsert_robot_status(req)
    return StatusResponse(message="robot status updated", data={"robot_id": robot_id})


@router.get("/robots", response_model=StatusResponse)
async def list_robots() -> StatusResponse:
    docs = await harvest_service.list_robots()
    return StatusResponse(data=docs)


@router.post("/crates", response_model=StatusResponse)
async def create_crate(req: CrateCreate) -> StatusResponse:
    await harvest_service.create_crate(req)
    return StatusResponse(message="crate created", data={"crate_id": req.crate_id})


@router.get("/crates/{crate_id}", response_model=StatusResponse)
async def get_crate_detail(crate_id: str) -> StatusResponse:
    doc = await harvest_service.get_crate_detail(crate_id)
    return StatusResponse(data=doc)


@router.post("/work-items", response_model=StatusResponse)
async def upsert_work_item(req: WorkItemUpsert) -> StatusResponse:
    await harvest_service.upsert_work_item(req)
    return StatusResponse(message="work item saved", data={"work_id": req.work_id})


@router.post("/events/cut-done", response_model=StatusResponse)
async def event_cut_done(req: CutDoneEventRequest) -> StatusResponse:
    res = await harvest_service.process_cut_done(req)
    return StatusResponse(message="cut-done processed", data=res)


@router.post("/events/place-result", response_model=StatusResponse)
async def event_place_result(req: PlaceResultEventRequest) -> StatusResponse:
    res = await harvest_service.process_place_result(req)
    return StatusResponse(message="place-result processed", data=res)


@router.post("/events/exchange-result", response_model=StatusResponse)
async def event_exchange_result(req: ExchangeResultEventRequest) -> StatusResponse:
    res = await harvest_service.process_exchange_result(req)
    return StatusResponse(message="exchange-result processed", data=res)


@router.post("/errors", response_model=StatusResponse)
async def record_error(req: ErrorLogCreate) -> StatusResponse:
    await harvest_service.record_error(req)
    return StatusResponse(message="error recorded", data={"error_id": req.error_id})


@router.patch("/errors/{error_id}/resolve", response_model=StatusResponse)
async def resolve_error(error_id: str, req: ErrorResolveRequest) -> StatusResponse:
    await harvest_service.resolve_error(error_id, req)
    return StatusResponse(message="error resolved", data={"error_id": error_id})
