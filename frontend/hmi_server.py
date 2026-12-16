"""백엔드 서버(app.main)에 화면용 읽기 전용 조회를 더해 실행한다. 백엔드 코드는 바꾸지 않고 불러 쓰기만 한다.

    GET /api/v1/ui/berries?limit=60     최근 수확을 시도한 딸기들과 그 스캔 사진 번호
    GET /api/v1/ui/robots               가장 최근 세션에서 로봇마다 마지막으로 기록된 위치 (db_logger 가 1초마다 남긴다)
    GET /api/v1/ui/harvest-counts?day=  그날(YYYYMMDD) 수확 기록을 결과와 숙도별로 센 값

실행: backend 폴더에서 원래 명령의 `app.main:app` 을 `hmi_server:app --app-dir ../frontend` 로 바꾼다.
"""

from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "backend"))

from fastapi import APIRouter, Query  # noqa: E402

from app.core.config import settings  # noqa: E402
from app.core.database import mongo_manager  # noqa: E402
from app.main import app  # noqa: E402
from app.schema.common import StatusResponse  # noqa: E402

FIELDS = (
    "berry_id", "session_id", "zone_id", "ripeness", "confidence", "cut_retry_count",
    "status", "fail_reason", "cycle_time_sec",
)

ROBOT_IDS = ("harvester", "loader_front", "loader_back")

router = APIRouter(prefix=f"{settings.API_V1_PREFIX}/ui", tags=["UI (read only)"])


@router.get("/berries", response_model=StatusResponse)
async def recent_berries(limit: int = Query(default=60, ge=1, le=200)) -> StatusResponse:
    db = mongo_manager.get_db()
    logs = await db["harvest_logs"].find({}).sort("_id", -1).limit(limit).to_list()

    # 딸기 번호가 적힌 RGB 사진 = 그 딸기를 목표로 정했을 때의 스캔 사진
    images = db[f"{settings.GRIDFS_BUCKET_NAME}.files"].find(
        {"metadata.berry_id": {"$in": [log["berry_id"] for log in logs]}, "metadata.kind": "RGB"},
        {"metadata.berry_id": 1},
    ).sort("_id", 1)
    scan_ids = {img["metadata"]["berry_id"]: str(img["_id"]) async for img in images}

    return StatusResponse(data=[
        {
            **{key: log.get(key) for key in FIELDS},
            "started_at": log["_id"].generation_time.isoformat(),
            "scan_image_id": scan_ids.get(log["berry_id"]),
        }
        for log in logs
    ])


async def is_picking(session_id: str) -> bool:
    """수확을 시작하면 결과가 빈 기록이 먼저 생긴다. 마지막 기록에 결과가 없으면 지금 따는 중이다."""
    last = await mongo_manager.get_db()["harvest_logs"].find_one({"session_id": session_id}, sort=[("_id", -1)])
    return last is not None and last.get("status") is None


@router.get("/robots", response_model=StatusResponse)
async def robot_positions() -> StatusResponse:
    db = mongo_manager.get_db()
    session = await db["sim_sessions"].find_one({}, sort=[("_id", -1)])
    if session is None:
        return StatusResponse(data={"session_id": None, "picking": False, "robots": []})
    session_id = session["session_id"]

    robots = []
    for robot_id in ROBOT_IDS:
        log = await db["nav_logs"].find_one(
            {"session_id": session_id, "robot_id": robot_id}, sort=[("timestamp", -1)]
        )
        if log is not None:
            robots.append({
                "robot_id": robot_id,
                "stamp_ms": log["timestamp"] // 1_000_000,
                "age_ms": time.time_ns() // 1_000_000 - log["timestamp"] // 1_000_000,
                "x": log["robot_x"],
                "y": log["robot_y"],
                "yaw": log["yaw"],
                "vel": log["linear_vel"],
                "state": log["nav_state_code"],
            })
    return StatusResponse(data={"session_id": session_id, "picking": await is_picking(session_id), "robots": robots})


@router.get("/harvest-counts", response_model=StatusResponse)
async def harvest_counts(day: str = Query(pattern=r"^\d{8}$")) -> StatusResponse:
    db = mongo_manager.get_db()
    cursor = await db["harvest_logs"].aggregate([
        {"$match": {"session_id": {"$regex": f"^v3_{day}_"}, "status": {"$ne": None}}},
        {"$group": {"_id": {"status": "$status", "ripeness": "$ripeness"}, "count": {"$sum": 1}}},
    ])
    groups = [{**row["_id"], "count": row["count"]} for row in await cursor.to_list()]

    session = await db["sim_sessions"].find_one({}, sort=[("_id", -1)])
    running = session is not None and session.get("status") == "RUNNING" and session["session_id"].startswith(f"v3_{day}_")
    picking = running and await is_picking(session["session_id"])
    return StatusResponse(data={"groups": groups, "picking": picking})


added = len(app.router.routes)
app.include_router(router)
# "/" 에 걸린 화면 파일 제공이 모든 주소를 먼저 받으므로, 방금 더한 조회를 맨 앞으로 옮긴다
app.router.routes[:] = app.router.routes[added:] + app.router.routes[:added]
