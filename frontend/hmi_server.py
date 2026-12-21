"""백엔드 서버(app.main)에 화면용 읽기 전용 조회를 더해 실행한다. 백엔드 코드는 바꾸지 않고 불러 쓰기만 한다.

    GET /api/v1/ui/robots                      현재 세션과, 로봇마다 마지막으로 기록된 위치 (db_logger 가 1초마다 남긴다)
    GET /api/v1/ui/berries?session_id=&limit=  그 세션에서 최근 수확을 시도한 딸기들과 그 스캔 사진 번호
    GET /api/v1/ui/harvest-counts?session_id=  그 세션의 수확 기록을 결과와 숙도별로 센 값
    GET /api/v1/ui/harvest-map?session_id=     수확을 시도한 자리와 결과. session_id 가 없으면 모든 세션
    GET /api/v1/ui/sessions                    기록이 남아 있는 모든 세션 (최근 것부터)
    GET /api/v1/ui/replay?session_id=          그 세션을 다시 재생할 때 쓰는 로봇 위치 전부와 딸기 전부

실행: backend 폴더에서 원래 명령의 `app.main:app` 을 `hmi_server:app --app-dir ../frontend` 로 바꾼다.
"""

import math
from pathlib import Path
import re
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


async def read_berries(session_id: str, limit: int | None = None) -> list[dict]:
    """그 세션에서 수확을 시도한 딸기들, 최근 것부터. limit 이 없으면 전부."""
    db = mongo_manager.get_db()
    logs = await db["harvest_logs"].find({"session_id": session_id}).sort("_id", -1).limit(limit or 0).to_list()

    # 딸기 번호가 적힌 RGB 사진 = 그 딸기를 목표로 정했을 때의 스캔 사진
    images = db[f"{settings.GRIDFS_BUCKET_NAME}.files"].find(
        {"metadata.berry_id": {"$in": [log["berry_id"] for log in logs]}, "metadata.kind": "RGB"},
        {"metadata.berry_id": 1},
    ).sort("_id", 1)
    scan_ids = {img["metadata"]["berry_id"]: str(img["_id"]) async for img in images}

    return [
        {
            **{key: log.get(key) for key in FIELDS},
            "started_at": log["_id"].generation_time.isoformat(),
            "scan_image_id": scan_ids.get(log["berry_id"]),
        }
        for log in logs
    ]


@router.get("/berries", response_model=StatusResponse)
async def recent_berries(
    session_id: str = Query(max_length=64), limit: int = Query(default=60, ge=1, le=200)
) -> StatusResponse:
    return StatusResponse(data=await read_berries(session_id, limit))


async def is_picking(session_id: str) -> bool:
    """수확을 시작하면 결과가 빈 기록이 먼저 생긴다. 끝나지 않은 세션의 마지막 기록에 결과가 없으면 지금 따는 중이다."""
    db = mongo_manager.get_db()
    if await db["sim_sessions"].find_one({"session_id": session_id, "status": "STOPPED"}):
        return False
    last = await db["harvest_logs"].find_one({"session_id": session_id}, sort=[("_id", -1)])
    return last is not None and last.get("status") is None


def started_key(session_id: str | None) -> str:
    """세션 이름(v3_YYYYMMDD_HHMMSS_xxxxxx)에 들어 있는 시작 시각. 없으면 빈 글자."""
    at = re.search(r"\d{8}_\d{6}", session_id or "")
    return at.group() if at else ""


async def current_session() -> str | None:
    """가장 늦게 시작한 세션. 시작할 때 세션 등록이 실패해도 기록은 쌓이므로 sim_sessions 만 보지 않는다."""
    db = mongo_manager.get_db()
    found = []
    for name in ("sim_sessions", "nav_logs", "harvest_logs"):
        doc = await db[name].find_one({}, {"session_id": 1}, sort=[("_id", -1)])
        if doc and started_key(doc["session_id"]):
            found.append(doc["session_id"])
    return max(found, key=started_key, default=None)


@router.get("/robots", response_model=StatusResponse)
async def robot_positions() -> StatusResponse:
    db = mongo_manager.get_db()
    session_id = await current_session()
    if session_id is None:
        return StatusResponse(data={"session_id": None, "picking": False, "robots": []})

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
async def harvest_counts(session_id: str = Query(max_length=64)) -> StatusResponse:
    db = mongo_manager.get_db()
    cursor = await db["harvest_logs"].aggregate([
        {"$match": {"session_id": session_id, "status": {"$ne": None}}},
        {"$group": {"_id": {"status": "$status", "ripeness": "$ripeness"}, "count": {"$sum": 1}}},
    ])
    groups = [{**row["_id"], "count": row["count"]} for row in await cursor.to_list()]
    return StatusResponse(data={"groups": groups, "picking": await is_picking(session_id)})


NAV_GAP_NS = 20 * 1_000_000_000  # 이보다 오래된 로봇 위치로는 딸기 자리를 계산하지 않는다
MAX_SPOTS = 5000
spot_cache: dict[str, tuple[float, float]] = {}  # 한 번 딴 자리는 바뀌지 않으므로 다시 조회하지 않는다


async def berry_spot(log: dict) -> tuple[float, float] | None:
    """딸기 줄기의 /odom 좌표 (x, y) [m].

    stem_pose_base 는 팔 받침대(m0609_base) 기준이다. v3 월드에서 팔 받침대는 차체(base_link)의 바로 위에 같은 방향으로
    달려 있으므로(final_test_v3.usd 에서 확인), 수확하던 때의 로봇 위치와 방향만 더하면 된다.
    """
    berry_id = log["berry_id"]
    if berry_id in spot_cache:
        return spot_cache[berry_id]
    stem = log.get("stem_pose_base") or {}
    sx, sy = stem.get("x"), stem.get("y")
    if not isinstance(sx, (int, float)) or not isinstance(sy, (int, float)):
        return None
    at = int(log["_id"].generation_time.timestamp()) * 1_000_000_000
    nav_logs = mongo_manager.get_db()["nav_logs"]
    robot = {"session_id": log["session_id"], "robot_id": "harvester"}
    # 수확하는 동안 로봇은 서 있다
    nav = await nav_logs.find_one(
        {**robot, "timestamp": {"$gte": at - NAV_GAP_NS, "$lte": at}}, sort=[("timestamp", -1)]
    ) or await nav_logs.find_one({**robot, "timestamp": {"$gt": at, "$lte": at + NAV_GAP_NS}}, sort=[("timestamp", 1)])
    if nav is None:
        return None
    cos, sin = math.cos(nav["yaw"]), math.sin(nav["yaw"])
    spot = (round(nav["robot_x"] + sx * cos - sy * sin, 3), round(nav["robot_y"] + sx * sin + sy * cos, 3))
    spot_cache[berry_id] = spot
    return spot


async def read_spots(session_id: str | None = None) -> list[dict]:
    """결과가 나온 수확마다 자리와 결과. 자리를 알 수 없으면 odom_x 와 odom_y 가 None 이다."""
    query: dict = {"status": {"$in": ["SUCCESS", "FAIL"]}}
    if session_id is not None:
        query["session_id"] = session_id
    logs = await mongo_manager.get_db()["harvest_logs"].find(query).sort("_id", -1).limit(MAX_SPOTS).to_list()
    spots = []
    for log in logs:
        x, y = await berry_spot(log) or (None, None)
        spots.append({
            **{key: log.get(key) for key in ("berry_id", "zone_id", "status", "fail_reason", "ripeness")},
            "odom_x": x,
            "odom_y": y,
        })
    return spots


@router.get("/harvest-map", response_model=StatusResponse)
async def harvest_map(session_id: str | None = Query(default=None, max_length=64)) -> StatusResponse:
    return StatusResponse(data=await read_spots(session_id))


@router.get("/sessions", response_model=StatusResponse)
async def all_sessions() -> StatusResponse:
    db = mongo_manager.get_db()
    # 세션 등록에 실패했거나(sim_sessions 에 없음) 기록 없이 끝난 세션도 있어 세 곳을 합친다
    sessions: dict[str, dict] = {}

    def entry(session_id: str) -> dict:
        return sessions.setdefault(
            session_id, {"session_id": session_id, "start_ms": None, "end_ms": None, "attempts": 0, "success": 0}
        )

    async for doc in db["sim_sessions"].find({}, {"session_id": 1}):
        entry(doc["session_id"])
    async for row in await db["nav_logs"].aggregate([
        {"$group": {"_id": "$session_id", "start": {"$min": "$timestamp"}, "end": {"$max": "$timestamp"}}},
    ]):
        entry(row["_id"]).update(start_ms=row["start"] // 1_000_000, end_ms=row["end"] // 1_000_000)
    async for row in await db["harvest_logs"].aggregate([
        {"$match": {"status": {"$ne": None}}},
        {"$group": {
            "_id": "$session_id",
            "attempts": {"$sum": 1},
            "success": {"$sum": {"$cond": [{"$eq": ["$status", "SUCCESS"]}, 1, 0]}},
        }},
    ]):
        entry(row["_id"]).update(attempts=row["attempts"], success=row["success"])
    return StatusResponse(data=sorted(sessions.values(), key=lambda s: started_key(s["session_id"]), reverse=True))


@router.get("/replay", response_model=StatusResponse)
async def replay(session_id: str = Query(max_length=64)) -> StatusResponse:
    db = mongo_manager.get_db()
    robots = {robot_id: [] for robot_id in ROBOT_IDS}
    async for log in db["nav_logs"].find({"session_id": session_id}).sort("timestamp", 1):
        if log["robot_id"] in robots:
            robots[log["robot_id"]].append([
                log["timestamp"] // 1_000_000, log["robot_x"], log["robot_y"], log["yaw"],
                log["linear_vel"], log["nav_state_code"],
            ])
    return StatusResponse(data={"robots": robots, "berries": await read_berries(session_id)})


added = len(app.router.routes)
app.include_router(router)
# "/" 에 걸린 화면 파일 제공이 모든 주소를 먼저 받으므로, 방금 더한 조회를 맨 앞으로 옮긴다
app.router.routes[:] = app.router.routes[added:] + app.router.routes[:added]
