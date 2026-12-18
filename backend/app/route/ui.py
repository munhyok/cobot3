from datetime import datetime, timezone
import math
import re
from time import time_ns

from fastapi import APIRouter, HTTPException, Query

from app.core.config import settings
from app.core.database import mongo_manager
from app.schema.common import StatusResponse
from app.schema.ui import SessionMemoUpdate

FIELDS = (
    "berry_id",
    "session_id",
    "zone_id",
    "ripeness",
    "confidence",
    "cut_retry_count",
    "status",
    "fail_reason",
    "cycle_time_sec",
)

ROBOT_IDS = ("harvester", "loader_front", "loader_back")

NAV_GAP_NS = 20 * 1_000_000_000
MAX_SPOTS = 5000
_spot_cache: dict[str, tuple[float, float]] = {}

router = APIRouter(prefix="/ui", tags=["UI"])


async def _read_berries(session_id: str, limit: int | None = None) -> list[dict]:
    """그 세션에서 수확을 시도한 딸기들, 최근 것부터. limit 이 없으면 전부."""
    db = mongo_manager.get_db()
    logs = (
        await db["harvest_logs"]
        .find({"session_id": session_id})
        .sort("_id", -1)
        .limit(limit or 0)
        .to_list()
    )

    images = (
        db[f"{settings.GRIDFS_BUCKET_NAME}.files"]
        .find(
            {"metadata.berry_id": {"$in": [log["berry_id"] for log in logs]}, "metadata.kind": "RGB"},
            {"metadata.berry_id": 1},
        )
        .sort("_id", 1)
    )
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
    return StatusResponse(data=await _read_berries(session_id, limit))


async def _is_picking(session_id: str) -> bool:
    """수확을 시작하면 결과가 빈 기록이 먼저 생긴다. 끝나지 않은 세션의 마지막 기록에 결과가 없으면 지금 따는 중이다."""
    db = mongo_manager.get_db()
    if await db["sim_sessions"].find_one({"session_id": session_id, "status": "STOPPED"}):
        return False
    last = await db["harvest_logs"].find_one(
        {"session_id": session_id}, sort=[("_id", -1)]
    )
    return last is not None and last.get("status") is None


def _started_key(session_id: str | None) -> str:
    """세션 이름(v3_YYYYMMDD_HHMMSS_xxxxxx)에 들어 있는 시작 시각. 없으면 빈 글자."""
    at = re.search(r"\d{8}_\d{6}", session_id or "")
    return at.group() if at else ""


async def _current_session() -> str | None:
    """가장 늦게 시작한 세션. 시작할 때 세션 등록이 실패해도 기록은 쌓이므로 sim_sessions 만 보지 않는다."""
    db = mongo_manager.get_db()
    found = []
    for name in ("sim_sessions", "nav_logs", "harvest_logs"):
        doc = await db[name].find_one({}, {"session_id": 1}, sort=[("_id", -1)])
        if doc and _started_key(doc["session_id"]):
            found.append(doc["session_id"])
    return max(found, key=_started_key, default=None)


@router.get("/robots", response_model=StatusResponse)
async def robot_positions() -> StatusResponse:
    db = mongo_manager.get_db()
    session_id = await _current_session()
    if session_id is None:
        return StatusResponse(data={"session_id": None, "picking": False, "robots": []})

    robots = []
    for robot_id in ROBOT_IDS:
        log = await db["nav_logs"].find_one(
            {"session_id": session_id, "robot_id": robot_id}, sort=[("timestamp", -1)]
        )
        if log is not None:
            robots.append(
                {
                    "robot_id": robot_id,
                    "stamp_ms": log["timestamp"] // 1_000_000,
                    "age_ms": time_ns() // 1_000_000 - log["timestamp"] // 1_000_000,
                    "x": log["robot_x"],
                    "y": log["robot_y"],
                    "yaw": log["yaw"],
                    "vel": log["linear_vel"],
                    "state": log["nav_state_code"],
                }
            )
    return StatusResponse(
        data={"session_id": session_id, "picking": await _is_picking(session_id), "robots": robots}
    )


@router.get("/harvest-counts", response_model=StatusResponse)
async def harvest_counts(session_id: str = Query(max_length=64)) -> StatusResponse:
    db = mongo_manager.get_db()
    cursor = await db["harvest_logs"].aggregate(
        [
            {"$match": {"session_id": session_id, "status": {"$ne": None}}},
            {"$group": {"_id": {"status": "$status", "ripeness": "$ripeness"}, "count": {"$sum": 1}}},
        ]
    )
    groups = [{**row["_id"], "count": row["count"]} for row in await cursor.to_list()]
    return StatusResponse(data={"groups": groups, "picking": await _is_picking(session_id)})


async def _berry_spot(log: dict) -> tuple[float, float] | None:
    berry_id = log["berry_id"]
    if berry_id in _spot_cache:
        return _spot_cache[berry_id]
    stem = log.get("stem_pose_base") or {}
    sx, sy = stem.get("x"), stem.get("y")
    if not isinstance(sx, (int, float)) or not isinstance(sy, (int, float)):
        return None
    at = int(log["_id"].generation_time.timestamp()) * 1_000_000_000
    nav_logs = mongo_manager.get_db()["nav_logs"]
    robot = {"session_id": log["session_id"], "robot_id": "harvester"}
    nav = await nav_logs.find_one(
        {**robot, "timestamp": {"$gte": at - NAV_GAP_NS, "$lte": at}}, sort=[("timestamp", -1)]
    ) or await nav_logs.find_one(
        {**robot, "timestamp": {"$gt": at, "$lte": at + NAV_GAP_NS}}, sort=[("timestamp", 1)]
    )
    if nav is None:
        return None
    cos_v, sin_v = math.cos(nav["yaw"]), math.sin(nav["yaw"])
    spot = (
        round(nav["robot_x"] + sx * cos_v - sy * sin_v, 3),
        round(nav["robot_y"] + sx * sin_v + sy * cos_v, 3),
    )
    _spot_cache[berry_id] = spot
    return spot


@router.get("/harvest-map", response_model=StatusResponse)
async def harvest_map(session_id: str | None = Query(default=None, max_length=64)) -> StatusResponse:
    query: dict = {"status": {"$in": ["SUCCESS", "FAIL"]}}
    if session_id is not None:
        query["session_id"] = session_id
    logs = await mongo_manager.get_db()["harvest_logs"].find(query).sort("_id", -1).limit(MAX_SPOTS).to_list()
    spots = []
    for log in logs:
        x, y = await _berry_spot(log) or (None, None)
        spots.append(
            {
                **{key: log.get(key) for key in ("berry_id", "zone_id", "status", "fail_reason", "ripeness")},
                "odom_x": x,
                "odom_y": y,
            }
        )
    return StatusResponse(data=spots)


@router.get("/sessions", response_model=StatusResponse)
async def all_sessions() -> StatusResponse:
    db = mongo_manager.get_db()
    sessions: dict[str, dict] = {}

    def entry(session_id: str) -> dict:
        return sessions.setdefault(
            session_id,
            {"session_id": session_id, "start_ms": None, "end_ms": None, "attempts": 0, "success": 0, "memo": None},
        )

    async for doc in db["sim_sessions"].find({}, {"session_id": 1}):
        entry(doc["session_id"])
    async for row in await db["nav_logs"].aggregate(
        [{"$group": {"_id": "$session_id", "start": {"$min": "$timestamp"}, "end": {"$max": "$timestamp"}}}]
    ):
        entry(row["_id"]).update(start_ms=row["start"] // 1_000_000, end_ms=row["end"] // 1_000_000)
    async for row in await db["harvest_logs"].aggregate(
        [
            {"$match": {"status": {"$ne": None}}},
            {
                "$group": {
                    "_id": "$session_id",
                    "attempts": {"$sum": 1},
                    "success": {"$sum": {"$cond": [{"$eq": ["$status", "SUCCESS"]}, 1, 0]}},
                }
            },
        ]
    ):
        entry(row["_id"]).update(attempts=row["attempts"], success=row["success"])
    async for doc in db["session_memos"].find({}, {"session_id": 1, "memo": 1}):
        if doc["session_id"] in sessions:
            sessions[doc["session_id"]]["memo"] = doc["memo"]
    return StatusResponse(
        data=sorted(sessions.values(), key=lambda s: _started_key(s["session_id"]), reverse=True)
    )


async def _session_exists(session_id: str) -> bool:
    db = mongo_manager.get_db()
    for name in ("sim_sessions", "nav_logs", "harvest_logs"):
        if await db[name].find_one({"session_id": session_id}, {"_id": 1}):
            return True
    return False


@router.patch("/sessions/{session_id}", response_model=StatusResponse)
async def update_session_memo(session_id: str, req: SessionMemoUpdate) -> StatusResponse:
    """세션 메모를 저장한다. 빈 글자를 보내면 메모를 비운다."""
    if not await _session_exists(session_id):
        raise HTTPException(status_code=404, detail="Session not found")
    await mongo_manager.get_db()["session_memos"].update_one(
        {"session_id": session_id},
        {"$set": {"memo": req.memo, "updated_at": datetime.now(timezone.utc)}},
        upsert=True,
    )
    return StatusResponse(data={"session_id": session_id, "memo": req.memo})


@router.get("/replay", response_model=StatusResponse)
async def replay(session_id: str = Query(max_length=64)) -> StatusResponse:
    db = mongo_manager.get_db()
    robots = {robot_id: [] for robot_id in ROBOT_IDS}
    async for log in db["nav_logs"].find({"session_id": session_id}).sort("timestamp", 1):
        if log["robot_id"] in robots:
            robots[log["robot_id"]].append(
                [
                    log["timestamp"] // 1_000_000,
                    log["robot_x"],
                    log["robot_y"],
                    log["yaw"],
                    log["linear_vel"],
                    log["nav_state_code"],
                ]
            )
    arms = []
    async for alog in db["arm_logs"].find({"session_id": session_id}).sort("timestamp", 1):
        arms.append(
            [
                alog["timestamp"] // 1_000_000,
                alog["joint_positions"],
                alog.get("gripper_rad"),
            ]
        )
    return StatusResponse(
        data={"robots": robots, "arms": arms, "berries": await _read_berries(session_id)}
    )


SESSION_COLLECTIONS = (
    "sim_sessions",
    "session_memos",
    "nav_logs",
    "arm_logs",
    "zone_events",
    "detection_events",
    "stop_pose_logs",
    "harvest_logs",
    "harvest_results",
    "exchange_missions",
    "crates",
    "work_items",
    "processed_events",
    "world_reference",
    "capture",
    "detection",
    "strawberry",
    "stem_targets",
    "perception_fault",
    "metrics",
)
RUNNING_GUARD_MS = 60_000


async def _is_session_running(session_id: str) -> bool:
    cur = await _current_session()
    if session_id != cur:
        return False
    db = mongo_manager.get_db()
    if await db["sim_sessions"].find_one({"session_id": session_id, "status": "STOPPED"}):
        return False
    now_ms = time_ns() // 1_000_000
    any_nav = False
    for robot_id in ROBOT_IDS:
        log = await db["nav_logs"].find_one(
            {"session_id": session_id, "robot_id": robot_id}, sort=[("timestamp", -1)]
        )
        if log is not None:
            any_nav = True
            if (now_ms - (log["timestamp"] // 1_000_000)) < RUNNING_GUARD_MS:
                return True
    return not any_nav


@router.delete("/sessions/{session_id}", response_model=StatusResponse)
async def delete_session(session_id: str) -> StatusResponse:
    if await _is_session_running(session_id):
        raise HTTPException(status_code=409, detail="Cannot delete a running session")

    db = mongo_manager.get_db()
    berry_ids = await db["harvest_logs"].distinct("berry_id", {"session_id": session_id})
    capture_ids = await db["capture"].distinct("capture_id", {"session_id": session_id})
    crate_ids = await db["crates"].distinct("crate_id", {"session_id": session_id})

    or_filters: list[dict] = [{"metadata.session_id": session_id}]
    if berry_ids:
        or_filters.append({"metadata.berry_id": {"$in": berry_ids}})
    if capture_ids:
        or_filters.append({"metadata.capture_id": {"$in": capture_ids}})

    bucket = mongo_manager.get_bucket()
    files_col = db[f"{settings.GRIDFS_BUCKET_NAME}.files"]
    deleted_images = 0
    async for fdoc in files_col.find({"$or": or_filters}, {"_id": 1}):
        try:
            await bucket.delete(fdoc["_id"])
            deleted_images += 1
        except Exception:
            pass

    deleted: dict[str, int] = {}
    for col in SESSION_COLLECTIONS:
        res = await db[col].delete_many({"session_id": session_id})
        if res.deleted_count:
            deleted[col] = int(res.deleted_count)
    if crate_ids:
        res_slots = await db["crate_slots"].delete_many({"crate_id": {"$in": crate_ids}})
        if res_slots.deleted_count:
            deleted["crate_slots"] = int(res_slots.deleted_count)

    for bid in berry_ids:
        _spot_cache.pop(bid, None)

    return StatusResponse(
        data={"session_id": session_id, "deleted": deleted, "deleted_images": deleted_images}
    )
