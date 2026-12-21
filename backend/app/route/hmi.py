import asyncio
from collections.abc import AsyncIterator

from fastapi import APIRouter, WebSocket, WebSocketDisconnect
from fastapi.responses import StreamingResponse

from app.core.config import settings
from app.core.database import mongo_manager
from app.schema.hmi import HmiCommandRequest, HmiCommandResponse
from app.service.ros_bridge import ros_bridge_service

router = APIRouter(prefix="/hmi", tags=["HMI & Telemetry"])


@router.post("/command", response_model=HmiCommandResponse)
async def handle_command(payload: HmiCommandRequest) -> HmiCommandResponse:
    dispatched = ros_bridge_service.dispatch_command(payload)
    return HmiCommandResponse(
        ok=True,
        action=payload.action,
        ros_active=ros_bridge_service.ros_active,
        dispatched=dispatched,
    )


async def _mjpeg_generator(stream: str, quality: int) -> AsyncIterator[bytes]:
    last_seq = 0
    try:
        while True:
            jpeg, last_seq = await asyncio.to_thread(
                ros_bridge_service.store.get_encoded_frame,
                stream,
                last_seq,
                quality,
            )
            if jpeg is not None:
                yield (
                    b"--frame\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                    + jpeg
                    + b"\r\n"
                )
            await asyncio.sleep(settings.MJPEG_POLL_INTERVAL_SEC)
    except asyncio.CancelledError:
        return


@router.get("/camera.mjpeg")
async def camera_mjpeg() -> StreamingResponse:
    return StreamingResponse(
        _mjpeg_generator("camera", settings.CAMERA_JPEG_QUALITY),
        media_type="multipart/x-mixed-replace; boundary=frame",
    )


@router.get("/overview.mjpeg")
async def overview_mjpeg() -> StreamingResponse:
    return StreamingResponse(
        _mjpeg_generator("overview", settings.OVERVIEW_JPEG_QUALITY),
        media_type="multipart/x-mixed-replace; boundary=frame",
    )


@router.get("/harvest_order.mjpeg")
async def harvest_order_mjpeg() -> StreamingResponse:
    return StreamingResponse(
        _mjpeg_generator("harvest_order", settings.CAMERA_JPEG_QUALITY),
        media_type="multipart/x-mixed-replace; boundary=frame",
    )


@router.get("/ystation_top.mjpeg")
async def ystation_top_mjpeg() -> StreamingResponse:
    return StreamingResponse(
        _mjpeg_generator("ystation_top", settings.OVERVIEW_JPEG_QUALITY),
        media_type="multipart/x-mixed-replace; boundary=frame",
    )


@router.websocket("/ws/telemetry")
async def ws_telemetry(ws: WebSocket) -> None:
    await ws.accept()
    try:
        while True:
            mongo_ok = await mongo_manager.ping_cached()
            snapshot = ros_bridge_service.store.snapshot(mongo_ok=mongo_ok)
            await ws.send_json(snapshot)
            await asyncio.sleep(settings.TELEMETRY_PUSH_INTERVAL_SEC)
    except (WebSocketDisconnect, asyncio.CancelledError):
        return
