from contextlib import asynccontextmanager
import logging

from fastapi import FastAPI, HTTPException
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from app.core.config import settings
from app.core.database import mongo_manager
from app.route import analytics, harvest, health, hmi, images, mlops, navigation, perception, ui
from app.service.ros_bridge import ros_bridge_service

logger = logging.getLogger(__name__)


class FrontendStaticFiles(StaticFiles):
    """Serve frontend static assets without exposing legacy Python server files."""

    async def get_response(self, path: str, scope):  # type: ignore[override]
        if path.endswith(".py"):
            raise HTTPException(status_code=404, detail="Not Found")
        response = await super().get_response(path, scope)
        if path.endswith((".html", ".css", ".js")):
            response.headers["Cache-Control"] = "no-cache"
        return response


@asynccontextmanager
async def lifespan(_: FastAPI):
    await mongo_manager.connect()
    ros_bridge_service.start()
    try:
        yield
    finally:
        ros_bridge_service.stop()
        await mongo_manager.close()


app = FastAPI(title=settings.APP_NAME, lifespan=lifespan)

prefix = settings.API_V1_PREFIX
app.include_router(health.router, prefix=prefix)
app.include_router(images.router, prefix=prefix)
app.include_router(navigation.router, prefix=prefix)
app.include_router(perception.router, prefix=prefix)
app.include_router(harvest.router, prefix=prefix)
app.include_router(mlops.router, prefix=prefix)
app.include_router(analytics.router, prefix=prefix)
app.include_router(hmi.router, prefix=prefix)
app.include_router(ui.router, prefix=prefix)

if settings.ENABLE_FRONTEND_SERVING:
    if settings.FRONTEND_DIR.is_dir():

        @app.get("/", include_in_schema=False)
        async def frontend_index() -> FileResponse:
            return FileResponse(
                settings.FRONTEND_DIR / "index.html",
                headers={"Cache-Control": "no-cache"},
            )

        app.mount("/", FrontendStaticFiles(directory=settings.FRONTEND_DIR), name="frontend")
    else:
        logger.warning("FRONTEND_DIR does not exist (%s); skipping static mount.", settings.FRONTEND_DIR)
