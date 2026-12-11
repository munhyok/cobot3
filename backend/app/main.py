from contextlib import asynccontextmanager
from fastapi import FastAPI

from app.core.config import settings
from app.core.database import mongo_manager
from app.route import analytics, harvest, health, images, mlops, navigation, perception


@asynccontextmanager
async def lifespan(_: FastAPI):
    await mongo_manager.connect()
    try:
        yield
    finally:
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
