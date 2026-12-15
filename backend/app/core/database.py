from collections.abc import Awaitable, Callable
import logging
import time
from typing import TypeVar

from gridfs.asynchronous import AsyncGridFSBucket
from pymongo import AsyncMongoClient
from pymongo.asynchronous.client_session import AsyncClientSession
from pymongo.asynchronous.database import AsyncDatabase
from pymongo.errors import CollectionInvalid, PyMongoError

from app.core.config import settings
from app.core.exceptions import ServiceUnavailableError
from app.model import ALL_COLLECTIONS

logger = logging.getLogger(__name__)
T = TypeVar("T")


class MongoManager:
    """Manages PyMongo AsyncMongoClient, database, GridFS bucket, and transactions."""

    def __init__(self) -> None:
        self.client: AsyncMongoClient | None = None
        self.db: AsyncDatabase | None = None
        self.fs_bucket: AsyncGridFSBucket | None = None
        self.connected: bool = False
        self._last_ping_ts: float = 0.0
        self._last_ping_ok: bool = False

    async def connect(self) -> None:
        self.client = AsyncMongoClient(
            settings.MONGO_URI,
            serverSelectionTimeoutMS=settings.MONGO_CONNECT_TIMEOUT_MS,
            connectTimeoutMS=settings.MONGO_CONNECT_TIMEOUT_MS,
        )
        self.db = self.client[settings.MONGO_DB_NAME]
        self.fs_bucket = AsyncGridFSBucket(self.db, bucket_name=settings.GRIDFS_BUCKET_NAME)

        try:
            ping_res = await self.db.command("ping")
            if ping_res.get("ok") != 1.0:
                raise PyMongoError("MongoDB ping returned non-OK status")
            if settings.INIT_COLLECTIONS_ON_STARTUP:
                await self.ensure_collections_and_indexes()
            self.connected = True
            self._last_ping_ok = True
            self._last_ping_ts = time.monotonic()
        except (PyMongoError, OSError, TimeoutError) as exc:
            await self.close()
            if settings.REQUIRE_MONGO_ON_STARTUP:
                raise
            logger.warning(
                "MongoDB unavailable at startup (%s); running in degraded mode "
                "(HMI/ROS endpoints stay active, DB endpoints return 503).",
                exc,
            )

    async def close(self) -> None:
        if self.client is not None:
            await self.client.close()
            self.client = None
            self.db = None
            self.fs_bucket = None
        self.connected = False
        self._last_ping_ok = False
        self._last_ping_ts = 0.0

    def get_db(self) -> AsyncDatabase:
        if self.db is None or not self.connected:
            raise ServiceUnavailableError("MongoDB is not connected")
        return self.db

    def get_bucket(self) -> AsyncGridFSBucket:
        if self.fs_bucket is None or not self.connected:
            raise ServiceUnavailableError("GridFS bucket is not initialized (MongoDB unavailable)")
        return self.fs_bucket

    async def ping(self) -> bool:
        if self.db is None or not self.connected:
            return False
        try:
            res = await self.db.command("ping")
            ok = res.get("ok") == 1.0
        except (PyMongoError, OSError, TimeoutError):
            ok = False
        self._last_ping_ok = ok
        self._last_ping_ts = time.monotonic()
        return ok

    async def ping_cached(self, ttl_sec: float = 3.0) -> bool:
        if self.db is None or not self.connected:
            return False
        if (time.monotonic() - self._last_ping_ts) < ttl_sec:
            return self._last_ping_ok
        return await self.ping()

    async def ensure_collections_and_indexes(self) -> None:
        """Create all 27 collections with strict $jsonSchema validators and indexes."""
        if self.db is None:
            raise ServiceUnavailableError("MongoDB is not connected")
        db = self.db
        existing = set(await db.list_collection_names())

        for name, spec in ALL_COLLECTIONS.items():
            validator = spec["validator"]
            if name not in existing:
                try:
                    await db.create_collection(
                        name,
                        validator=validator,
                        validationLevel="strict",
                        validationAction="error",
                    )
                except CollectionInvalid:
                    pass
            else:
                await db.command(
                    {
                        "collMod": name,
                        "validator": validator,
                        "validationLevel": "strict",
                        "validationAction": "error",
                    }
                )

            indexes = spec.get("indexes", [])
            if indexes:
                await db[name].create_indexes(indexes)

    async def run_transaction(self, fn: Callable[[AsyncClientSession], Awaitable[T]]) -> T:
        """Execute a coroutine inside a MongoDB replica-set multi-document transaction."""
        if self.client is None or not self.connected:
            raise ServiceUnavailableError("MongoDB is not connected")
        async with await self.client.start_session() as session:
            return await session.with_transaction(fn)


mongo_manager = MongoManager()
