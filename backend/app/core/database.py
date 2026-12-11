from collections.abc import Awaitable, Callable
from typing import TypeVar

from gridfs.asynchronous import AsyncGridFSBucket
from pymongo import AsyncMongoClient
from pymongo.asynchronous.client_session import AsyncClientSession
from pymongo.asynchronous.database import AsyncDatabase
from pymongo.errors import CollectionInvalid

from app.core.config import settings
from app.model import ALL_COLLECTIONS

T = TypeVar("T")


class MongoManager:
    """Manages PyMongo AsyncMongoClient, database, GridFS bucket, and transactions."""

    def __init__(self) -> None:
        self.client: AsyncMongoClient | None = None
        self.db: AsyncDatabase | None = None
        self.fs_bucket: AsyncGridFSBucket | None = None

    async def connect(self) -> None:
        self.client = AsyncMongoClient(settings.MONGO_URI)
        self.db = self.client[settings.MONGO_DB_NAME]
        self.fs_bucket = AsyncGridFSBucket(self.db, bucket_name=settings.GRIDFS_BUCKET_NAME)

        if settings.INIT_COLLECTIONS_ON_STARTUP:
            await self.ensure_collections_and_indexes()

    async def close(self) -> None:
        if self.client is not None:
            await self.client.close()
            self.client = None
            self.db = None
            self.fs_bucket = None

    def get_db(self) -> AsyncDatabase:
        if self.db is None:
            raise RuntimeError("MongoDB is not connected")
        return self.db

    def get_bucket(self) -> AsyncGridFSBucket:
        if self.fs_bucket is None:
            raise RuntimeError("GridFS bucket is not initialized")
        return self.fs_bucket

    async def ensure_collections_and_indexes(self) -> None:
        """Create all 27 collections with strict $jsonSchema validators and indexes."""
        db = self.get_db()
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
        if self.client is None:
            raise RuntimeError("MongoDB is not connected")
        async with await self.client.start_session() as session:
            return await session.with_transaction(fn)


mongo_manager = MongoManager()
