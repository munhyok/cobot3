from typing import Any
from bson import ObjectId

from app.core.database import mongo_manager


class ImageRepository:
    async def upload(self, filename: str, data: bytes, metadata: dict[str, Any]) -> str:
        bucket = mongo_manager.get_bucket()
        file_id = await bucket.upload_from_stream(filename, data, metadata=metadata)
        return str(file_id)

    async def download(self, file_id: str) -> tuple[bytes, dict[str, Any]]:
        bucket = mongo_manager.get_bucket()
        oid = ObjectId(file_id)
        grid_out = await bucket.open_download_stream(oid)
        data = await grid_out.read()
        meta = {
            "filename": grid_out.filename,
            "metadata": grid_out.metadata or {},
        }
        return data, meta


image_repo = ImageRepository()
