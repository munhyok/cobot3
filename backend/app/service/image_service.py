import hashlib
from typing import Any

from app.repository.image_repo import image_repo


class ImageService:
    async def upload_image(
        self,
        filename: str,
        data: bytes,
        kind: str,
        session_id: str | None = None,
        capture_id: str | None = None,
        berry_id: str | None = None,
        encoding: str | None = None,
        width: int | None = None,
        height: int | None = None,
        stamp_ns: int | None = None,
    ) -> dict[str, Any]:
        sha256 = hashlib.sha256(data).hexdigest()
        metadata = {
            "session_id": session_id,
            "capture_id": capture_id,
            "berry_id": berry_id,
            "kind": kind,
            "sha256": sha256,
            "encoding": encoding,
            "width": width,
            "height": height,
            "stamp_ns": stamp_ns,
        }
        file_id = await image_repo.upload(filename, data, metadata)
        return {"file_id": file_id, "sha256": sha256}

    async def download_image(self, file_id: str) -> tuple[bytes, dict[str, Any]]:
        return await image_repo.download(file_id)


image_service = ImageService()
