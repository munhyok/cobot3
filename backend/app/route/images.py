from fastapi import APIRouter, File, Form, UploadFile
from fastapi.responses import Response

from app.model.enums import ImageKind
from app.schema.common import StatusResponse
from app.service.image_service import image_service

router = APIRouter(prefix="/images", tags=["Images (GridFS)"])


@router.post("", response_model=StatusResponse)
async def upload_image(
    file: UploadFile = File(...),
    kind: ImageKind = Form(...),
    session_id: str | None = Form(default=None),
    capture_id: str | None = Form(default=None),
    berry_id: str | None = Form(default=None),
    encoding: str | None = Form(default=None),
    width: int | None = Form(default=None),
    height: int | None = Form(default=None),
    stamp_ns: int | None = Form(default=None),
) -> StatusResponse:
    data = await file.read()
    res = await image_service.upload_image(
        filename=file.filename or "upload.bin",
        data=data,
        kind=kind.value,
        session_id=session_id,
        capture_id=capture_id,
        berry_id=berry_id,
        encoding=encoding,
        width=width,
        height=height,
        stamp_ns=stamp_ns,
    )
    return StatusResponse(message="uploaded", data=res)


@router.get("/{file_id}")
async def download_image(file_id: str) -> Response:
    data, meta = await image_service.download_image(file_id)
    return Response(
        content=data,
        media_type="application/octet-stream",
        headers={"Content-Disposition": f'attachment; filename="{meta["filename"]}"'},
    )
