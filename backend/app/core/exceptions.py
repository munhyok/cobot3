from fastapi import HTTPException, status


class AppError(HTTPException):
    """Base application exception mapped to HTTP responses."""

    def __init__(self, status_code: int, error_code: str, detail: str) -> None:
        super().__init__(status_code=status_code, detail={"error_code": error_code, "message": detail})


class EventConflictError(AppError):
    """Raised when an event_id or (source_id, source_seq) collides with a different payload."""

    def __init__(self, detail: str = "Event ID or sequence collides with a different payload") -> None:
        super().__init__(status.HTTP_409_CONFLICT, "EVENT_ID_CONFLICT", detail)


class ReferenceNotFoundError(AppError):
    """Raised when a referenced document does not exist."""

    def __init__(self, detail: str) -> None:
        super().__init__(status.HTTP_404_NOT_FOUND, "REFERENCE_NOT_FOUND", detail)


class ValidationConflictError(AppError):
    """Raised when app-level invariants fail (capacity, state_version, bidirectional link)."""

    def __init__(self, detail: str) -> None:
        super().__init__(status.HTTP_422_UNPROCESSABLE_ENTITY, "DATA_VALIDATION_ERROR", detail)


class ServiceUnavailableError(AppError):
    """Raised when a required backing service (e.g. MongoDB) is currently unavailable."""

    def __init__(self, detail: str = "Backing service is currently unavailable") -> None:
        super().__init__(status.HTTP_503_SERVICE_UNAVAILABLE, "DATABASE_UNAVAILABLE", detail)
