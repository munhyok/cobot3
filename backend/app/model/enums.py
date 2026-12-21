from enum import StrEnum


class RobotState(StrEnum):
    READY = "READY"
    FOLLOW = "FOLLOW"
    LOADING = "LOADING"
    FULL = "FULL"
    GO_STATION = "GO_STATION"
    WAIT_STATION = "WAIT_STATION"
    DOCK = "DOCK"
    TRANSFER = "TRANSFER"
    UNDOCK = "UNDOCK"
    RETURN = "RETURN"
    ERROR = "ERROR"


class FormationPosition(StrEnum):
    FRONT = "FRONT"
    REAR = "REAR"


class CrateStatus(StrEnum):
    EMPTY = "EMPTY"
    ACTIVE = "ACTIVE"
    FULL = "FULL"
    AT_STATION = "AT_STATION"
    QUARANTINED = "QUARANTINED"


class SlotState(StrEnum):
    FREE = "FREE"
    OCCUPIED = "OCCUPIED"
    QUARANTINED = "QUARANTINED"
    NOT_RESERVED = "NOT_RESERVED"


class WorkType(StrEnum):
    PLACE = "PLACE"
    EXCHANGE = "EXCHANGE"


class WorkStatus(StrEnum):
    PENDING = "PENDING"
    IN_PROGRESS = "IN_PROGRESS"
    WAITING = "WAITING"
    RETRYING = "RETRYING"
    SUCCESS = "SUCCESS"
    FAILED = "FAILED"
    CANCELLED = "CANCELLED"


class QualityStatus(StrEnum):
    OK = "OK"
    DAMAGED = "DAMAGED"
    UNKNOWN = "UNKNOWN"


class DamageType(StrEnum):
    BRUISE = "BRUISE"
    CRUSH = "CRUSH"
    CUT_MARK = "CUT_MARK"
    DROP = "DROP"
    NONE = "NONE"
    UNKNOWN = "UNKNOWN"


class DamageSource(StrEnum):
    GRIP = "GRIP"
    CUT = "CUT"
    PLACE = "PLACE"
    UNKNOWN = "UNKNOWN"


class DamageLabelBy(StrEnum):
    SENSOR = "SENSOR"
    VISION = "VISION"
    HUMAN = "HUMAN"


class Severity(StrEnum):
    INFO = "INFO"
    WARN = "WARN"
    ERROR = "ERROR"
    FATAL = "FATAL"


class ImageKind(StrEnum):
    RGB = "RGB"
    DEPTH = "DEPTH"
    MASK = "MASK"
    POST_PLACE = "POST_PLACE"
    TRAIN = "TRAIN"
    CALIB = "CALIB"
    MODEL = "MODEL"


class ModelTarget(StrEnum):
    FAR = "FAR"
    DETAIL = "DETAIL"
    STEM = "STEM"
