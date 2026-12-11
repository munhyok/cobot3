from pydantic import BaseModel


class DamageRateItem(BaseModel):
    session_id: str | None = None
    damage_source: str | None = None
    loaded: int
    damaged: int
    unknown: int
    damage_rate: float
