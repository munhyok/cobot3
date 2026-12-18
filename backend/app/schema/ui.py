from pydantic import BaseModel, Field


class SessionMemoUpdate(BaseModel):
    memo: str = Field(..., max_length=200)  # frontend/session_page.js 의 MEMO_LENGTH 와 같게 둔다
