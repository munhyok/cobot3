"""시간 제한과 재개를 지원하는 RSL-RL 학습 루프 유틸리티."""

from __future__ import annotations

import time
from pathlib import Path
from typing import Any


def train_with_time_limit(
    runner: Any,
    *,
    max_iterations: int,
    checkpoint_path: str | Path,
    time_limit_hours: float | None = None,
    resume: bool = False,
    init_at_random_ep_len: bool = True,
) -> int:
    """시간 만료 또는 학습 완료 시 저장한다. 재개 시 같은 checkpoint를 불러온다."""
    if max_iterations < 0:
        raise ValueError("max_iterations는 0 이상이어야 합니다")
    if time_limit_hours is not None and time_limit_hours <= 0:
        raise ValueError("time_limit_hours는 양수여야 합니다")

    checkpoint = Path(checkpoint_path)
    checkpoint.parent.mkdir(parents=True, exist_ok=True)
    if resume:
        if not checkpoint.is_file():
            raise FileNotFoundError(f"재개할 체크포인트가 없습니다: {checkpoint}")
        runner.load(str(checkpoint))

    started_at = time.monotonic()
    limit = None if time_limit_hours is None else float(time_limit_hours) * 3600.0
    completed = 0
    try:
        while completed < max_iterations:
            runner.learn(1, init_at_random_ep_len=(init_at_random_ep_len and completed == 0))
            completed += 1
            if limit is not None and time.monotonic() - started_at >= limit:
                break
    finally:
        runner.save(str(checkpoint))
    return completed
