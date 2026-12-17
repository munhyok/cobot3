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
    """학습을 반복하고 제한 시간 또는 종료 시 체크포인트를 저장한다.

    `runner`는 RSL-RL OnPolicyRunner처럼 `learn(n, ...)`, `save(path)`,
    `load(path)` 메서드를 제공해야 한다. 시간은 학습 시작 시점부터 계산하며,
    시간 제한은 현재 rollout/update 1회가 끝난 뒤 적용된다.

    Returns:
        이번 호출에서 완료한 learning iteration 수.
    """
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
    time_limit_seconds = (
        None if time_limit_hours is None else time_limit_hours * 60 * 60
    )
    completed = 0
    try:
        while completed < max_iterations:
            runner.learn(1, init_at_random_ep_len=init_at_random_ep_len)
            completed += 1
            if time_limit_seconds is not None:
                if time.monotonic() - started_at >= time_limit_seconds:
                    break
    finally:
        # 시간 만료뿐 아니라 Ctrl+C 등으로 루프를 벗어날 때도 현재 상태 보존.
        runner.save(str(checkpoint))

    return completed
