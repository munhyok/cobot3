"""
2·3·5단계 주행·센서 예외 감시 및 안전 정지 상태 머신 모듈.

실행: pytest test/test_nav_exception_handler.py
"""

from dataclasses import dataclass
from typing import Dict, Optional

# ============================================================
# 1. 상수
# ============================================================
ERR_NONE = 0
ERR_NAV_BLOCKED = 301
ERR_TF_OR_SENSOR_TIMEOUT = 302
ERR_CAMERA_FRAME_DROP = 303  # E3 내부 코드
ERR_STOP_SLIP_EXCEEDED = 305  # E5 내부 코드

DEFAULT_SENSOR_TIMEOUT_SEC = 0.200  # s (200ms)
DEFAULT_CAMERA_TIMEOUT_SEC = 0.200  # s (200ms)
DEFAULT_MAX_SLIP_RETRIES = 2


# ============================================================
# 2. 데이터 모델
# ============================================================
@dataclass
class ExceptionStatus:
    """현재 예외 판정 결과와 안전 정지 요구 여부를 반환한다."""

    error_code: int
    error_name: str
    should_stop: bool
    detail: str


# ============================================================
# 3. NavExceptionHandler 클래스
# ============================================================
class NavExceptionHandler:
    """200ms TF/센서 타임아웃(302), Nav2 차단(301), 카메라 드롭(E3), 슬립(E5)을 감시한다."""

    def __init__(
        self,
        sensor_timeout_sec: float = DEFAULT_SENSOR_TIMEOUT_SEC,
        camera_timeout_sec: float = DEFAULT_CAMERA_TIMEOUT_SEC,
        max_slip_retries: int = DEFAULT_MAX_SLIP_RETRIES,
    ) -> None:
        if sensor_timeout_sec <= 0.0 or camera_timeout_sec <= 0.0:
            raise ValueError('타임아웃 임계값은 0보다 커야 합니다.')
        self.sensor_timeout_sec = sensor_timeout_sec
        self.camera_timeout_sec = camera_timeout_sec
        self.max_slip_retries = max_slip_retries

        self._last_seen_sec: Dict[str, Optional[float]] = {
            'tf': None,
            'odom': None,
            'scan': None,
            'camera': None,
        }
        self._camera_drop_count = 0
        self._slip_retry_count = 0
        self._nav_blocked = False

    def mark_received(self, source: str, now_sec: float) -> None:
        """센서 또는 TF 수신 시각(s)을 갱신한다."""
        if source not in self._last_seen_sec:
            raise ValueError(f'알 수 없는 감시 대상입니다: {source}')
        self._last_seen_sec[source] = float(now_sec)

    def mark_nav_blocked(self) -> None:
        """Nav2 경로 차단 및 Recovery 실패(301)를 기록한다."""
        self._nav_blocked = True

    def clear_nav_blocked(self) -> None:
        """경로 차단 상태를 초기화한다."""
        self._nav_blocked = False

    def record_slip_retry(self) -> bool:
        """슬립 보정 재시도를 누적하고, 허용 횟수 이내이면 True를 반환한다."""
        self._slip_retry_count += 1
        return self._slip_retry_count <= self.max_slip_retries

    def reset_slip_retries(self) -> None:
        """정지 완료 또는 스킵 후 슬립 재시도 카운터를 초기화한다."""
        self._slip_retry_count = 0

    @property
    def camera_drop_count(self) -> int:
        """누적 RGB-D 프레임 드롭 횟수를 반환한다."""
        return self._camera_drop_count

    def check_health(
        self,
        now_sec: float,
        in_active_zone: bool = False,
    ) -> ExceptionStatus:
        """현재 시각(s) 기준으로 301/302/E3 예외 여부를 점검한다."""
        if self._nav_blocked:
            return ExceptionStatus(
                error_code=ERR_NAV_BLOCKED,
                error_name='ERR_NAV_BLOCKED',
                should_stop=True,
                detail='Nav2 경로 차단 및 Recovery 실패',
            )

        for source in ('tf', 'odom', 'scan'):
            last = self._last_seen_sec[source]
            if last is not None and (now_sec - last) > self.sensor_timeout_sec:
                elapsed_ms = (now_sec - last) * 1000.0
                return ExceptionStatus(
                    error_code=ERR_TF_OR_SENSOR_TIMEOUT,
                    error_name='ERR_TF_OR_SENSOR_TIMEOUT',
                    should_stop=True,
                    detail=f'{source} 타임아웃({elapsed_ms:.1f}ms > 200ms)',
                )

        if in_active_zone:
            cam_last = self._last_seen_sec['camera']
            if cam_last is not None and (now_sec - cam_last) > self.camera_timeout_sec:
                self._camera_drop_count += 1
                elapsed_ms = (now_sec - cam_last) * 1000.0
                return ExceptionStatus(
                    error_code=ERR_CAMERA_FRAME_DROP,
                    error_name='ERR_CAMERA_FRAME_DROP',
                    should_stop=False,
                    detail=f'RGB-D 프레임 드롭({elapsed_ms:.1f}ms > 200ms)',
                )

        return ExceptionStatus(
            error_code=ERR_NONE,
            error_name='OK',
            should_stop=False,
            detail='정상',
        )
