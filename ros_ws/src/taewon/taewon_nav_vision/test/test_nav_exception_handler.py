"""NavExceptionHandler 단위 테스트: 200ms 타임아웃(302), 차단(301), 카메라 드롭(E3), 슬립(E5) 검증."""

from taewon_nav_vision.nav_exception_handler import (
    ERR_CAMERA_FRAME_DROP,
    ERR_NAV_BLOCKED,
    ERR_NONE,
    ERR_TF_OR_SENSOR_TIMEOUT,
    NavExceptionHandler,
)


def test_sensor_timeout_302_triggers_stop() -> None:
    """TF/odom/scan이 200ms를 초과해 미수신되면 302 안전 정지를 반환한다."""
    handler = NavExceptionHandler()
    handler.mark_received('tf', 1.000)
    handler.mark_received('odom', 1.000)
    handler.mark_received('scan', 1.000)

    ok = handler.check_health(1.150)
    assert ok.error_code == ERR_NONE
    assert ok.should_stop is False

    timeout = handler.check_health(1.250)
    assert timeout.error_code == ERR_TF_OR_SENSOR_TIMEOUT
    assert timeout.should_stop is True


def test_nav_blocked_301_triggers_stop() -> None:
    """Nav2 경로 차단 시 301 안전 정지를 반환하고 해제 시 정상으로 복귀한다."""
    handler = NavExceptionHandler()
    handler.mark_nav_blocked()
    status = handler.check_health(2.0)
    assert status.error_code == ERR_NAV_BLOCKED
    assert status.should_stop is True

    handler.clear_nav_blocked()
    assert handler.check_health(2.1).error_code == ERR_NONE


def test_camera_drop_e3_and_slip_retry_e5() -> None:
    """활성 구역 내 카메라 200ms 드롭은 E3를 기록하고, 슬립은 최대 2회까지 허용한다."""
    handler = NavExceptionHandler()
    handler.mark_received('camera', 5.000)

    # 구역 밖에서는 카메라 드롭 미판정
    assert handler.check_health(5.300, in_active_zone=False).error_code == ERR_NONE

    # 활성 구역 안에서는 E3 드롭 기록 (주행 정지는 아님)
    drop = handler.check_health(5.300, in_active_zone=True)
    assert drop.error_code == ERR_CAMERA_FRAME_DROP
    assert drop.should_stop is False
    assert handler.camera_drop_count == 1

    # E5 슬립 보정 최대 2회
    assert handler.record_slip_retry() is True
    assert handler.record_slip_retry() is True
    assert handler.record_slip_retry() is False
    handler.reset_slip_retries()
    assert handler.record_slip_retry() is True
