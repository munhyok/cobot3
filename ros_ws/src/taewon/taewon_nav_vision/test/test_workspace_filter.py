"""WorkspaceFilter 단위 테스트: M0609 실효 범위, 완숙 판별, K-of-N 필터 검증."""

from pathlib import Path

from taewon_nav_vision.workspace_filter import (
    DetectionCandidate,
    WorkspaceFilter,
)

WORKSPACE_YAML = Path(__file__).resolve().parents[1] / 'config' / 'robot_workspace.yaml'


def test_workspace_bounds_and_side_filter() -> None:
    """충돌 반경, 최대 안전 반경, 높이, 좌측 베드 방향 필터가 동작하는지 확인한다."""
    wf = WorkspaceFilter(WORKSPACE_YAML)

    # 좌측 베드 유효 거리(y=0.55m, x=0.0m, z=0.20m) -> 통과
    assert wf.is_in_workspace(0.0, 0.55, 0.20) is True
    # 너무 가까움(0.20m < r_min 0.35m) -> 충돌 방지 차단
    assert wf.is_in_workspace(0.0, 0.20, 0.20) is False
    # 너무 멂(0.85m > r_safe_max 0.72m) -> 기체 안정성 차단
    assert wf.is_in_workspace(0.0, 0.85, 0.20) is False
    # 반대편(우측 베드 y=-0.55m) -> 오탐 차단
    assert wf.is_in_workspace(0.0, -0.55, 0.20) is False
    # 높이 범위 이탈(z=0.90m > 0.50m, z=0.00m < 0.05m) -> 차단
    assert wf.is_in_workspace(0.0, 0.55, 0.90) is False
    assert wf.is_in_workspace(0.0, 0.55, 0.00) is False


def test_unripe_and_low_conf_skipped() -> None:
    """미완숙 딸기와 저신뢰도 후보는 정지 없이 스킵되는지 확인한다."""
    wf = WorkspaceFilter(WORKSPACE_YAML)
    unripe = DetectionCandidate(confidence=0.95, is_ripe=False, x_m=0.0, y_m=0.55, z_m=0.20)
    low_conf = DetectionCandidate(confidence=0.50, is_ripe=True, x_m=0.0, y_m=0.55, z_m=0.20)

    res = wf.evaluate_frame([unripe, low_conf])
    assert res.valid_candidates == []
    assert res.confirmed is False


def test_k_of_n_confirmation_and_reset() -> None:
    """최근 5프레임 중 3프레임 이상 유효 감지 시 확정되고 reset 시 초기화된다."""
    wf = WorkspaceFilter(WORKSPACE_YAML)
    good = DetectionCandidate(confidence=0.88, is_ripe=True, x_m=0.0, y_m=0.55, z_m=0.20)

    assert wf.evaluate_frame([good]).confirmed is False  # 1/1
    assert wf.evaluate_frame([]).confirmed is False      # 1/2 (노이즈 드롭)
    assert wf.evaluate_frame([good]).confirmed is False  # 2/3
    res = wf.evaluate_frame([good])                      # 3/4 -> 확정!
    assert res.confirmed is True
    assert res.window_hits == 3

    wf.reset_window()
    assert wf.evaluate_frame([good]).confirmed is False  # 초기화 후 다시 1/1
