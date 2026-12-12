"""이송 오류 코드 (v3 4.4, strawberry_crate.core.error_codes와 같은 이름을 쓴다)."""

ARM_IK_FAILED = "ARM_IK_FAILED"  # 예약한 구역에 팔이 닿지 않음 (다시 예약해도 실패)
PATH_BLOCKED = "PATH_BLOCKED"  # 경로가 상자·장애물과 부딪힘
TF_INVALID = "TF_INVALID"  # 상자 자세를 믿을 수 없음
MOTION_FAILED = "MOTION_FAILED"  # 실행기가 동작 실패를 알림
RESERVE_FAILED = "RESERVE_FAILED"  # 구역 예약 실패 (상자 가득 참 등은 예약 쪽 코드를 그대로 넘김)
PLACEMENT_UNCERTAIN = "PLACEMENT_UNCERTAIN"  # 놓은 뒤 확인(T2)을 못 함
