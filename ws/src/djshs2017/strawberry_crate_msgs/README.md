# strawberry_crate_msgs

`strawberry_crate`가 쓰는 메시지·서비스 정의. **임시 패키지**이고, 팀 합의가 끝나면 `strawberry_msgs`로 옮긴다.

```bash
cd ~/cobot3/ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select strawberry_crate_msgs
```

## 파일별 설명

| 파일 | 내용 | 쓰는 곳 |
|---|---|---|
| `msg/CrateHeightMap.msg` | 상자 높이맵 한 번의 측정 결과: 구역 중심, 구역별 높이·커버리지·상태, 딸기 인스턴스 수, 유효 여부, 오류 코드 | `crate_height_mapper`가 발행, `zone_manager`가 구독 |
| `msg/CrateStatus.msg` | 상자 상태: `EMPTY`/`ACTIVE`/`FULL`, 적재·예약·격리 개수, 지금 고를 수 있는 구역 수 | `zone_manager`가 `/<r>/crate_status`로 발행 |
| `msg/ResourceGrant.msg` | 예약 권한: 토큰, 소유자, 자원 id(예: `robot_a/crate-001/zone/7`), 남은 시간 | `ReserveSlot.srv` 응답 |
| `srv/MeasureCrate.srv` | 높이맵 측정 요청. `reason` = `BASELINE`(T0, 빈 상자) / `PRE_SELECT`(T1) / `POST_PLACE`(T2, 적재 확인). 응답에 높이맵과 적재 판정(`OCCUPIED`, `ROLLED`, `NOT_FOUND` 등) | `/<r>/measure_crate` (`crate_height_mapper`) |
| `srv/ReserveSlot.srv` | 구역 예약·갱신·확정·해제 (`RESERVE`/`RENEW`/`COMMIT`/`RELEASE`). v3 형식 그대로, `slot_index` = 구역 번호 | `/farm/reserve_slot` (`zone_manager`) |
| `CMakeLists.txt`, `package.xml` | 인터페이스 생성 설정 (`rosidl`), 의존: `std_msgs`, `geometry_msgs` | |

각 필드의 뜻은 `.msg`·`.srv` 파일의 주석에 있다.

## 알아둘 것

- `CrateHeightMap.msg`에는 2026-12-12 변경(손목 카메라·채움 비율 방식)으로 없어진 값(`zone_collision_height_m`, `zone_release_height_m`)이 아직 남아 있다. `strawberry_crate/README.md`의 "아직 맞추지 않은 것" 참고.
- `ReserveSlot.srv`의 `motion_lock_token`은 `SetMotionLock`이 정의되기 전까지 확인하지 않는다.
