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
| `msg/PlaceResult.msg` | 딸기 1개의 최종 적재 결과 (통합 명세 5.2 ⑦ + `blind`, `holding_berry`). `EventMeta` 대신 `header` + `task_id` | `place_controller`가 액션 결과와 `/harvest/place_result`로 냄 |
| `action/PlaceBerry.action` | 자른 딸기 1개를 놓으라는 명령. Goal에 구역 정보가 없다 (노드가 잰 뒤 직접 예약) | `/harvest/place_berry` (`strawberry_place` `place_controller`) |
| `action/ExchangeCrate.action` | 상자 교환 임무 (통로 → 교환대 → 교환 → 복귀). 통합 명세와 같은 필드 | `/<r>/exchange_crate` |
| `msg/ExchangeResult.msg` | 교환 결과. 통합 명세 필드 + `session_id`, `mission_id`. `EventMeta` 대신 `header`. `crates_after` 는 아직 비어 있다 | `/farm/exchange_result` |
| `msg/DockingStatus.msg` | 도킹 오차 x · y · yaw, `docked`. `rear_clear`, `estop_active` 는 입력이 없어 고정값 | `/<r>/docking_status` |
| `msg/RobotStatus.msg` | 적재 로봇 상태 · 자세 · 정지 여부. `motion_locked` 는 아직 항상 false | `/<r>/status` |
| `CMakeLists.txt`, `package.xml` | 인터페이스 생성 설정 (`rosidl`), 의존: `std_msgs`, `geometry_msgs`, `action_msgs` | |

각 필드의 뜻은 `.msg`·`.srv` 파일의 주석에 있다.

## 알아둘 것

- 2026-12-14에 손목 카메라·채움 비율 방식(12-12 변경)에 맞췄다. 형식은 `docs/interface_loading_exchange.md` 3장과 같다.
  - `CrateHeightMap.msg`: `zone_collision_height_m`, `zone_release_height_m`, `reused` 삭제, `zone_mean_height_m` 추가.
  - `MeasureCrate.srv` 응답: `depth_zone_index`, `instance_zone_index`, `stacked` 삭제, `rise_volume_m3` 추가.
  - `ReserveSlot.srv`: 요청 `allow_blind`, 응답 `blind` 추가. `slot_pose` 높이 = 놓을 때 파지 위치 높이. RELEASE에서 `final_slot_state = UNREACHABLE`이면 그 구역을 닿지 않는 곳으로 표시.
  - `CrateHeightMap.msg`에 `placement_result`, `detected_zone_index` 추가 (직전에 놓은 딸기 확인 결과 → 장부 노드가 `NOT_FOUND`면 적재 수를 줄임).
  - 문서의 `CrateHeightMap.arm_in_view`는 아직 넣지 않았다 (자기 가림 마스크를 만들 때 함께 넣는다).
- `ReserveSlot.srv`의 `motion_lock_token`은 `SetMotionLock`이 정의되기 전까지 확인하지 않는다.
