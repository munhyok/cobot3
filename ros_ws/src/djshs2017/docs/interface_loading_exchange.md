# 적재 · 운반 · 상자 교환 인터페이스 (11~12단계)

- 작성 기준일: 2026-12-14
- 담당: djshs2017 (민관)
- 범위: 자른 딸기를 상자에 놓기(11단계), 적재 로봇의 운반 주행 · 도킹 · 상자 교환(12단계)
- 양식: Notion "인터페이스 양식 조사"의 표 두 개 (인터페이스, 액션에 대한 상태 코드)
- 기준 문서: [`docs/flowchart/strawberry_robot_flowchart_main_1.md`](../../../../docs/flowchart/strawberry_robot_flowchart_main_1.md) 5장 (아래에서 "통합 명세"). 이름과 형식은 통합 명세를 따르고, 설계가 달라진 곳만 고쳤다 (4장).
- 제외: 알고리즘 설명, 파라미터 값 (각 패키지 README 참고)

`<r>`은 `robot_a` 또는 `robot_b`. 단위는 m, rad, s, 자세는 quaternion.

## 표기 기준

| 표기 | 의미 |
|---|---|
| 노드 있음 | ROS 2 노드가 있고, Isaac 없이 가짜 카메라로 도는 시험(`strawberry_crate/test/ros_smoke_*.py`)을 통과한다 (2026-12-14에 12-12 변경 반영). 메시지는 아직 임시 패키지 `strawberry_crate_msgs`에 있다 |
| 판단 코드만 | ROS 없이 도는 판단 코드와 단독 테스트는 있다. 노드와 메시지 연결은 없다 |
| Isaac 안에서만 | Isaac Sim 스크립트 한 프로세스 안에서 함수 호출로 이어져 있다. ROS 채널은 없다 |
| 없음 | 코드가 없다 |

---

# 1. 적재 (11단계)

## 1.1 인터페이스

| 구분 | 채널명 | 통신 방식 | 메시지 / 인터페이스 타입 | 방향 (송신 → 수신) | 역할 및 비고 | 구현 |
|---|---|---|---|---|---|---|
| 적재 명령 | `/harvest/place_berry` | Action | `strawberry_msgs/action/PlaceBerry` | `fleet_manager` → `place_controller` | 자른 딸기 1개를 상자에 놓는다. 구역은 `place_controller`가 상자를 잰 뒤 직접 고른다 | 노드 있음 (`strawberry_place` `place_controller`. 팔 실행은 가짜 실행기) |
| 상자 측정 | `/<r>/measure_crate` | Service | `strawberry_msgs/srv/MeasureCrate` | `place_controller` → `crate_height_mapper` | 손목 카메라로 상자 높이맵을 잰다. 직전에 놓은 딸기가 들어갔는지도 이때 확인한다 | 노드 있음 |
| 구역 예약 | `/farm/reserve_slot` | Service | `strawberry_msgs/srv/ReserveSlot` | `place_controller` → `zone_manager` | 예약 · 갱신 · 확정 · 해제. `slot_index` = 구역 번호 | 노드 있음 |
| 높이맵 | `/<r>/crate_height_map` | Topic | `strawberry_msgs/msg/CrateHeightMap` | `crate_height_mapper` → `zone_manager` | 구역별 최고 높이 · 평균 높이 · 유효 여부 | 노드 있음 |
| 상자 상태 | `/<r>/crate_status` | Topic | `strawberry_msgs/msg/CrateStatus` | `zone_manager` → `fleet_manager`, `db_node` | `EMPTY` / `ACTIVE` / `FULL`, 적재 수, 지금 고를 수 있는 구역 수 | 노드 있음 |
| 팔 기준 상자 위치 | `/<r>/crate_pose_in_arm` | Topic | `geometry_msgs/msg/PoseStamped` | `crate_pose_provider` → `place_controller` | `frame_id` = `m0609_base`. 위치를 믿을 수 없으면 발행하지 않는다 | 노드 있음 |
| 상자·카메라 자세 | TF `m0609_base` → `<r>/crate_seat`, `<r>/crate_seat` ← `camera_color_optical_frame` | TF | `tf2_msgs/msg/TFMessage` | `crate_pose_provider`, 팔 `robot_state_publisher` → `crate_height_mapper` | 측정 노드가 프레임마다 그 시각의 카메라 자세를 읽는다. 못 읽으면 `CAMERA_INVALID`, 자세가 0.3 s 동안 2 mm · 0.5° 안에 머물지 않으면 `ARM_CLEARANCE_FAILED` | 노드 있음 |
| 적재 결과 | `/harvest/place_result` | Topic | `strawberry_msgs/msg/PlaceResult` | `place_controller` → `fleet_manager`, `ros_main_node`, `db_node` | Action Result와 같은 내용 | 노드 있음 |
| 손목 카메라 | `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw`, `/camera/color/camera_info` | Topic | `sensor_msgs/msg/Image`, `sensor_msgs/msg/CameraInfo` | Isaac Sim → `crate_height_mapper` | 7단계(호태식)와 같은 카메라. 토픽 이름은 통합 명세 5.1의 실기 이름 | 노드 있음 (파라미터 `camera_ns`, 기본 `/camera`. 가짜 카메라로 시험할 때만 `crate_cam`) |
| 팔 실행 | 미정 (5장 2번) | Action | `control_msgs/action/FollowJointTrajectory` 예정 | `place_controller` → `robot_control_adapter` | 관절 경로 실행, 그리퍼 부분 개방 | 판단 코드만 (`ArmExecutor` 자리) |

## 1.2 액션에 대한 상태 코드 (`PlaceBerry`)

| 상태 / 에러 코드 | 발생 조건 | 후속 동작 |
|---|---|---|
| `PLACED` | 구역에 놓고 팔이 올라왔다 | 장부에 반영한다. 실제로 들어갔는지는 다음 딸기의 측정에서 확인한다 |
| `CRATE_FULL` | 고를 수 있는 구역이 없거나, 어느 구역이든 림을 넘었다 | 딸기를 쥔 채 멈춘다. 상자 교환을 요청한다 |
| `TF_INVALID` | 상자 위치가 무효이거나, 놓기 직전에 다시 보니 달라졌다 | 딸기를 쥔 채 멈추고 예약을 푼다 |
| `HEIGHTMAP_UNCERTAIN` | 측정이 정해진 시간 안에 안정되지 않았다 | 다시 잰다. 계속 실패하면 측정 없이 놓는다 (`blind`) |
| `HEIGHTMAP_STALE` | 예약할 때 높이맵이 직전 적재보다 오래됐다 | 다시 재고 예약한다 |
| `ARM_IK_FAILED` | 예약한 구역에 팔이 닿지 않는다 | 예약을 풀고(닿지 않음 표시) 다른 구역을 예약한다 |
| `PATH_BLOCKED` | 놓기 경로가 상자 벽 · 더미와 부딪힌다 | 위와 같다 |
| `MOTION_FAILED` | 실행기가 동작 실패를 알렸다 | 벌리기 전이면 쥔 채 멈춘다. 벌린 뒤면 `PLACEMENT_UNCERTAIN` |
| `PLACEMENT_UNCERTAIN` | 그리퍼를 벌린 뒤 실패해 결과를 모른다 | 다시 놓지 않는다. 다음 측정에서 확인한다 |
| `BERRY_DROPPED` | 측정에서 직전 딸기가 상자 안에 없다 | 그 구역을 비운 것으로 되돌리고 손실을 기록한다 |
| `RESERVATION_EXPIRED`, `TOKEN_INVALID` | 예약 기한이 지났거나 토큰이 맞지 않다 | 다시 예약한다 |

규칙: 그리퍼를 벌리기 전의 실패는 딸기를 쥔 채 멈추고(`holding_berry = true`) 위쪽 제어가 다시 시도할 수 있다. 벌린 뒤에는 다시 놓지 않는다. 같은 `task_id`로 다시 부르면 앞 결과를 그대로 돌려준다.

---

# 2. 운반 · 도킹 · 상자 교환 (12단계)

## 2.1 인터페이스

| 구분 | 채널명 | 통신 방식 | 메시지 / 인터페이스 타입 | 방향 (송신 → 수신) | 역할 및 비고 | 구현 |
|---|---|---|---|---|---|---|
| 교환 명령 | `/<r>/exchange_crate` | Action | `strawberry_msgs/action/ExchangeCrate` | `fleet_manager` → `transport_controller` | 통로 → 교환대 → 상자 교환 → 복귀 전체 | 노드 있음 (`strawberry_transport` `transport_controller`. 타입은 임시 `strawberry_crate_msgs`. 상자 교환 단계는 가짜) |
| 구간 예약 | `/farm/reserve_path` | Service | `strawberry_msgs/srv/ReservePath` | `transport_controller` → `traffic_manager` | `segment_ids` = 도로 지도의 구간 · 교차점 id. 한 번에 전부 얻거나 하나도 얻지 못한다 | 판단 코드만 (`strawberry_transport` `TrafficManager`) |
| 속도 명령 | `/<r>/cmd_vel` | Topic | `geometry_msgs/msg/Twist` | `transport_controller`, `docking_controller` → Isaac Sim | 도로 따라가기와 도킹 접근. 적재 로봇은 Nav2를 쓰지 않는다 | 노드 있음 (`transport_controller` 가 발행. 도킹 접근도 같은 노드). Isaac 쪽 수신 연결은 없음 |
| 위치 · 속도 | `/<r>/odom`, `/tf` | Topic | `nav_msgs/msg/Odometry`, `tf2_msgs/msg/TFMessage` | Isaac Sim → `transport_controller`, `docking_controller` | `map` → `<r>/base_link` | 노드 있음 (`/<r>/odom` 만 구독, 자세가 `map` 기준이라고 본다). Isaac 쪽 발행 연결은 없음 |
| 로봇 상태 | `/<r>/status` | Topic | `strawberry_msgs/msg/RobotStatus` | `transport_controller` → `fleet_manager`, 다른 로봇의 `transport_controller`, `crate_height_mapper`, `db_node` | 상태, 자세, 정지 여부, 주행 잠금. 다른 로봇의 좌표도 이 토픽으로 받는다 | 노드 있음 (`transport_controller`, 임시 타입. `motion_locked` 는 항상 false). 다른 로봇 좌표는 아직 `/<r>/odom` 으로 받는다 |
| 수확 로봇 위치 | `/harvest/odom` | Topic | `nav_msgs/msg/Odometry` | 수확 로봇 → `transport_controller` | 길을 막고 있는지 보는 데만 쓴다 | 노드 있음 (`transport_controller` 가 구독. 길 막힘과 돌아올 자리에 쓴다) |
| 도킹 상태 | `/<r>/docking_status` | Topic | `strawberry_msgs/msg/DockingStatus` | `docking_controller` → `transport_controller`, `conveyor_controller` | 도킹 오차 x · y · yaw, `docked` | 노드 있음 (`transport_controller` 가 발행, 임시 타입. 판단 코드는 `strawberry_transport` `core/docking.py` 로 옮김) |
| 상자 인계 | `/<r>/control_conveyor` | Action | `strawberry_msgs/action/ControlConveyor` | `transport_controller` → `conveyor_controller` | `UNLOAD_FULL` → `LOAD_EMPTY` 순서로 요청한다 | 판단 코드만 (`world/y_station` `ExchangeController`) |
| 인계 센서 | `/<r>/conveyor_status` | Topic | `strawberry_msgs/msg/ConveyorStatus` | `conveyor_controller` → `transport_controller`, `crate_height_mapper` | `transfer_phase`, 잠금, 감지한 상자 id | 판단 코드만 (필드가 이미 같다) |
| 교환 결과 | `/farm/exchange_result` | Topic | `strawberry_msgs/msg/ExchangeResult` | `transport_controller` → `fleet_manager`, `db_node` | Action Result와 같은 내용 | 노드 있음 (`transport_controller`, 임시 타입. `crates_after` 는 비어 있다) |
| 주행 잠금 | `/<r>/set_motion_lock` | Service | `strawberry_msgs/srv/SetMotionLock` | `fleet_manager` → `transport_controller` | 적재 중 로봇이 움직이지 않게 한다 | 없음 |
| 교환대 예약 | `/station/reserve` | Service | `strawberry_msgs/srv/ReserveStation` | `transport_controller` → `station_manager` | 교환대와 빈 상자 1개를 함께 확보한다 | 없음 |
| 빈 상자 재고 | `/station/get_inventory` | Service | `strawberry_msgs/srv/GetInventory` | `transport_controller` → `station_manager` | 출발 전에 빈 상자가 있는지 본다 | 없음 (재고는 `ExchangeController` 안에만 있다) |

## 2.2 액션에 대한 상태 코드 (`ExchangeCrate`, `ControlConveyor`)

| 상태 / 에러 코드 | 발생 조건 | 후속 동작 |
|---|---|---|
| `PLANNING` | 지금 좌표에서 목표 교차점까지 경로를 짜는 중 | 길이 나오면 다음 직선을 예약한다 |
| `WAITING` | 길이 없거나, 멀리 도는 길뿐이거나, 다음 직선을 예약하지 못했다 | 서서 1 s마다 다시 계획한다 |
| `TURNING` / `DRIVING` | 교차점에서 제자리 회전 / 직선 주행 | 앞에 다른 로봇이 들어오면 세운다 |
| `ARRIVED` | 목표 교차점에 목표 방향으로 섰다 | 교환대 접근점이면 도킹으로 넘어간다 |
| `PATH_BLOCKED` | 길이 없는 채로 60 s가 지났다 | 정지, 실패 보고 |
| `TRAFFIC_CONFLICT` | 구간을 예약하지 못한 채로 60 s가 지났다 | 정지, 실패 보고 |
| `PATH_DEVIATION` | 중심선에서 0.08 m 넘게 벗어났다 | 즉시 정지, 실패 보고 |
| `OFF_ROAD` | 출발 좌표가 도로 위가 아니다 | 출발하지 않는다 |
| `NAV_TIMEOUT` | 직선 · 회전 하나가 제한 시간을 넘겼다 | 정지, 실패 보고 |
| `DOCKED` | 멈춘 뒤 오차가 X/Y ±3 mm, yaw ±0.5° 안이다 | 상자 인계를 시작한다 |
| `DOCKING_FAILED` | 재도킹 3회를 모두 썼다 | 정지, 실패 보고 |
| `DOCKING_TIMEOUT` | 접근 · 후퇴 한 번이 60 s를 넘겼다 | 정지, 실패 보고 |
| `DOCKING_UNSAFE` | 도킹 완료 신호 없이 상자 인계를 요청했다 | Goal 거절 |
| `EMPTY_CRATE_NONE` | 교환대에 빈 상자가 없다 | 찬 상자를 내리지 않고 기다린다 |
| `WAIT_STATION` | 교환대에 찬 상자를 놓을 자리가 없다 | 기다린다 |
| `CONVEYOR_JAM` | 인계 단계가 시간을 넘겼거나 수신 확인에 실패했다 | 양쪽 벨트를 멈추고 상태를 그대로 둔다 |
| `CRATE_LOCK_FAILED` | 빈 상자가 정위치에 없거나 잠금을 확인하지 못했다 | 정지, 실패 보고 |
| `TF_INVALID` | 임무 중 자세(`/<r>/odom`)가 0.5 s 넘게 끊겼다. 출발 전에 자세가 없을 때도 같다 | 속도 0, 실패 보고 |
| `CANCELED` | 취소 요청을 받았다 | 세우고 선 자리의 예약만 남긴다. 상자 교환 중이면 교환을 끝낸 뒤 도킹한 채로 끝낸다 |
| `GOAL_REJECTED` | 상자 id 불일치, 순서 위반 | Goal 거절. ⚠ 통합 명세에 없는 코드 |

---

# 3. 메시지 정의

통합 명세 5장과 같은 것은 여기 다시 적지 않는다 (`RobotStatus`, `DockingStatus`, `ConveyorStatus`, `ExchangeResult`, `ResourceGrant`, `SetMotionLock`, `ReservePath`, `ReserveStation`, `GetInventory`, `ExchangeCrate`, `ControlConveyor`). 아래는 새로 만들거나 바꾸는 것이다.

## 3.1 `CrateHeightMap.msg` — 신규

```text
uint8 ZONE_VALID=0
uint8 ZONE_UNKNOWN=1        # 커버리지 부족

std_msgs/Header header      # frame_id = <r>/crate_seat, stamp = 판정에 쓴 마지막 프레임 시각
string request_id
string robot_id
string crate_id
string reason               # BASELINE, PRE_SELECT, POST_PLACE
string grid_hash            # 구역 격자 YAML의 grid_hash (구역 순서 · 위치 확인용)

geometry_msgs/Point[] zone_centers   # 구역 id 순서, z = 0
float32[] zone_height_m              # 구역 최고 높이 (빈 상자 기준). NaN = UNKNOWN
float32[] zone_mean_height_m         # 구역 평균 높이 (채움 비율의 재료). NaN = UNKNOWN
float32[] zone_valid_ratio           # 구역 커버리지 0~1
uint8[] zone_state                   # ZONE_VALID / ZONE_UNKNOWN

uint16 berry_instance_count
string mask_source          # gt_semantic, hsv, model
bool valid
bool uncertain              # 안정화 시간 초과
bool arm_in_view            # 그리퍼 · 쥔 딸기가 상자를 너무 많이 가려 무효
string placement_result     # 직전에 놓은 딸기 확인 (요청에 target_zone_index가 있었을 때): OCCUPIED, ROLLED, NOT_FOUND, UNCERTAIN
int32 detected_zone_index   # 딸기가 실제로 들어간 구역, 없으면 -1
string error_code
```

임시 정의(`strawberry_crate_msgs`)도 2026-12-14에 이 형식으로 맞췄다 (`zone_collision_height_m`, `zone_release_height_m`, `reused` 삭제, `zone_mean_height_m` 추가). `arm_in_view`만 아직 임시 정의에 없다 — 자기 가림 마스크를 만들 때 함께 넣는다.

`placement_result`, `detected_zone_index`는 2026-12-14에 추가했다. 적재 확인 결과는 측정 서비스 응답에만 있어서 구역 장부(`zone_manager`)가 알 길이 없었다. 장부는 이미 이 토픽을 받고 있으므로 채널을 늘리지 않고 여기에 실었고, `NOT_FOUND`를 보면 적재 수를 하나 줄인다.

## 3.2 `MeasureCrate.srv` — 신규

```text
uint8 BASELINE=0            # 빈 상자 점검 (교환 직후 1회)
uint8 PRE_SELECT=1          # 놓기 전 측정. 직전 적재 확인을 겸한다
uint8 POST_PLACE=2          # 놓은 직후 확인이 따로 필요할 때
uint8 reason
string request_id
string crate_id
int32 target_zone_index     # 확인할 구역 (직전에 놓은 구역), 없으면 -1
float32 timeout_sec         # 0 이하 = 설정값
---
bool success                # 측정 자체의 성공 여부
string error_code
string message
strawberry_msgs/CrateHeightMap map
string placement_result     # OCCUPIED, ROLLED, NOT_FOUND, UNCERTAIN (확인할 구역이 있을 때만)
int32 detected_zone_index   # 딸기가 실제로 들어간 구역, 없으면 -1
float32 rise_volume_m3      # 직전 측정보다 늘어난 부피
```

## 3.3 `ReserveSlot.srv` — 형식 유지, 필드 2개 추가

통합 명세 5.3 ⑦ 그대로 쓰고 아래만 다르다.

```text
# Request 에 추가
bool allow_blind            # 높이맵을 쓸 수 없을 때 채우는 순서대로 예약해도 되는가
# Response 에 추가
bool blind                  # 측정 없이 고른 구역
```

| 필드 | 통합 명세의 뜻 | 여기서의 뜻 |
|---|---|---|
| `slot_index`, `requested_slot_index` | 슬롯 번호 | 구역 번호. `RESERVE`에서 `-1`이면 채움 비율이 가장 낮은 구역을 고른다 |
| `slot_pose.pose.position` | 슬롯 위치 | (구역 중심 x, 구역 중심 y, 놓을 때 파지 위치 높이). `frame_id` = `<r>/crate_seat` |
| `slot_pose.pose.orientation` | 슬롯 자세 | z축 회전만 쓴다 = 손가락이 벌어지는 방향 |
| `final_slot_state` (`RELEASE`) | 쓰지 않음 | `UNREACHABLE`이면 그 구역을 "팔이 닿지 않음"으로 표시해 정차 위치가 바뀔 때까지 고르지 않는다 |
| `motion_lock_token` | 주행 잠금 확인 | `SetMotionLock`이 생기기 전에는 확인하지 않는다 |

## 3.4 `CrateStatus.msg` — 필드 2개 추가

통합 명세 5.2 ④에 아래를 더한다.

```text
uint16 zone_count           # 구역 수
uint16 eligible_zones       # 최신 높이맵에서 지금 고를 수 있는 구역 수
```

구역마다 딸기가 여러 개 들어가므로 통합 명세의 관계식 `remaining_slots = capacity − loaded − reserved − quarantined`는 쓰지 않는다. `remaining_slots`에는 `eligible_zones`를 넣는다. 상자가 찼는지는 `status == FULL`로 본다.

## 3.5 `PlaceBerry.action` — Goal에서 3개 삭제

```text
# Goal
string session_id
string task_id
string berry_id
string robot_id
string crate_id
string motion_lock_token
bool release_gripper
---
# Result
strawberry_msgs/PlaceResult result
---
# Feedback
string current_stage        # RETREAT, TO_SHOOT, MEASURE, RESERVE, TRANSFER, DESCEND, RELEASE, ASCEND
float32 progress_ratio
geometry_msgs/PoseStamped current_tcp_pose
```

통합 명세 5.4 ③의 Goal에서 `slot_index`, `slot_pose`, `reservation_token`을 뺐다. 구역은 촬영 자세에서 잰 뒤에야 정해지므로 Goal을 보내는 쪽이 미리 알 수 없다.

## 3.6 `PlaceResult.msg` — 필드 1개 추가

통합 명세 5.2 ⑦에 아래를 더한다.

```text
bool blind                  # 측정 없이 놓았는가
```

`slot_index` = 구역 번호. `inside_known`은 결과 시점에는 `false`다 (5장 1번).

---

# 4. 통합 명세와 달라진 점

| 항목 | 통합 명세 | 이 문서 | 이유 |
|---|---|---|---|
| 적재 단위 | 슬롯 (딸기 1개 자리) | 구역 (9 cm 격자, 여러 개가 쌓임) | 높이맵으로 구역을 고르는 방식으로 바뀜 |
| 구역을 고르는 곳 | `fleet_manager`가 예약해 Goal로 넘김 | `place_controller`가 잰 뒤 예약 | 측정이 놓기 직전에 이뤄짐 |
| 상자 카메라 | 정의 없음 | 손목 D455 (7단계와 공유) | 상자 전용 카메라는 쓰지 않기로 함 (12-12) |
| 적재 로봇 주행 | `/<r>/navigate_to_pose` (Nav2) | 삭제. `transport_controller`가 `/<r>/cmd_vel`을 직접 낸다 | 정해진 도로만 따라가는 방식으로 결정 (12-14) |
| `/<r>/scan` | 적재 로봇 라이다 | 쓰지 않음 | 위와 같다 |
| `MoveBasket.action` | `place_controller` → `robot_control_adapter` | 쓰지 않음 | 슬롯 번호만으로는 놓는 높이 · 기울기를 줄 수 없다. 팔 실행 경계는 5장 2번 |
| 메시지 패키지 | `strawberry_msgs` | 같다. 임시 패키지 `strawberry_crate_msgs`는 없앤다 | |

## 4.1 없애는 임시 토픽

지금 `strawberry_crate` 노드들이 쓰는 임시 토픽은 아래로 바꾼다 ("토픽은 최소한").

| 임시 토픽 | 타입 | 대체 |
|---|---|---|
| `/<r>/mir_stopped` | `std_msgs/Bool` | `RobotStatus.stopped` |
| `/<r>/motion_locked` | `std_msgs/Bool` | `RobotStatus.motion_locked` |
| `/<r>/mir_moved` | `std_msgs/Empty` | `RobotStatus.state` 변화 (`READY` → 다른 값) |
| `/<r>/crate_locked` | `std_msgs/Bool` | `ConveyorStatus.crate_locked` |
| `/<r>/crate_exchanged` | `std_msgs/Empty` | `ConveyorStatus.transfer_phase == EMPTY_LOCKED`, 또는 `/farm/exchange_result` |
| `/<r>/crate_external_placement` | `std_msgs/Empty` | 삭제 (손목 카메라로 놓기 전마다 새로 재므로 필요 없음) |
| `/<r>/crate_pose_status` | — | 삭제. 무효이면 `/<r>/crate_pose_in_arm`을 발행하지 않고, 받는 쪽이 stamp 나이로 판단 |
| `/<r>/crate_cam/...` | `Image`, `CameraInfo` | 손목 카메라 토픽 (1.1) |

시뮬레이션 전용으로 남기는 것: `/sim/ground_truth/{harvest,robot_a,robot_b}/pose` (`crate_pose_provider` 입력), `/sim/crate_test/cmd` · `/sim/crate_test/result` (시험용 딸기 놓기).

---

# 5. 미확정 목록

| # | 항목 | 내용 | 정할 사람 |
|---|---|---|---|
| 1 | 적재 확인 시점 | 이번 딸기가 들어갔는지는 다음 딸기를 잴 때 안다. `PlaceResult.inside_known = false`로 내고 확정은 `CrateStatus`(및 다음 `PlaceResult`)로만 알릴지, 놓은 직후 한 번 더 잴지 | 민관 · 통합 |
| 2 | 팔 실행 경계 | `place_controller`가 만든 관절 경로를 `FollowJointTrajectory`로 보낼지, MoveIt에 목표 자세만 넘길지. 그리퍼를 0.99 rad까지만 벌리는 명령을 어느 채널로 낼지 (실기 RG2는 열기 / 닫기 출력뿐) | 민관 · 문혁 |
| 3 | 교환대 구동 | 벨트 속도 · 피벗 각도 · 잠금 명령과 상자 위치 센서를 ROS 채널로 뺄지, 시뮬레이션에서는 `conveyor_controller`를 Isaac 프로세스 안에 둘지 | 민관 |
| 4 | `EventMeta` | 통합 명세의 메시지 대부분이 쓰는데 `strawberry_msgs`에 아직 없다 | 통합 |
| 5 | 에러 코드 번호 | 1~5단계는 `ERR_NAV_BLOCKED (301)`처럼 `ERR_` 접두사와 번호를 쓴다. 이 문서의 코드는 문자열뿐이다. 번호 대역을 받아야 한다 | 통합 |
| 6 | `GOAL_REJECTED` | 통합 명세에 없는 코드. 추가할지 기존 코드로 바꿀지 | 통합 |
| 7 | 손목 카메라 토픽 이름 | 시뮬레이션 씬은 `/rgb`, `/depth`, `/camera_info`를 낸다. 실기 이름으로 통일할지 | 호태식 · 민관 |
| 8 | 수확 로봇 위치 | `/harvest/odom`과 `/robot/world_pose` 중 무엇을 받을지. `/robot/world_pose`는 정지했을 때만 나온다 | 태원 · 민관 |
| 9 | 복귀 경로 | 교환 뒤 복귀(LE20 ~ LE25)는 `strawberry_transport` `core/return_trip.py`에 있고 가는 길과 같은 채널을 쓴다. 다만 적재 로봇 A 한 대만 다룬다 — B의 후방 복귀, 두 대의 접근 시간 조정, 교환대 자원 반환(`ReserveStation` RELEASE)은 없다 | 민관 |

# 6. 확인 명령

노드를 띄운 뒤 실제 채널이 이 문서와 같은지 본다.

```bash
ros2 topic list -t | grep -E 'robot_a|robot_b|harvest|farm|station'
ros2 service list -t | grep -E 'measure_crate|reserve_slot|reserve_path|set_motion_lock|station'
ros2 action list -t | grep -E 'place_berry|exchange_crate|control_conveyor'
ros2 interface show strawberry_msgs/srv/ReserveSlot
```
