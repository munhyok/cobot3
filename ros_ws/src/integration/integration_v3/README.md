# integration_v3

MiR250 4베드(1.30 m 통로 × 3개, 총 33구역) 온실에서 **자율 주행 → 딸기 탐지·절단 → 적재 로봇 2대 교대 상자 적재 → Y-스테이션 우회 상자 교환 → MongoDB 로깅·3D 관제**까지 풀 사이클(1~12단계)을 수행하는 통합 패키지입니다.

---

## 1. 노드 & 인터페이스 아키텍처

```mermaid
flowchart LR
  subgraph ISAAC["Isaac Sim (tools/run_full_cycle_sim.py)"]
    SIM_PHYS["물리/제어<br/>아웃리거 · 절단 · 파지 잠금<br/>적재 로봇 2대 · Y-스테이션"]
    SIM_CAM["센서/영상<br/>D455 RGB/Depth · Overview"]
  end

  subgraph NAV["주행/구역 계층"]
    ZP["zone_patrol_node"]
    NAV2["Nav2 (NavigateToPose)"]
  end

  subgraph HARVEST["수확/적재 오케스트레이션"]
    HC["harvest_coordinator_v2_node"]
    DET["탐지기<br/>(/vision/get_grasp_point)"]
    SM["strawberry_motion_node"]
    RCA["robot_control_adapter"]
    PC["place_controller_node"]
    CM["crate_manager_node"]
    TE["transport_exchange_node"]
  end

  subgraph DATA["로깅/관제 계층"]
    DBL["db_logger_node"]
    BE["Backend (ros_bridge + MongoDB)"]
    FE["Frontend 3D HMI"]
  end

  SIM_PHYS -->|"/joint_states, /tf, /sim/state<br/>/sim/berry_holding, /sim/exchange_status"| HC
  SIM_PHYS -->|"/odom, /loader_front/odom, /loader_back/odom (20Hz)"| BE
  SIM_PHYS -->|"/db/exchange_event (1Hz / 상태변경)"| DBL
  SIM_CAM -->|"/camera/color, /camera/depth"| HC
  SIM_CAM -->|"/camera/color, /camera/depth"| PC

  HC -->|"/zone/arm_ready"| ZP
  ZP <-->|"NavigateToPose"| NAV2
  ZP -->|"/zone/active_id, /robot/world_pose"| HC
  HC -->|"/nav/resume_patrol"| ZP

  HC <-->|"/vision/get_grasp_point"| DET
  HC <-->|"/motion/harvest_stem (Action)"| SM
  SM -->|"/adapter/arm_joint_target<br/>/adapter/gripper_joint_target"| RCA
  HC -->|"/adapter/arm_joint_target"| RCA
  PC -->|"/adapter/arm_joint_target<br/>/adapter/gripper_joint_target"| RCA
  RCA -->|"/joint_command"| SIM_PHYS

  HC <-->|"/farm/reserve_next_slot<br/>/farm/commit_slot"| CM
  HC -->|"/motion/place_target"| PC
  HC <-->|"/motion/place_berry"| PC
  HC <-->|"/transport/exchange_crate<br/>/transport/dispatch_<front|back>"| TE
  TE -->|"/sim/exchange_cmd"| SIM_PHYS
  TE -->|"/farm/reset_<front|back>"| CM

  HC -->|"/db/harvest_event, /db/capture_event"| DBL
  DBL -->|"HTTP API"| BE
  BE -->|"WebSocket /api/v1/hmi/ws/telemetry"| FE
```

---

## 2. 설계 의도 (Architecture & Design Intent)

### 1) 3통로 S자 순회 & 동적 우회 (`zones_mir250_4bed.yaml`, `loader_route_planner.py`)
- **의도**: 4베드 사이의 3개 통로(`aisle1`: `y=+1.92/+X`, `aisle2`: `y=0.0/-X`, `aisle3`: `y=-1.92/+X`, 각 11구역)를 모두 수확하되, 특정 통로를 고정 우회로로 버리지 않습니다.
- **동작**: `pick_bypass_aisle_y()`가 `AISLE_YS = (-1.92, 0.0, 1.92)` 중 현재 수확기와 상대 로더가 점유하지 않은 빈 통로를 동적으로 골라 Y-스테이션 왕복 우회로로 사용합니다.

### 2) 실시간 HMI 포즈(`/odom`, `/loader_*/odom`)와 DB 로깅(`/db/exchange_event`) 분리
- **의도**: 적재 로봇 위치를 DB 로깅용 토픽(`/db/exchange_event`, 1Hz)으로만 받으면 3D 관제 화면이 1초마다 끊겨 보이고, 그렇다고 `/db/exchange_event` 주기를 올리면 `db_logger_node`의 MongoDB 쓰기 부하가 급증합니다.
- **동작**: `run_full_cycle_sim.py`가 `/loader_front/odom`, `/loader_back/odom` (`nav_msgs/Odometry`, `frame_id='map'`)을 20Hz로 별도 발행하고, Backend `ros_bridge.py`가 이를 직접 구독해 WebSocket으로 프론트에 전달합니다. 상태/슬롯 정보와 DB 기록은 기존 1Hz `/db/exchange_event`를 유지합니다.

### 3) 통로 정면 유지 & 수확 중 차체 고정 (`zone_patrol_node.py`, `run_full_cycle_sim.py`)
- **의도**: 1.30 m 좁은 통로에서 수확기 차체가 베드 쪽으로 90° 틀어지거나, 수확기의 미세한 각도 흔들림에 적재 카트가 연동되어 틀어지면 베드와 충돌할 수 있습니다.
- **동작**:
  - `zone_patrol_node`: 구역 도착 시 `align_command()`로 베드 쪽 회전 없이 통로 정면(`0°`/`180°`, `±1.5°`)만 맞춥니다.
  - 수확 중 고정: `harvest_coordinator_v2`가 `/cmd_vel=0` 능동 브레이크를 유지하고 시뮬레이터가 아웃리거를 전개합니다.
  - 적재 카트: 통로 구간(`-0.2 <= hx <= 5.2`)에서는 수확기가 살짝 틀어져도 통로 정면(`0°`/`180°`)과 중심선(`nearest_aisle_y`)을 고정 추종합니다.

### 4) 물리 기반 파지 유지 (`run_full_cycle_sim.py`, `harvest_coordinator_v2_node.py`)
- **의도**: `FixedJoint`로 딸기를 강제 부착하는 대신, PhysX 물리 기반을 유지하면서 이송 중 슬립과 절단 실패를 줄입니다.
- **동작**:
  - `min_confidence >= 0.70`: 파지점 오차가 큰 불확실한 딸기는 건너뛰어 절단 직후 낙하를 줄입니다.
  - 스펀지 패드 고마찰(`static=4.0`, `dynamic=3.5`, `combine=max`) + 절단 후 `finger_joint` 라쳇 잠금(더 조이는 것은 허용, 열림 명령 `< 0.85 rad` 전까지 개방 차단).

### 5) 적재 카트 정렬 대기 · 재시도 · 잔류 딸기 가드 (`harvest_coordinator_v2_node.py`)
- **의도**: 적재 카트가 교환 후 복귀·이동 중일 때 수확/적재를 강행하거나, `IK_FAIL_PLACE` 등으로 적재에 실패했는데 딸기를 쥔 채 다음 딸기를 자르러 가는 예외 상황을 막습니다.
- **동작**:
  - `_wait_for_loader_ready()`: `/sim/exchange_status`가 `IDLE`/`DONE`이고 `/loader_<slot>/odom` 속도가 정지(`< 0.08 m/s`, `< 0.12 rad/s`)일 때까지 대기한 뒤 수확·적재를 시작합니다.
  - `_place_into_slot_with_retry()`: 실제 탈락(`DROPPED_IN_TRANSIT`)이 아닌 비탈락 실패 시 슬롯을 재예약해 최대 3회(`max_place_retries=3`) 재시도합니다.
  - 잔류 딸기 가드: 다음 수확 직전 `/sim/berry_holding == True`이면 새 수확 대신 적재 복구를 먼저 시도하고, 복구 불가 시 중복 파지 방지를 위해 구역 수확을 중단합니다.

### 6) OpenCV + Depth 상자 인식 및 안전 하강 (`crate_depth_finder.py`, `place_controller_node.py`)
- **의도**: 편대 정차 오차가 수 cm 있더라도 상자 림(테두리)에 부딪히지 않고 빈 공간에 정확히 내려놓습니다.
- **동작**:
  - `detect_green_crate_pose_3d()`: D455 RGB HSV(`H:50~74`) + Depth로 상자 실제 위치/회전각을 찾고 `wall_margin_m=0.085 m` 안쪽 안전 영역만 사용합니다.
  - `find_emptiest_crate_slot()`: 안전 영역 내 셀 중 Depth 높이가 가장 낮은 빈 셀을 선택합니다.
  - `_plan_tilted_descent()`: `q_transit → q_hover` 관절 점프가 `95°` 이하(스텝 간 `35°` 이하)인 해를 우선 선택해 팔꿈치 뒤집힘(elbow-flip)을 방지합니다.

---

## 3. 주요 구성 파일

| 파일 | 역할 |
|---|---|
| `config/zones_mir250_4bed.yaml` | 4베드 3통로(총 33구역), 팔 관측/이송 자세, 적재 슬롯, Y-스테이션 도킹 설정 |
| `launch/full_cycle_mir250.launch.py` | Nav2, 탐지기, 수확 모션, 적재/교환, DB 로거 통합 런치 |
| `integration_v3/zone_patrol_node.py` | 구역 순회 + `arm_ready` 대기 + 통로 축 미세 정렬 (`align_command`) |
| `integration_v3/harvest_coordinator_v2_node.py` | 관측·경로 계획·카트 대기·수확·적재 재시도(3회)·잔류 딸기 가드·순서 이미지 |
| `integration_v3/place_controller_node.py` | 틸트 하강(`IK` 점프 필터) + OpenCV/Depth 상자 적재 + 이송 중 탈락 감지 |
| `integration_v3/crate_depth_finder.py` | OpenCV 초록 상자 검출 + Depth 빈 셀 및 표면 높이 탐색 |
| `integration_v3/crate_manager_node.py` | `front`/`back` 상자 슬롯 예약/확정/FULL 판정 및 교환 상태 연동 |
| `integration_v3/crate_slot_logic.py` | 3×3 상자 슬롯 그리드 및 상태(`EMPTY`/`ACTIVE`/`FULL`) 순수 로직 |
| `integration_v3/loader_route_planner.py` | 적재 로봇 무충돌 동적 우회 경로 및 교차로 교통 관제 |
| `integration_v3/transport_exchange_node.py` | 동기/비동기 Y-스테이션 상자 교환 ROS 서비스 ↔ `/sim/exchange_*` 브리지 |
| `integration_v3/y_station_conveyor_driver.py` | Y-스테이션 물리 컨베이어·피벗 제어, 가지 A/B 정렬 및 만차 상자 비움·재순환 |
| `integration_v3/db_logger_node.py` | 수확·재시도(`reapproach_count`, `cut_retry_count`)·교환·주행 로그 Backend 전송 |
| `tools/run_full_cycle_sim.py` | Isaac Sim 5.1 풀 사이클 시뮬레이터 (아웃리거, 절단 물리, 파지 잠금, 적재 로봇 2대, 20Hz odom) |

---

## 4. 주요 인터페이스 명세

### 토픽 (Topics)

| 이름 | 메시지 타입 | 발행 주체 | 구독 주체 | 용도 |
|---|---|---|---|---|
| `/odom` | `nav_msgs/Odometry` | Isaac Sim | `zone_patrol`, Backend | 수확기 실시간 오도메트리 |
| `/loader_front/odom`, `/loader_back/odom` | `nav_msgs/Odometry` | `run_full_cycle_sim` (20Hz) | `harvest_coordinator_v2`, Backend | 적재 로봇 2대 실시간 월드 포즈·속도 |
| `/sim/state` | `std_msgs/String` (latched) | `run_full_cycle_sim` | `zone_patrol`, `harvest_coordinator_v2` | 타임라인 상태 (`playing`/`paused`/`stopped`) |
| `/sim/berry_holding` | `std_msgs/Bool` | `run_full_cycle_sim` | `place_controller`, `harvest_coordinator_v2` | 절단 딸기 그리퍼 파지 유지 여부 |
| `/sim/exchange_status` | `std_msgs/String` | `run_full_cycle_sim` | `transport_exchange`, `crate_manager`, `harvest_coordinator_v2` | 로더 교환 상태 (`<front\|back>:<STATUS>`) |
| `/sim/exchange_cmd` | `std_msgs/String` | `transport_exchange` | `run_full_cycle_sim` | 상자 교환 출차 명령 (`START_EXCHANGE:<lid>`) |
| `/zone/arm_ready` | `std_msgs/Bool` (latched) | `harvest_coordinator_v2` | `zone_patrol` | 팔 Home 정렬 완료 신호 |
| `/zone/active_id`, `/robot/world_pose` | `String`, `PoseStamped` | `zone_patrol` | `harvest_coordinator_v2`, `db_logger` | 구역 정차 완료 및 수확 시작 트리거 |
| `/adapter/arm_joint_target`, `/adapter/gripper_joint_target` | `JointState`, `Float64` | `harvest_coordinator_v2`, `strawberry_motion`, `place_controller` | `robot_control_adapter`, `run_full_cycle_sim` | 6축 관절·그리퍼 목표 명령 |
| `/db/harvest_event`, `/db/capture_event`, `/db/exchange_event` | `std_msgs/String` (JSON) | `harvest_coordinator_v2`, `run_full_cycle_sim` | `db_logger`, Backend | 수확·재시도·캡처·교환·로더 주행 이벤트 |

### 서비스 · 액션 (Services & Actions)

| 구분 | 이름 | 타입 | 서버 | 클라이언트 | 용도 |
|---|---|---|---|---|---|
| Action | `/motion/harvest_stem` | `HarvestStem` | `strawberry_motion_node` | `harvest_coordinator_v2` | 줄기 접근·파지·절단·재시도 실행 |
| Service | `/vision/get_grasp_point` | `GetGraspPoint` | 탐지기 노드 | `harvest_coordinator_v2` | 3D 파지점·숙도·신뢰도 추론 |
| Service | `/nav/resume_patrol` | `Trigger` | `zone_patrol` | `harvest_coordinator_v2` | 구역 수확 완료 후 다음 구역 이동 재개 |
| Service | `/farm/reserve_next_slot`, `/farm/commit_slot` | `Trigger` | `crate_manager` | `harvest_coordinator_v2` | 상자 빈 슬롯 예약 및 적재 확정 |
| Service | `/motion/place_berry` | `Trigger` | `place_controller` | `harvest_coordinator_v2` | OpenCV+Depth 상자 적재 시퀀스 |
| Service | `/transport/exchange_crate`, `/transport/dispatch_<lid>` | `Trigger` | `transport_exchange` | `harvest_coordinator_v2` | 동기/비동기 상자 교환 출차 |

---

## 5. 실행 및 테스트

### 1) Isaac Sim (ROS를 source하지 않은 터미널)

```bash
/home/ubuntu/isaacsim/python.sh ~/cobot3/ros_ws/src/integration/integration_v3/tools/run_full_cycle_sim.py 2>&1 | tee /tmp/isaac_sim_run.log
```

### 2) ROS 2 빌드 및 런치

```bash
cd ~/cobot3/ros_ws
colcon build --packages-select integration_v3
source install/setup.bash
ros2 launch integration_v3 full_cycle_mir250.launch.py
```

- 주요 런치 인자 (기본값):
  - `min_ripeness:=0.7` (숙도 기준 70%)
  - `min_confidence:=0.70` (파지점 신뢰도 기준 70%)
  - `enable_place_and_exchange:=true`
  - `enable_db_logger:=true`
  - `use_sim_time:=false` (`true` 사용 시 `/clock` 미발행으로 타이머 정지)

### 3) 단위 테스트

```bash
cd ~/cobot3/ros_ws
PYTHONPATH=src/integration/integration_v3:src/munhyok/strawberry_harvest \
  python3 -m pytest src/integration/integration_v3/test/test_loading_pipeline.py src/integration/integration_v3/test/test_zone_config.py
```
