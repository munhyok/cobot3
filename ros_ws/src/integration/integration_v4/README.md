# integration_v4

MiR250 4베드(1.30 m 통로 × 3개, 총 33구역) 온실에서 **자율 주행 → 딸기 탐지·절단 → 적재 로봇 2대 교대 상자 적재 → Y-스테이션 우회 상자 교환 → MongoDB 로깅·3D 관제**까지 풀 사이클(1~12단계)을 수행하는 통합 패키지입니다.

`integration_v3`와 노드 구조·동작은 같고, **PC 여러 대에 나눠 띄울 수 있게** 한 버전입니다.

## 0. v3와 다른 점

| 항목 | v3 | v4 |
|---|---|---|
| 런치 | `full_cycle_mir250.launch.py` 하나 | `harvest.launch.py`(수확+적재 PC) + `perception.launch.py`(객체인식 PC). `full_cycle_mir250.launch.py`는 둘을 불러오기만 함 |
| 스캔 사진 → DB | 탐지기가 쓴 `/tmp/grasp_service_latest.png`를 `db_logger`가 읽음 | `db_logger`가 `/grasp_service_image` 토픽을 받아 업로드 |
| 수확 대상 사진 → DB | `/tmp/grasp_raw_latest.png` → `/tmp/harvest_target_latest.png` | `harvest_coordinator_v2`가 `/camera/color/image_raw`에서 원본을 받아 `/zone/harvest_target_image`로 발행, `db_logger`가 받아 업로드 |
| 시각 기준 | 실제 시계 (`use_sim_time:=false`) | 시뮬레이션 시간 (`use_sim_time:=true`가 기본, Isaac이 `/clock` 발행) |
| 적재 방식 | 3×3 (`place_controller`)가 기본, `place_method:=3x5`로 전환 | 3×5 높이맵(`place_controller_3x5`)이 기본, `place_method:=3x3`으로 기존 방식 |
| 월드(USD) | `world/` | `isaac_ws/world/` (복사본) |
| 적재 팀 코드 | `ws/src/djshs2017/` | `ros_ws/src/djshs2017/` (복사본) |

- **사진과 기록의 짝**: 사진과 이벤트는 서로 다른 토픽으로 오므로 stamp로 맞춥니다. 스캔 사진은 `CAPTURE_BUNDLE.image_stamp_ns`(탐지기 `berry_id`에 들어 있는 촬영 시각), 수확 대상 사진은 `HARVEST_START.target_image_stamp_ns`입니다. `db_logger`는 사진을 `image_wait_sec`(기본 2초)만큼 기다리고, 오지 않으면 사진 없이 기록합니다.
- **시뮬레이션 시간**: `tools/run_full_cycle_sim.py`가 실행할 때 월드의 ROS 그래프를 메모리에서만 바꿉니다(USD 파일은 그대로). `/clock` 발행 노드를 추가하고, odom·TF·카메라·관절 상태의 시각을 시뮬레이션 시각으로 찍습니다. Isaac에 `--wall-time`을 주고 런치에 `use_sim_time:=false`를 주면 v3 방식으로 돌아갑니다. 둘은 항상 같은 쪽으로 맞춰야 합니다.
- **대기와 시간 제한도 시뮬레이션 시간으로 잽니다.** `harvest_coordinator_v2`, `place_controller`, `zone_patrol`, `transport_exchange`와 Isaac 스크립트의 아웃리거·교환·재정렬 지연이 해당합니다. Isaac이 실시간보다 느리게 돌면 전체 사이클이 실제 시간으로 그만큼 오래 걸립니다(배속은 `ros2 topic hz /clock`으로 확인). 발행 주기 제한은 실제 시계 그대로입니다.
- **시뮬레이션 시간 전용 튜닝값은 `config/sim_time_tuning.yaml`에 있습니다.** `use_sim_time:=true`일 때만 런치가 기존 설정 뒤에 얹고, `false`면 읽지 않습니다. 팔 속도와 수확·절단 동작 시간이 들어 있고, 초기값은 v3에서 팔이 시뮬레이션 안에서 실제로 움직이던 속도(설정값의 약 4배)입니다. 줄마다 원래 값을 주석으로 적어 두었습니다. 다른 파일을 쓰려면 `sim_time_tuning_file:=<경로>`를 줍니다.
- **`strawberry_motion_node`의 절단 확인 대기만 실제 시계입니다**(조원 코드라 고치지 않음). 그래서 튜닝 파일에서 `cut_confirm_wait_sec`를 2.0초로 넉넉히 줍니다.
- **DB에 남는 시각은 실제 시계입니다.** 세션 ID·시작 시각, `nav_logs`, 수확·촬영·교환 기록의 시각은 시뮬레이션 시간과 무관하게 실제 날짜·시각으로 저장됩니다. 사진과 기록을 맞추는 stamp만 시뮬레이션 시각입니다.
- **탐지기·조원 패키지는 v3와 같은 것을 씁니다.** `strawberry_harvest`, `taewon_nav_vision`, `strawberry_msgs`, `Hoteasik/perception`은 고치지 않았습니다.
- **`world/`·`ws/` 원본은 그대로 있습니다.** v3는 계속 원본을 쓰고, v4만 복사본을 씁니다. 한쪽을 고쳐도 다른 쪽에는 반영되지 않습니다.
- **`isaac_ws/world/`의 USD는 바깥 참조 595곳의 상대 경로만 새 위치에 맞게 고쳤습니다.** 식물 모델은 여전히 `ros_ws/src/Hoteasik/isaac/world/`를 참조하므로 Isaac PC에도 저장소 전체가 있어야 합니다.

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
| `config/sim_time_tuning.yaml` | 시뮬레이션 시간일 때만 얹는 팔 속도·동작 시간 튜닝값 |
| `launch/harvest.launch.py` | 수확+적재 PC: Nav2, 구역 순회, 수확 모션, 적재/교환, DB 로거 |
| `launch/perception.launch.py` | 객체인식 PC: 파지점 탐지기 |
| `launch/full_cycle_mir250.launch.py` | 한 대로 돌릴 때: 위 두 런치를 불러옴 |
| `integration_v4/zone_patrol_node.py` | 구역 순회 + `arm_ready` 대기 + 통로 축 미세 정렬 (`align_command`) |
| `integration_v4/harvest_coordinator_v2_node.py` | 관측·경로 계획·카트 대기·수확·적재 재시도(3회)·잔류 딸기 가드·순서 이미지 |
| `integration_v4/place_controller_node.py` | 틸트 하강(`IK` 점프 필터) + OpenCV/Depth 상자 적재 + 이송 중 탈락 감지 |
| `integration_v4/place_controller_3x5_node.py` | 3×5 높이맵 적재 (기본). `ros_ws/src/djshs2017`의 `strawberry_crate`·`strawberry_place`를 써서 손목 카메라로 15구역 높이를 재고 놓을 구역을 고름. 통합 배치에서는 팔 쪽 두 열(6구역)만 닿음 |
| `integration_v4/crate_depth_finder.py` | OpenCV 초록 상자 검출 + Depth 빈 셀 및 표면 높이 탐색 |
| `integration_v4/crate_manager_node.py` | `front`/`back` 상자 슬롯 예약/확정/FULL 판정 및 교환 상태 연동 |
| `integration_v4/crate_slot_logic.py` | 3×3 상자 슬롯 그리드 및 상태(`EMPTY`/`ACTIVE`/`FULL`) 순수 로직 |
| `integration_v4/loader_route_planner.py` | 적재 로봇 무충돌 동적 우회 경로 및 교차로 교통 관제 |
| `integration_v4/transport_exchange_node.py` | 동기/비동기 Y-스테이션 상자 교환 ROS 서비스 ↔ `/sim/exchange_*` 브리지 |
| `integration_v4/y_station_conveyor_driver.py` | Y-스테이션 물리 컨베이어·피벗 제어, 가지 A/B 정렬 및 만차 상자 비움·재순환 |
| `integration_v4/db_logger_node.py` | 수확·재시도(`reapproach_count`, `cut_retry_count`)·교환·주행 로그 Backend 전송 |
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
| `/grasp_service_image` | `sensor_msgs/Image` | 탐지기 | `harvest_coordinator_v2`, `db_logger` | 탐지 결과가 그려진 스캔 사진 (DB 업로드용) |
| `/zone/harvest_target_image` | `sensor_msgs/Image` | `harvest_coordinator_v2` | `db_logger` | 지금 딸 딸기 1개만 표시한 사진 (DB 업로드용) |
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

### 5.1 PC 한 대 (또는 Isaac + ROS 2대)

```bash
# 1) Isaac Sim (ROS를 source하지 않은 터미널)
~/isaacsim/python.sh ~/cobot3/ros_ws/src/integration/integration_v4/tools/run_full_cycle_sim.py 2>&1 | tee /tmp/isaac_sim_run.log

# 2) ROS 2
cd ~/cobot3/ros_ws
colcon build --packages-up-to integration_v4
source install/setup.bash
ros2 launch integration_v4 full_cycle_mir250.launch.py
```

- 주요 런치 인자 (기본값): `min_ripeness:=0.7`, `min_confidence:=0.70`, `enable_place_and_exchange:=true`, `enable_db_logger:=true`, `backend_url:=http://localhost:8000/api/v1`, `launch_detector:=true`, `place_method:=3x5`
- `use_sim_time`의 기본값은 `true`입니다. Isaac이 재생 중이어야 `/clock`이 나오고, 그 전에는 ROS 노드의 타이머가 멈춰 있습니다.
- v3 방식(실제 시계)으로 돌리려면 Isaac에 `--wall-time`, 런치에 `use_sim_time:=false`를 같이 줍니다.

### 5.2 PC 4대

| PC | 띄우는 것 | 명령 |
|---|---|---|
| Isaac Sim | 시뮬레이터 | `tools/run_full_cycle_sim.py` (아래 환경 변수로) |
| 객체인식 | 파지점 탐지기 | `ros2 launch integration_v4 perception.launch.py` |
| 수확+적재 | Nav2, 수확·적재 노드, `db_logger` | `ros2 launch integration_v4 harvest.launch.py backend_url:=http://<백엔드 PC IP>:8000/api/v1` |
| 백엔드/프론트 | MongoDB, FastAPI | `docker compose up -d` 후 `uvicorn app.main:app --host 0.0.0.0 --port 8000` |

**1) 네 대 모두 같은 값으로 맞출 것** (`~/.bashrc`)

```bash
export ROS_DOMAIN_ID=<팀 공통 번호>
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.ros/fastdds_whitelist.xml   # 유선 인터페이스만 쓰게 하는 파일, 각 PC의 유선 IP가 들어 있어야 함
```

**2) 시계**: 기본인 시뮬레이션 시간에서는 모든 노드가 Isaac PC의 `/clock`을 따르므로 PC끼리 시계가 조금 어긋나도 TF 조회에 문제가 없습니다. 다만 DB 기록 시각은 수확+적재 PC와 Isaac PC의 실제 시계로 찍히므로, 기록 순서가 뒤섞이지 않게 `chrony`로 맞춰 두는 것을 권합니다. `--wall-time`으로 돌릴 때는 시계 동기화가 필수입니다(어긋나면 탐지기가 `CAPTURE_FAILED: TF 없음`).

**3) Isaac Sim PC**: 스크립트 안내문의 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`를 쓰면 다른 PC에서 토픽이 보이지 않습니다. 아래처럼 띄웁니다.

```bash
cd ~/cobot3
env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
  ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET \
  FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/.ros/fastdds_whitelist.xml \
  LD_LIBRARY_PATH=$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib \
  ~/isaacsim/python.sh ros_ws/src/integration/integration_v4/tools/run_full_cycle_sim.py
```

**4) 띄우는 순서**: 백엔드 → Isaac Sim → 객체인식 → 수확+적재. 수확 런치가 뜨면 순회를 시작하므로 마지막에 띄웁니다.

**5) 연결 확인** (수확+적재 PC에서)

```bash
ros2 node list | grep -E "grasp_point_detector|harvest_coordinator_v2"   # 객체인식 PC의 탐지기가 보이는가
ros2 topic hz /clock                                                     # Isaac PC의 시뮬레이션 시간이 오는가
ros2 topic hz /camera/color/image_raw                                    # Isaac PC의 카메라가 오는가
ros2 service type /vision/get_grasp_point                                # strawberry_msgs/srv/GetGraspPoint
curl http://<백엔드 PC IP>:8000/api/v1/health                             # 백엔드에 닿는가
```

- 백엔드 PC는 ROS 토픽(`/odom`, 카메라 영상)을 직접 구독하므로 같은 도메인·유선망에 있어야 3D 관제와 CCTV가 나옵니다.
- 카메라 영상은 무압축으로 Isaac PC에서 객체인식·수확·백엔드 PC로 각각 나갑니다. 끊기면 `ros2 topic hz`로 PC별 수신 주기를 먼저 확인합니다.

### 5.3 월드를 다시 만들 때

`tools/build_mir250_world.py`와 `tools/run_cut_sim.py`도 `isaac_ws/world/`를 씁니다. `ros_ws/src/djshs2017/strawberry_sim/third_party/mir_description`은 ROS 1(catkin) 패키지라 `COLCON_IGNORE`로 빌드에서 빼 두었습니다 (URDF·메시 파일만 경로로 읽습니다).

### 5.4 단위 테스트

```bash
cd ~/cobot3/ros_ws
source install/setup.bash
PYTHONPATH=src/integration/integration_v4:src/munhyok/strawberry_harvest:$PYTHONPATH \
  python3 -m pytest src/integration/integration_v4/test
```

`test_harvest_coordinator_v2.py`의 6개는 v3에서도 실패하던 것입니다. 사진 토픽 처리는 `test_target_image.py`와 `test_db_logger.py`에 있습니다.
