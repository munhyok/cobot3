# 개발·검증·트러블슈팅 일지 #02 — 통합 플로우차트 반영 및 Isaac Sim 1m 실물 연동 (2026-12-11)

- **작업 브랜치**: `taewon_nav-vision` (`main` 미수정)
- **패키지 경로**: `ros_ws/src/taewon/taewon_nav_vision/`
- **실행 환경**: ROS 2 Jazzy + Isaac Sim 5.1.0 (`isaacsim.ros2.bridge`)
- **1차 통합 목표**: 1m 재배구역 주행 → 구역 진입 저속 전환 → 1차 원거리 탐지 → 정지 및 `/robot/world_pose` 인계 → `/nav/resume_patrol` 재개

---

## 1. 개발 및 코드 수정 내역 (로컬 PC + GPU PC 통합)

### 1) 통합 플로우차트(`strawberry_robot_flowchart_main_1.md`) 규약 반영
- **팔 베이스 프레임 통일**: `m0609_base_link` → `m0609_base` (`config/robot_workspace.yaml`, `workspace_filter.py`)
- **주행 재개 채널 통일**: `resume_topic: 'farm/harvest_ready'` → `resume_service: 'nav/resume_patrol'` (`config/zones.yaml`, `zone_manager.py`, `test_zone_manager.py`)
- **코드 스타일(PEP 257 `D213`) 수정**: `zone_manager.py`, `workspace_filter.py` 다중 줄 docstring 2번째 줄 시작 반영

### 2) 예외 감시 및 1m 파이프라인 ROS 2 노드·런치 구현
- **`taewon_nav_vision/nav_exception_handler.py` & `test/test_nav_exception_handler.py`**:
  - `200ms` `/tf`·`/odom`·`/scan` 타임아웃(`302`, `ERR_TF_OR_SENSOR_TIMEOUT`)
  - Nav2 경로 차단(`301`, `ERR_NAV_BLOCKED`)
  - 활성 구역 내 RGB-D 프레임 드롭(`E3`, `>200ms`), 슬립 보정 최대 2회(`E5`)
- **`taewon_nav_vision/zone_camera_bridge_node.py`**:
  - `odom` 기반 2D AABB + 히스테리시스(`0.08 m`) + FSM(`PENDING → ACTIVE → DONE`) 구역 판정
  - 구역 진입 시 `zone/active` (`Bool`), `zone/speed_limit` (`0.25 m/s` ↔ `0.50 m/s`), `zone/active_id` 발행 및 `E3` 프레임 드롭 감시
  - `use_arm_scan_pose`, `arm_control_mode` (`joint_state` `/joint_command` 또는 `move_joint` `/dsr01/motion/move_joint`) 지원
- **`taewon_nav_vision/strawberry_detector_node.py`**:
  - 활성 구역 내에서 RGB-D(`32FC1`/`16UC1`) 기반 1차 완숙 딸기 탐지 + `WorkspaceFilter`(M0609 4대 기준 실효범위 + `conf >= 0.75` + K-of-N `3/5`) 적용
  - `vision/strawberry_detected` (`Bool`) 및 `vision/strawberry_1st_det` (`Detection2DArray`) 발행
- **`taewon_nav_vision/nav2_patrol_node.py`**:
  - `cmd_vel` 주행 제어, 구역 내 저속(`0.25 m/s`) 전환, 딸기 확정 시 정지(`|v| < 0.005 m/s`) 후 `robot/world_pose` (`PoseStamped`, `frame_id='map'`, **Reliable + Transient Local**) 발행
  - `nav/resume_patrol` (`std_srvs/srv/Trigger`) 서비스 서버로 수확 완료 후 주행 재개 처리
- **`config/zones_1m_test.yaml` & `launch/one_meter_test.launch.py`**:
  - `0.0 ~ 1.0 m` 일반 주행(`0.50 m/s`) → `1.0 ~ 2.0 m` (`row1_left_zone1`) 진입 시 저속(`0.25 m/s`) 전환이 육안으로 구분되도록 접근 구간 반영 (`goal_x_m: 2.0`)
  - `package.xml`에 `<depend>std_srvs</depend>` 추가, `setup.py`에 `console_scripts` 3종 및 `launch/*.launch.py` 설치 경로 등록

### 3) Isaac Sim 실측값 반영 및 주행·정지 안정화
- **실측 높이 반영 (`config/robot_workspace.yaml`, `workspace_filter.py`, `test_workspace_filter.py`)**:
  - `chassis_to_m0609_z_m: 0.5543` (`sim_scene_1m.usd` 실측 장착 높이)
  - `Row_01` 딸기 높이 `0.76 ~ 0.88 m` → `m0609_base` 기준 상대 높이(`0.206 ~ 0.326 m`)에 맞춰 `z_min_m: 0.05`, `z_max_m: 0.50`으로 조정
- **BBox 정렬 진동 방지 (`nav2_patrol_node.py`)**:
  - `align_enabled` 기본값을 `False`로 변경 (4단계 확정 즉시 진동 없이 감속 정지)
  - `DEFAULT_IMAGE_WIDTH_PX = 1280.0`, `DEFAULT_MAX_ALIGN_SEC = 2.0 s` 안전 상한 추가
- **302 타임아웃 로그 및 복구 개선 (`nav2_patrol_node.py`)**:
  - `ERR_STOP` 진입 시 `[302]` 로그 1회만 출력(20Hz 터미널 도배 제거), `/odom` 재수신 시 자동 복귀 및 `/nav/resume_patrol` 복귀 허용
- **M0609 `Scan Pose` 조정 (`zone_camera_bridge_node.py`)**:
  - `[90.0, 15.0, 90.0, 0.0, 75.0, 0.0]` → `[90.0, -25.0, 95.0, 0.0, 20.0, 90.0]` (수평/베드 회피) → `[90.0, -5.0, 100.0, 0.0, -5.0, 90.0]` (고설베드 하단 딸기 높이 맞춤)

### 4) 통합 1m 시뮬레이션 씬 구축 (`sim_scene_1m.usd`, GPU PC 작업)
- **파일 단일화**: 중복되던 `ros_ws/src/taewon/sim_scene_1m.usd`를 정리하고 `ros_ws/src/taewon/taewon_nav_vision/sim_scene_1m.usd`로 통합 (`1b14053`)
- **로봇 및 센서 구성**:
  - `NovaCarter` (`/World/NovaCarter`): 통로 1 시작점 `(-0.6, -2.6, 0.0)` 배치
  - `M0609 + RG2 + 커터` (`/World/M0609`): `chassis_link` 상단(`z = 0.5543 m`)에 `root_joint`로 결합
  - `RealSense D455` (`angle_bracket/realsense_d455`): 그리퍼 아래(`y = -0.055 m, z = 0.05 m`, `-25°` 하향) 장착해 `Row_01` 딸기만 비추도록 조정
- **베드 간격 1.5배 확장**:
  - 통로 1 중심(`y = -2.6 m`) 기준 `Row_00 ~ Row_05` 간격 1.5배 확장 (`Row_00`: `-3.253 → -3.580 m`, `Row_01`: `-1.952 → -1.628 m`) 및 `House/Floor` Y 스케일 1.5배 확장
  - 베드 이동량(`delta_y`)만큼 각 딸기 `CutJoint` `localPos0` Y 좌표를 함께 이동해 물리 고정 유지
- **ROS 2 Bridge Action Graph (`/World/ROS2_Bridge`)**:
  - 주행 제어: `/cmd_vel` (`Twist`) → `BreakVector3` → `DifferentialController` (`wheelRadius=0.14`, `wheelDistance=0.413`) → `IsaacArticulationController` (`joint_wheel_left`, `joint_wheel_right`)
  - 오돔/TF: `IsaacComputeOdometry` → `/odom`, `/tf` (`map` → `odom` → `base_link`)
  - 카메라: `Camera_OmniVision_OV9782_Color` → `/camera/color/image_raw`, `Camera_Pseudo_Depth` → `/camera/depth/image_raw`
  - 매니퓰레이터: `/joint_command` (`JointState`) → `IsaacArticulationController` (`/World/NovaCarter/chassis_link`)

---

## 2. 검증 및 테스트 결과

### 1) 로컬 정적 검사 · 단위 테스트 · 통합 테스트
- **`pytest -v`**: **10 passed**
  - `test/test_zone_manager.py` (3건): YAML 로드, 2D AABB + 히스테리시스 + FSM 잠금, 왕복 yaw 구분
  - `test/test_workspace_filter.py` (3건): M0609 4대 기준 실효범위(하한 `0.05 m` 포함), 미완숙/저신뢰도 스킵, K-of-N(3/5) 및 `reset_window()`
  - `test/test_nav_exception_handler.py` (3건): 200ms 타임아웃(302), 차단(301), 카메라 드롭(E3) 및 슬립 재시도(E5)
  - `test/test_1m_flow.py` (1건): 3개 노드 연동 1m 주행 → 구역 저속(`0.25 m/s`) → `joint_command` 발행 → 1차 탐지(`3/5`) → 정지(`|v| < 0.005 m/s`) → `/robot/world_pose` (`map`) → `/nav/resume_patrol` 재개
- **`ament_flake8 --linelength 99`**: 13 files checked, No problems found
- **`ament_pep257`**: 13 files checked, No problems found
- **`ament_xmllint package.xml`**: valid, No problems found
- **`colcon build --packages-select taewon_nav_vision`**: 성공

### 2) GPU PC Isaac Sim 1m 실물 연동 테스트
| 점검 항목 | 확인 내용 및 결과 |
| --- | --- |
| 카메라 토픽 발행 | `/camera/color/image_raw` (~42–43 Hz), `/camera/depth/image_raw` (~40–43 Hz) 정상 수신 |
| 구역 감시 & 감속 | `zone_camera_bridge`에서 `row1_left_zone1` 진입 시 `0.50 m/s → 0.25 m/s` 감속 확인 |
| 1m 종점 정지 | `nav2_patrol_node`에서 종점 도달 시 `NAV_ROW_COMPLETED` 정지 확인 |
| 원거리 딸기 탐지 & 정지 | `strawberry_detector_node`에서 `완숙 딸기 확정 (5/5) -> 정지 트리거 발행` 확인 |
| 수확 후 주행 재개 | `ros2 service call /nav/resume_patrol std_srvs/srv/Trigger` → `success=True, message='주행 재개 '` 응답 및 `odom` 재가속(`0.014 m/s`) 확인 |
| M0609 `/joint_command` 연동 | `use_arm_scan_pose:=true` 실행 시 `joint_1 ~ joint_6` 물리 구동 및 좌측 베드 방향 Scan Pose 회전 확인 |

---

## 3. 트러블슈팅 전체 로그

### 1) `ros2 topic list -t`에 `/odom`, 카메라 토픽이 안 뜨던 문제
- **원인**: 개별 베드 파츠(`bed_00.usd`)만 열려 있었고, 씬에 ROS 2 Bridge Action Graph가 없었음.
- **해결**: 하우스 + `NovaCarter` + `M0609` + `D455` + `/World/ROS2_Bridge`를 포함한 `sim_scene_1m.usd` 구성.

### 2) Isaac Sim GUI에서 `Nova_Carter` `Translate` 수정 불가 경고
- **원인**: 로봇 루트가 아닌 `Instanceable` 자식 메쉬(`/Nova_Carter/chassis_link/visual/top_body`)를 선택함.
- **해결**: 최상위 로봇 Prim(`/World/NovaCarter`)을 선택해 이동.

### 3) Isaac Sim 실행 시 `rclpy` Python 버전 충돌
- **원인**: `source /opt/ros/jazzy/setup.bash`가 적용된 터미널(Python 3.12)에서 Isaac Sim(Python 3.11)을 실행해 `_rclpy_pybind11` 로드 실패.
- **해결**: Isaac Sim 전용 터미널에서는 ROS 2를 `source`하지 않고 내장 Jazzy 브리지 환경변수만 설정해 실행.

### 4) `ROS2SubscribeTwist` ↔ `DifferentialController` 타입 불일치 경고
- **원인**: `ROS2SubscribeTwist` 출력(`linearVelocity`, `angularVelocity`)은 `double3` 벡터이고, `DifferentialController` 입력은 스칼라 `double`임.
- **해결**: 중간에 `omni.graph.nodes.BreakVector3` 2개를 연결해 각각 `x`와 `z` 성분만 전달.

### 5) 딸기 미탐지 (`WorkspaceFilter` 범위 이탈 및 시선 불일치)
- **원인**: `r_min_m = 0.35 m` 미만(거리 `0.26 m`)이거나 카메라가 통로 정면(`+X`)을 보고 있었음.
- **해결**: `Row_01` 통로 쪽 딸기(`y ≈ -2.19 m`, `z = 0.76 ~ 0.88 m`)와의 거리가 실효 반경(`0.35 ~ 0.72 m`) 중앙에 들어오도록 위치·각도 및 `robot_workspace.yaml` 높이(`0.05 ~ 0.50 m`) 조정.

### 6) `M0609` 관절 미작동 (`CreateJoint - no bodies defined`)
- **원인**: `m0609_rg2_cutter`를 `NovaCarter/chassis_link` (`PhysicsRigidBodyAPI`) 하위에 중첩 배치해 PhysX가 하위 강체/조인트(`joint_1 ~ joint_6`)를 무시함.
- **해결**: `M0609`를 `/World/M0609`로 분리 배치하고 `root_joint`의 중첩 `ArticulationRootAPI` 제거 후 `body0`을 `/World/NovaCarter/chassis_link`에 연결.

### 7) 두 터미널에서 `one_meter_test.launch.py` 동시 실행 충돌
- **원인**: 2개 터미널에서 동일 런치를 동시에 실행해 `/cmd_vel`과 `/joint_command` 명령이 충돌함.
- **해결**: 테스트 런치는 반드시 1개 터미널에서만 실행.

### 8) 초기 스캔 자세에서 팔이 바닥을 보고 베드와 충돌
- **원인**: `[90, 15, 90, 0, 75, 0]`에서 `15 + 90 + 75 = 180°`로 손목이 수직 하향(바퀴 방향)을 향하고, D455가 그리퍼 상단에 있어 그리퍼가 시야를 가림.
- **해결**: Scan Pose 수평/하향 조정, D455를 그리퍼 아래(`y = -0.055 m`, `-25°`)로 이동, 베드 간격 1.5배 확장.

### 9) 베드 간격 1.5배 확장 후 딸기·줄기 낙하
- **원인**: `Row_XX` 이동 시 각 딸기 `CutJoint`의 월드 고정 좌표(`localPos0`, `body0=[]`)가 기존 위치에 남아 있었음.
- **해결**: `Row_XX` 이동량(`delta_y`)만큼 `CutJoint`의 `localPos0[1]`을 함께 이동시켜 베드 고정 유지.

### 10) 첫 딸기 인식 후 주행하지 않고 제자리 진동
- **원인**: `nav2_patrol_node.py`의 `align_enabled=True`가 `±0.05 m/s` bang-bang 제어를 수행하고, 기본 이미지 폭이 `640 px`(실제 `1280 px`)로 설정되어 정지 조건에 못 들어가고 앞뒤 헌팅 발생.
- **해결**: `align_enabled` 기본값을 `False`로 변경하고, `DEFAULT_IMAGE_WIDTH_PX = 1280.0`, `DEFAULT_MAX_ALIGN_SEC = 2.0 s` 안전 상한 추가.

### 11) `[302] odom 타임아웃` 로그 20Hz 도배 및 영구 정지 고착
- **원인**: Isaac Sim 일시정지/재시작으로 `/odom`이 200ms 이상 끊기면 `STATE_ERROR_STOP`에 고착되어 매 루프 에러 로그를 출력. (참고: 로거 출력일 뿐 ROS 토픽 개수 증가는 아님.)
- **해결**: `STATE_ERROR_STOP` 진입 시 1회만 로그 출력하고, `/odom` 재수신 시 자동 복구 및 `/nav/resume_patrol` 복귀 허용.

### 12) 중첩 Git 링크(`cobot3` mode 160000) 및 중복 USD / 절대 경로 정리
- **원인**: GPU PC 커밋 과정에서 루트 `cobot3` 서브모듈 링크, 중복 `sim_scene_1m.usd`, `/home/rokey/...` 절대 경로가 혼입됨.
- **해결**: `cobot3` 링크 제거(`2d490e8`), `taewon_nav_vision/sim_scene_1m.usd` 단일화(`1b14053`).
  - *(남은 확인)* `taewon_nav_vision/sim_scene_1m.usd` 내부 `Farm` 참조가 아직 `/home/rokey/cobot3/ws/...`로 남아 있다면 Isaac Sim에서 `../../../../ws/src/djshs2017/strawberry_sim/out/house_dev_1m_02.usd` 상대 경로로 저장 필요.

---

## 4. 재현 실행 절차 (3개 터미널)

### 터미널 1 — Isaac Sim 실행 (`ROS` 미소스 상태)
```bash
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/home/rokey/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib
~/isaacsim/isaac-sim.sh
```
- `File` → `Open` → `~/cobot3/ros_ws/src/taewon/taewon_nav_vision/sim_scene_1m.usd` 열기 → **Play(▶)**

### 터미널 2 — 1m 테스트 실행 (1개 터미널에서만 실행)
```bash
cd ~/cobot3/ros_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select taewon_nav_vision
source install/setup.bash
ros2 launch taewon_nav_vision one_meter_test.launch.py use_arm_scan_pose:=true
```

### 터미널 3 — 정지 후 좌표 인계 및 재개 확인
```bash
source /opt/ros/jazzy/setup.bash
source ~/cobot3/ros_ws/install/setup.bash
ros2 topic echo /robot/world_pose --qos-durability transient_local --once
ros2 service call /nav/resume_patrol std_srvs/srv/Trigger
```

---

## 5. Nova Carter + M0609 결합 및 하드웨어 호환성 체크

### 1) 시뮬레이션(Isaac Sim / PhysX) 결합 및 안정성
- **고정 방식**: `/World/M0609`를 `/World/NovaCarter/chassis_link` 하위에 중첩하지 않고 최상위(`/World/M0609`)로 분리 배치한 뒤, `root_joint`(`PhysicsFixedJoint`)의 `body0`을 `/World/NovaCarter/chassis_link`에 연결해 차체와 함께 이동하면서도 `joint_1 ~ joint_6`가 정상 구동됨을 확인.
- **무게 및 밸런스**: `m0609_rg2.urdf` 기준 `M0609` (`27.4 kg`) + `RG2` (`~1.05 kg`) = **약 `28.5 kg`**. 좌측(`+y`) 베드로 팔을 뻗을 때 편심 모멘트를 줄이기 위해 최대 반경(`0.90 m`)의 ~80%인 **`r_safe_max_m: 0.72 m`**로 제한하고, 구역 내 저속(`0.25 m/s`) 주행 후 완전 정지(`|v| < 0.005 m/s`) 상태에서 작업.
- **제어 및 TF 호환**: 바퀴(`/cmd_vel` → `joint_wheel_left/right`)와 팔(`/joint_command` → `joint_1 ~ joint_6`) 관절명이 겹치지 않아 제어 충돌 없음. 단, 두 로봇이 분리된 `Articulation`이므로 ROS 2에서 **`base_link → m0609_base` (`z = 0.5543 m`)** Static TF 연결이 필요함.

### 2) 실제 하드웨어 연결 체크리스트
- **기구 마운트**: Nova Carter 상단 페이로드 플레이트와 M0609 베이스 간 홀 규격이 다르므로 **알루미늄 어댑터 마운트 플레이트** 가공 필요.
- **전원 공급 (주의)**: Doosan M0609 컨트롤 박스는 AC 전원(또는 고출력 전용 배터리 + 인버터)이 필요하므로, Nova Carter 내부 배터리 직결 대신 **M0609용 별도 전원·인버터 및 컨트롤 박스 탑재 공간** 설계 필요.
- **통신 인터페이스**: Nova Carter(Jetson AGX Orin) ↔ Doosan M0609 컨트롤 박스(이더넷, `doosan-robot2` `/dsr01/...`) ↔ RealSense D455(USB 3.0, `realsense2_camera`) 모두 ROS 2에서 직접 연동 가능(단, 팔 회전 시 단선 방지용 케이블 정리 필수).
