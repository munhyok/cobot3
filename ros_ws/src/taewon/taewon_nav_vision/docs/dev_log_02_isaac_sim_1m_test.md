# 개발 및 Isaac Sim 1m 실물 연동 테스트 일지 (2026-12-11)

- **작업 브랜치**: `taewon_nav-vision` (`main` 브랜치 미수정)
- **워크스페이스**: `~/cobot3-taewon` (기존 `~/cobot3`에서 이전)
- **대상 패키지**: `taewon_nav_vision` (`zone_camera_bridge`, `strawberry_detector_node`, `nav2_patrol_node`)
- **시뮬레이터**: Isaac Sim 5.1.0 + ROS 2 Jazzy (`isaacsim.ros2.bridge`)

---

## 1. 오늘 구현 및 변경 내역

### 1) 통합 1m 시뮬레이션 씬 구축 (`sim_scene_1m.usd`)
- **경로**: `ros_ws/src/taewon/sim_scene_1m.usd`
- **상대 경로 적용**: 다른 팀원 PC에서도 레포 구조(`taewon_nav-vision` 브랜치)만 있으면 바로 열리도록 로컬 절대 경로(`/home/rokey/...`)를 제거하고 상대 경로로 구성함.
  - 하우스 씬: `../../../ws/src/djshs2017/strawberry_sim/out/house_dev_1m_02.usd`
  - 매니퓰레이터: `../../../isaac_ws/isaacpjt/M0609/robot/m0609_rg2_cutter_d455.usd`
  - `NovaCarter` 및 `RSD455`: NVIDIA 공식 에셋 URL 사용
- **로봇 및 센서 구성**:
  - `NovaCarter` (`/World/NovaCarter`): 통로 1 시작점 `(-0.6, -2.6, 0.0)` 배치
  - `M0609 + RG2 + 커터` (`/World/M0609`): `chassis_link` 상단(`z = 0.5543 m`)에 `root_joint`로 결합
  - `RealSense D455` (`angle_bracket/realsense_d455`): 그리퍼 아래쪽(`y = -0.055 m, z = 0.05 m`)에 장착하고 `-25°` 하향 각도를 적용해 바로 앞 베드(`Row_01`) 딸기만 비추도록 조정
- **베드 간격 1.5배 확장**:
  - 통로 1 중심(`y = -2.6 m`) 기준으로 `Row_00 ~ Row_05` 간격을 1.5배 확장 (`Row_00`: `-3.253 → -3.580 m`, `Row_01`: `-1.952 → -1.628 m`) 및 `House/Floor` Y 스케일 1.5배 확장
  - 베드 이동량(`delta_y`)만큼 각 딸기의 `CutJoint` `localPos0` Y 좌표도 함께 이동해 물리 고정 유지
- **ROS 2 Bridge Action Graph (`/World/ROS2_Bridge`)**:
  - 주행 제어: `/cmd_vel` (`Twist`) → `BreakVector3` → `DifferentialController` (`wheelRadius=0.14`, `wheelDistance=0.413`) → `IsaacArticulationController` (`joint_wheel_left`, `joint_wheel_right`)
  - 오돔 / TF: `IsaacComputeOdometry` → `/odom`, `/tf` (`map` → `odom` → `base_link`)
  - 카메라: `Camera_OmniVision_OV9782_Color` → `/camera/color/image_raw` (`640x480`), `Camera_Pseudo_Depth` → `/camera/depth/image_raw` (`640x480`)
  - 매니퓰레이터: `/joint_command` (`JointState`) → `IsaacArticulationController` (`/World/NovaCarter/chassis_link`)

### 2) M0609 스캔 자세 파라미터 수정 (`zone_camera_bridge_node.py`)
- **파일**: `ros_ws/src/taewon/taewon_nav_vision/taewon_nav_vision/zone_camera_bridge_node.py`
- **변경 내용**:
  ```python
  # 변경 전: 팔이 바닥을 보고 옆 베드와 충돌
  DEFAULT_SCAN_POSE_DEG = [90.0, 15.0, 90.0, 0.0, 75.0, 0.0]

  # 변경 후: 그리퍼 수평(-25+95+20=90°) + 넓은 면 상향(joint_6=90°) + 베드 충돌 회피
  DEFAULT_SCAN_POSE_DEG = [90.0, -25.0, 95.0, 0.0, 20.0, 90.0]
  ```

---

## 2. 테스트 수행 및 결과

| 점검 항목 | 확인 내용 및 결과 |
| --- | --- |
| 카메라 토픽 발행 | `/camera/color/image_raw` (~42–43 Hz), `/camera/depth/image_raw` (~40–43 Hz) 정상 수신 |
| 구역 감시 & 감속 | `zone_camera_bridge`에서 `row1_left_zone1` 진입 시 `0.50 m/s → 0.25 m/s` 감속 확인 |
| 1m 종점 정지 | `nav2_patrol_node`에서 `x = 1.006 ~ 1.011 m` 도달 시 `NAV_ROW_COMPLETED` 정지 확인 |
| 원거리 딸기 탐지 & 정지 | `strawberry_detector_node`에서 `완숙 딸기 확정 (5/5) -> 정지 트리거 발행` 확인 |
| 수확 후 주행 재개 | `ros2 service call /nav/resume_patrol std_srvs/srv/Trigger` → `success=True, message='주행 재개 '` 응답 및 `odom` `twist.twist.linear.x` 재가속(`0.014 m/s`) 확인 |
| M0609 `/joint_command` 연동 | `use_arm_scan_pose:=true` 실행 시 `joint_1 ~ joint_6` 물리 구동 및 수평 Scan Pose 회전 확인 |

---

## 3. 트러블슈팅 로그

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
- **원인**: `DEFAULT_BASE_OFFSET_Y_M = 0.10 m` 기준에서 `r_min_m = 0.35 m` 미만(거리 `0.26 m`)이거나 카메라가 통로 정면(`+X`)을 보고 있었음.
- **해결**: `Row_01` 통로 쪽 딸기(`y ≈ -2.19 m`, `z = 0.76 ~ 0.88 m`)와의 거리가 실효 반경(`0.35 ~ 0.72 m`) 중앙에 들어오도록 위치/각도 조정.

### 6) `M0609` 관절 미작동 (`CreateJoint - no bodies defined`)
- **원인**: `m0609_rg2_cutter`를 `NovaCarter/chassis_link` (`PhysicsRigidBodyAPI`) 하위에 중첩 배치해 PhysX가 하위 강체/조인트(`joint_1 ~ joint_6`)를 무시함.
- **해결**: `M0609`를 `/World/M0609`로 분리 배치하고 `root_joint`의 중첩 `ArticulationRootAPI` 제거 후 `body0`을 `/World/NovaCarter/chassis_link`에 연결 (`joint_1 ~ joint_6` DOF 정상 인식 확인).

### 7) 두 터미널에서 `one_meter_test.launch.py` 동시 실행
- **원인**: 2개 터미널에서 동일 런치를 동시에 실행해 `/cmd_vel`과 `/joint_command` 명령이 충돌함.
- **해결**: 테스트 런치는 반드시 1개 터미널에서만 실행하도록 정리.

### 8) 초기 스캔 자세에서 팔이 바닥을 보고 베드와 충돌
- **원인**: `[90, 15, 90, 0, 75, 0]`에서 `15 + 90 + 75 = 180°`로 손목이 수직 하향(바퀴 방향)을 향하고, 팔이 베드 쪽으로 길게 뻗음. 또한 D455가 그리퍼 상단에 있어 그리퍼가 시야를 가리고 먼 베드(`Row_02`)가 잡힘.
- **해결**: `[90, -25, 95, 0, 20, 90]`으로 수평 자세 + 베드 회피, D455를 그리퍼 아래(`y = -0.055 m`)로 이동 및 `-25°` 하향 틸트, 베드 간격 1.5배 확장.

### 9) 베드 간격 1.5배 확장 후 딸기·줄기 낙하
- **원인**: `Row_XX` 이동 시 각 딸기 `CutJoint`의 월드 고정 좌표(`localPos0`, `body0=[]`)가 기존 위치에 남아 있었음.
- **해결**: `Row_XX` 이동량(`delta_y`)만큼 `CutJoint`의 `localPos0[1]`을 함께 이동시켜 베드에 고정 유지.

### 10) `git add .`로 인한 로컬 `ws/` 폴더 대량 커밋 및 폴더 이전(`cobot3` → `cobot3-taewon`)
- **원인**: `.gitignore`에 없는 `ws/` 및 구버전 USD가 `git add .`로 함께 스테이징됨. 또한 `cobot3-taewon` 이전 후 `ros_ws` 빌드 산출물 부재 및 USD 절대 경로 문제 발생.
- **해결**: 필요한 파일만 명시적으로 `git add`하도록 정리하고, `~/cobot3-taewon/ros_ws/src/taewon/sim_scene_1m.usd`를 상대 경로 기반으로 재생성.

---

## 4. 재현 실행 절차 (3개 터미널)

### 터미널 1 — Isaac Sim 실행 (`ROS` 미소스 상태)
```bash
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/home/rokey/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib
~/isaacsim/isaac-sim.sh
```
- `File` → `Open` → `~/cobot3-taewon/ros_ws/src/taewon/sim_scene_1m.usd` 열기 → **Play(▶)**

### 터미널 2 — 1m 테스트 실행 (1개 터미널에서만 실행)
```bash
cd ~/cobot3-taewon/ros_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select taewon_nav_vision
source install/setup.bash
ros2 launch taewon_nav_vision one_meter_test.launch.py use_arm_scan_pose:=true
```

### 터미널 3 — 정지 후 좌표 인계 및 재개 확인
```bash
source /opt/ros/jazzy/setup.bash
source ~/cobot3-taewon/ros_ws/install/setup.bash
ros2 topic echo /robot/world_pose --qos-durability transient_local --once
ros2 service call /nav/resume_patrol std_srvs/srv/Trigger
```
