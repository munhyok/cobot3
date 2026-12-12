# 다른 PC 인수인계 및 작업 재개 가이드 (2026-12-12)

다른 컴퓨터에서 **`taewon_nav-vision`** 브랜치를 내려받아 바로 이어서 개발·테스트할 수 있도록 현재까지의 작업 내용, 검증 결과, 실행 절차를 정리한 문서입니다.

---

## 1. Git 브랜치 및 동기화 상태

- **작업 브랜치**: `taewon_nav-vision` (`main` 브랜치는 절대 수정하지 않음)
- **최신 동기화**: `origin/develop` (`0313ce4`, PR #14·#16·#18 포함) 머지 반영 완료
- **새로 합류된 팀원 에셋/패키지**:
  - `isaac_ws/isaacpjt/M0609/robot/rsd455/rsd455.usd` (로컬 D455 에셋)
  - `isaac_ws/isaacpjt/M0609/robot/m0609_rg2_cutter_d455_sponge_*.usd` (커스텀 그리퍼 4종)
  - `ws/src/djshs2017/strawberry_crate/`, `strawberry_crate_msgs/`, `strawberry_sim/`

---

## 2. 오늘까지 구현 및 수정된 주요 파일

### 1) Isaac Sim 1m 통합 씬 (`ros_ws/src/taewon/sim_scene_1m.usd`)
- **상대 경로 구성**: 다른 PC에서도 레포만 클론하면 열리도록 로컬 절대 경로 없이 상대 경로로 연결됨
  - 하우스: `../../../ws/src/djshs2017/strawberry_sim/out/house_dev_1m_02.usd`
  - 매니퓰레이터: `../../../isaac_ws/isaacpjt/M0609/robot/m0609_rg2_cutter_d455.usd`
  - `NovaCarter`, `RSD455`: NVIDIA 공식 S3 URL 참조
- **환경 및 로봇 세팅**:
  - 베드(`Row_00 ~ Row_05`) 간격 **1.5배 확장** (통로 1 중심 `y = -2.6 m` 기준) + 딸기 `CutJoint` `localPos0` 동반 보정
  - `NovaCarter` (`/World/NovaCarter`): `(-0.6, -2.6, 0.0)` 배치
  - `M0609` (`/World/M0609`): `chassis_link` 상단(`z = 0.5543 m`)에 `root_joint`로 결합 (중첩 `ArticulationRootAPI` 제거로 `joint_1 ~ joint_6` 정상 구동)
  - `RealSense D455`: 그리퍼 아래(`translate=(0, -0.055, 0.05)`) 장착 + `-25°` 하향 틸트로 바로 앞 베드(`Row_01`)만 스캔
- **ROS 2 Bridge (`/World/ROS2_Bridge`)**:
  - `/cmd_vel` (`Twist`) → `BreakVector3` → `DifferentialController` → 바퀴 구동
  - `/odom`, `/tf` (`map` → `odom` → `base_link`)
  - `/camera/color/image_raw`, `/camera/depth/image_raw` (`640x480`)
  - `/joint_command` (`JointState`) → `IsaacArticulationController`

### 2) ROS 2 패키지 (`ros_ws/src/taewon/taewon_nav_vision/`)
- `taewon_nav_vision/zone_camera_bridge_node.py`:
  - `DEFAULT_SCAN_POSE_DEG = [90.0, -25.0, 95.0, 0.0, 20.0, 90.0]` (그리퍼 수평 + 넓은 면 상향 + 베드 충돌 회피)
- `launch/one_meter_test.launch.py`:
  - `tf_broadcaster` (`base_link -> m0609_base`, `z = 0.5543 m`), `zone_camera_bridge`, `strawberry_detector_node`, `nav2_patrol_node` 포함

### 3) 2D 지도 & 문서
- `ros_ws/src/taewon/navigation/world1.yaml`, `farm_navigation.png` (`image: farm_navigation.png` 경로 수정 완료)
- `ros_ws/src/taewon/taewon_nav_vision/docs/dev_log_02_isaac_sim_1m_test.md`

---

## 3. 검증 완료된 테스트 결과

| 항목 | 확인 결과 |
| --- | --- |
| `colcon build --packages-select taewon_nav_vision` | 빌드 성공 |
| `pytest -v` | **12 passed** (`test_tf_broadcaster` 2건 포함 전체 통과) |
| Isaac Sim 카메라 토픽 | `/camera/color/image_raw` (~42–43 Hz), `/camera/depth/image_raw` (~40–43 Hz) |
| TF 연결 (`tf_broadcaster`) | `base_link -> m0609_base` `Translation: [0.000, 0.000, 0.554]` 확인 |
| 1m 주행 · 탐지 · 정지 | 구역 감속(`0.50 → 0.25 m/s`), 완숙 딸기 확정(`5/5`) 및 정지 트리거 |
| 좌표 인계 & 주행 재개 | `/robot/world_pose` (`RELIABLE` + `TRANSIENT_LOCAL`) 및 `/nav/resume_patrol` (`success=True, message='주행 재개'`) |
| 맵 시각화 (`map_server` + `RViz2`) | `world1.yaml` (`farm_navigation.png`) + `TF` 지도 위 시각화 확인 |

---

## 4. 다른 컴퓨터에서 작업 세팅 및 실행 방법

### Step 1. 코드 내려받기 & 빌드
```bash
git clone https://github.com/munhyok/cobot3.git ~/cobot3-taewon
cd ~/cobot3-taewon
git checkout taewon_nav-vision
git pull origin taewon_nav-vision

cd ~/cobot3-taewon/ros_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select taewon_nav_vision
source install/setup.bash

# 단위/통합 테스트 확인 (12 passed)
cd ~/cobot3-taewon/ros_ws/src/taewon/taewon_nav_vision
pytest -v
```

### Step 2. Isaac Sim 실행 (터미널 1 — `ROS` 미소스 상태 필수)
> `source /opt/ros/jazzy/setup.bash`가 적용된 터미널에서는 Python 3.12 vs 3.11 충돌로 `rclpy`가 로드되지 않으므로, 반드시 **ROS를 source하지 않은 새 터미널**에서 실행하세요. (Isaac Sim 설치 경로와 `ROS_DOMAIN_ID`는 해당 PC 환경에 맞게 조정)

```bash
export ROS_DOMAIN_ID=123
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/home/$USER/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib
~/isaacsim/isaac-sim.sh
```
1. `File` → `Open` → `~/cobot3-taewon/ros_ws/src/taewon/sim_scene_1m.usd` 열기
2. 왼쪽 **Play(▶)** 누르기

### Step 3. (선택) 2D 맵 + RViz2 시각화 (터미널 2, 3)
```bash
# 터미널 2: 맵 서버 실행
source /opt/ros/jazzy/setup.bash
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:=$HOME/cobot3-taewon/ros_ws/src/taewon/navigation/world1.yaml
```
```bash
# 터미널 3: 맵 서버 활성화 + RViz2 실행
source /opt/ros/jazzy/setup.bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
ros2 launch nav2_bringup rviz_launch.py
```
- RViz `Displays` → `Map` → `Durability Policy`를 **`Transient Local`**로 설정하면 지도가 표시됩니다.

### Step 4. 1m 주행·스캔·탐지 노드 실행 (터미널 4 — 1개 터미널만 사용)
```bash
source /opt/ros/jazzy/setup.bash
source ~/cobot3-taewon/ros_ws/install/setup.bash
ros2 launch taewon_nav_vision one_meter_test.launch.py use_arm_scan_pose:=true
```

### Step 5. 정지 후 결과 확인 (터미널 5)
```bash
source /opt/ros/jazzy/setup.bash
source ~/cobot3-taewon/ros_ws/install/setup.bash
ros2 topic echo /robot/world_pose --qos-reliability reliable --qos-durability transient_local --once
ros2 service call /nav/resume_patrol std_srvs/srv/Trigger
```

---

## 5. 다음 작업 시 참고 / 주의사항
1. **Nav2 전체(`nav2_bringup`) 연동 시**: 현재 `sim_scene_1m.usd`의 `/World/ROS2_Bridge`에는 2D LiDAR(`/scan`) 퍼블리셔가 아직 없으므로, AMCL/Costmap 연동 전에 `/scan` 브릿지 추가가 필요합니다.
2. **Git 푸시 시 주의**: `git add .` 대신 수정한 파일만 명시적으로 `git add <파일경로>` 해서 로컬 시뮬레이션 출력물이나 빌드 폴더가 섞이지 않도록 합니다.
3. **현재 로컬 미푸시 파일**: 다른 PC에서 받기 전에 현재 PC에서 `world1.yaml`, `farm_navigation.png`, `docs/dev_log_02_*.md`, `docs/dev_log_03_*.md` 등을 `taewon_nav-vision` 브랜치에 커밋·푸시해 두면 바로 이어서 받을 수 있습니다.
