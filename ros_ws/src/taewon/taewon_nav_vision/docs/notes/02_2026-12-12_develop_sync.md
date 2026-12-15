# 프로젝트 최신화 및 GPU 노트북 인계 요약 (2026-12-12)

> **문서 구분**: 특이사항 (`notes`)  
> **작성일**: 2026-12-12  
> **관련 개발기록**: [개발기록 02](../dev_log/02_2026-12-12_dev_log.md)

- **기준 Git 브랜치**: `develop` (`0313ce4`, PR #13·#14·#16·#18 병합 완료)
- **목적**: 코딩 PC ↔ GPU 노트북 간 작업 동기화 및 팀원 진행상황·변경사항 공유
- **노션 확인 상태**: 요청된 노션 페이지(`430525d9...` / `433525d9...`)는 Notion MCP 연동 권한이 없어(`object_not_found`) 직접 조회하지 못함. 노션에만 적힌 최신 협의사항이 있다면 GPU 노트북 또는 여기에 별도 붙여넣어 병합 필요.

---

## 1. GitHub `develop` 최신 진행상황 (파트별 요약)

### 1) 태원 파트 (1~5단계: 주행 · 구역 · 1차 탐지 · 정지 인계 · TF)
- **패키지**: `ros_ws/src/taewon/taewon_nav_vision/` (PR #13으로 `develop` 병합 완료)
- **구현 완료**:
  - `tf_broadcaster_node.py` (`/tf_static`: `base_link → m0609_base`, `z = 0.5543 m`)
  - `zone_camera_bridge_node.py` (TF2 우선 + `/odom` 폴백, 1m 구역 감속 `0.50 → 0.25 m/s`, `Scan Pose`)
  - `strawberry_detector_node.py` (RGB + Depth + TF2 + `WorkspaceFilter` + `K-of-N 3/5`)
  - `nav2_patrol_node.py` (정지 `|v| < 0.005 m/s` → `/robot/world_pose` Transient Local, `/nav/resume_patrol` 서비스, `302` 자동 복구)
  - 1m 시뮬레이션 씬(`ros_ws/src/taewon/sim_scene_1m.usd`) 및 맵(`ros_ws/src/taewon/navigation/world1.yaml`, `farm_navigation.png`)
- **태원 파트 인터페이스 변경 없음**: `/robot/world_pose` (`PoseStamped`, `map`, Reliable + Transient Local) 및 `/nav/resume_patrol` (`std_srvs/Trigger`) 그대로 유지 (`docs/flowchart/check.md`).

### 2) 호태식 파트 (6~7단계: 상세 탐지 · 파지점 산출)
- **주요 변경 (PR #14)**:
  - **서비스 명세 변경**: 기존 `GetStemPose` (`/vision/get_stem_pose`, `PoseStamped[]`) → **`GetGraspPoint` (`/vision/get_grasp_point`, `geometry_msgs/PointStamped[] grasp_points`, `frame_id='m0609_base'`)** (`ros_ws/src/Hoteasik/strawberry_msgs/srv/GetGraspPoint.srv`)
  - `ros_ws/src/Hoteasik/perception/grasp_point_detector.py`, `grasp.py` 구현
  - `ros_ws/src/Hoteasik/ml/` (LSNet-HWD 기반 YOLOv8s-pose 학습·평가·export 파이프라인 및 `models/best.pt`)
  - `ros_ws/src/Hoteasik/isaac/strawberry_view_world.py` (단독 시뮬레이션 테스트 환경)

### 3) 문혁 파트 (8~10단계: 접근 · 파지 · 절단 · 백엔드 DB)
- **주요 변경 (PR #16)**:
  - **커스텀 그리퍼·커터 URDF/USD 추가**: `isaac_ws/isaacpjt/M0609/robot/`에 스펀지·니퍼 개조 모델(`m0609_rg2_cutter_sponge_prismatic_nipper.usd` / `.urdf`, `blade.py`, `nipper_tip.py`) 및 `rsd455/` 에셋 추가
  - **백엔드(`backend/`, `docker-compose.yml`)**: MongoDB 7 (`rs0` Replica Set, 포트 `27017`) + FastAPI 게이트웨이 (`strawberry_robot` DB 27개 컬렉션) 구현 완료
  - *(참고)* `ros_ws/src/munhyok/` 아래 ROS 2 오케스트레이터(`ros_main_node.py`)·모션 노드는 아직 미병합 상태

### 4) 민관 파트 (11~12단계: 상자 적재 · 시뮬레이션)
- **주요 변경 (PR #18)**:
  - `ws/src/djshs2017/strawberry_crate/` (상자 높이맵 적재 패키지, `pytest 154 passed`, `fastdds_large_images.xml`) 추가
  - `docs/flowchart/isaac_pc_handoff_prompt.md`, `crate_height_map_camera_design.md`, `crate_height_map_code_summary.md` 추가
  - `ros_ws/src/djshs2017/strawberry_sim/` (`build_scene.py`, `farm_layout.py`, `strawberry_mesh.py` 등) 업데이트

### 5) 공통 문서
- `docs/flowchart/check.md`: 통합 명세 v3 기준 0~12단계 + DB + 학습 + 성능 평가 전체 체크리스트 추가

---

## 2. 태원 파트 통합 시 주의·확인할 변경사항

1. **커스텀 M0609 에셋 확인**:
   - 문혁 파트가 `m0609_rg2_cutter_sponge_prismatic_nipper.usd`를 새로 올렸으므로, 추후 1차 통합 씬에서는 기존 `m0609_rg2_cutter_d455.usd` 대신 개조된 커터·스펀지 모델 교체 여부를 팀원과 맞춰야 함.
2. **대용량 이미지 Fast DDS 프로필 (`fastdds_large_images.xml`)**:
   - 민관 파트 트러블슈팅에 따르면 Isaac Sim ↔ ROS 2 간 영상이 0 Hz로 막힐 경우 `FASTRTPS_DEFAULT_PROFILES_FILE` 설정이 필요할 수 있음.
3. **6~7단계 인계 확인**:
   - 태원 파트의 `/robot/world_pose` → 호태식 파트(`GetGraspPoint`) → 문혁 파트(`ros_main_node.py`) 연결 시 `frame_id='map'` 및 `base_link → m0609_base` TF(`z = 0.5543 m`)가 정상 조회되는지 확인.

---

## 3. GPU 노트북에서 동기화 및 실행 방법

```bash
# 1. 최신 develop 내려받기
cd ~/cobot3
git checkout develop
git pull origin develop

# 2. 태원 패키지 빌드 & 검증
cd ~/cobot3/ros_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select taewon_nav_vision
source install/setup.bash

# 3. 단위/통합 테스트 (12 passed 확인)
cd ~/cobot3/ros_ws/src/taewon/taewon_nav_vision
pytest -v
```

### GPU 노트북 Isaac Sim + TF 실물 테스트 (오늘 우선 확인)
1. **터미널 1 (Isaac Sim — `ROS` 미소스)**:
   ```bash
   export ROS_DISTRO=jazzy
   export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
   export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/home/rokey/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib
   ~/isaacsim/isaac-sim.sh
   ```
   - `ros_ws/src/taewon/sim_scene_1m.usd` 열기 → **Play(▶)**
2. **터미널 2 (`taewon_nav_vision`)**:
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/cobot3/ros_ws/install/setup.bash
   ros2 launch taewon_nav_vision one_meter_test.launch.py use_arm_scan_pose:=true
   ```
3. **터미널 3 (TF 연결 & 좌표 인계 확인)**:
   ```bash
   source /opt/ros/jazzy/setup.bash
   ros2 run tf2_ros tf2_echo base_link m0609_base
   ros2 topic echo /robot/world_pose --qos-durability transient_local --once
   ```
