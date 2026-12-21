# 1~10단계 딸기 수확 로봇 1차 통합 작업 정리 (작업내용 · 트러블슈팅 · 발표자료)

- **작성일**: 2026-12-13
- **브랜치**: `integration1` (기반: `taewon_nav-vision`)
- **대상 환경**: Isaac Sim 5.1 + ROS 2 Jazzy (`cobot3-taewon`)

---

## 1. 작업 내용 요약

### 1-1. 전체 파이프라인 구성 (1~10단계)
1. **1~6단계 (주행 및 1차 원거리 탐지 — `taewon_nav_vision`)**
   - `nav2_patrol_node`: Nav2 `NavigateThroughPoses` 기반 통로 주행, 완숙 딸기 확정 시 주행 정지 및 `/robot/world_pose` 발행, `/nav/resume_patrol` 수신 시 주행 재개.
   - `zone_camera_bridge_node`: 구역(`zones_1m_test.yaml`) 진입 시 저속(`0.25 m/s`) 전환 및 M0609 `Scan Pose`(`joint_5` 포함) 전환.
   - `strawberry_detector_node`: 원거리 완숙 딸기 확정(`5/5`) 시 정지 트리거 발행.
2. **7단계 (정밀 파지점 탐지 — `Hoteasik/perception/grasp_point_detector.py`)**
   - `/home/rokey/strawberry_ml/.venv` (`--system-site-packages`, `ultralytics` + CUDA) 환경 구성.
   - RGB + Depth + CameraInfo 동기화 및 YOLO Pose 기반 꼭지/줄기 중간 파지점 산출, `camera_color_optical_frame -> m0609_base` TF2 변환 후 `/vision/get_grasp_point` 서비스 제공.
3. **8~10단계 (매니퓰레이터 수확 제어 — `strawberry_harvest`)**
   - `robot_control_adapter`: `/adapter/arm_joint_target` 및 `/adapter/gripper_joint_target`을 `/joint_command`로 단일 중재 발행(60 Hz).
   - `strawberry_motion_node`: `HarvestStem` 액션 수행 (`Pre-approach` → `Straight-line approach` → `GripCutShake` → `Retreat 8 cm`).
   - `gripper_cutter_ctrl`: `Stage 1 Pre-grasp (1.060 rad)` → `Stage 2 Shear Cut (1.165 rad)`.
4. **통합 오케스트레이터 (`strawberry_integration`)**
   - `harvest_coordinator_node`: `/robot/world_pose` 수신 → `/vision/get_grasp_point` 호출 → 탐지된 다중 딸기 순차 수확(`HarvestStem`) → `/nav/resume_patrol` 호출.

### 1-2. 주요 수정 및 산출물
| 구분 | 파일 | 변경 내용 |
| --- | --- | --- |
| 씬 USD | `world/1m_test_integration1.usd` | 1차 통합 전용 USD 생성, `PublishCameraInfo` 추가, RGB/Depth/CameraInfo `useSystemTime = True` 설정, `/World/M0609`를 커스텀 뾰족 니퍼 그리퍼(`m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd`)로 교체 |
| 시뮬레이터 브리지 | `isaac_ws/isaacpjt/taewon/sim_bridge_node.py` | `--scene` 인자 추가(기본 `world/1m_test_integration1.usd`), `m0609_base -> camera_color_optical_frame` 동적 TF(`USD_TO_OPTICAL` 적용) 발행, `/joint_states` 발행 추가 |
| 통합 런치 | `ros_ws/src/integration/strawberry_integration/launch/harvest_1_to_10.launch.py` | `min_ripeness` 기본값 `0.8 -> 0.5` 조정, `strawberry_harvest` 노드 및 `harvest_coordinator`에 `use_sim_time` 런치 인자(`false`) 일괄 오버라이드 |
| 작업반경 설정 | `ros_ws/src/taewon/taewon_nav_vision/config/robot_workspace.yaml` | `r_safe_max_m: 0.72 -> 0.85` 상향 (`test_workspace_filter.py` 갱신) |

---

## 2. 트러블슈팅 (Troubleshooting)

| # | 증상 | 원인 | 해결 |
| --- | --- | --- | --- |
| 1 | `grasp_point_detector`가 `CAPTURE_FAILED` 또는 `TF camera_color_optical_frame -> m0609_base 없음` 반환 | ① USD 내 `PublishCameraInfo` 누락 및 RGB/Depth의 `useSystemTime` 미설정으로 과거 시뮬레이션 시간(`50.x s`) 발행 ② `m0609_base -> camera_color_optical_frame` 동적 TF 부재 | `1m_test.usd` / `1m_test_integration1.usd`에 `PublishCameraInfo` 추가 및 `useSystemTime = True` 적용, `sim_bridge_node.py`에 동적 TF 발행 추가 |
| 2 | 7단계가 `NO_TARGET` 반환 후 수확 없이 주행 재개 | ① `harvest_1_to_10.launch.py` 기본 `min_ripeness = 0.80` 대비 실제 추론 신뢰도(`0.50~0.79`)가 낮음 ② `robot_workspace.yaml`의 `r_safe_max_m = 0.72 m`보다 실제 베드 딸기 거리(`0.74~0.83 m`)가 멈 | `min_ripeness` 기본값을 `0.5`로, `r_safe_max_m`을 `0.85 m`로 조정 |
| 3 | `HarvestStem`이 `NO_JOINT_STATES`로 즉시 실패 | `sim_bridge_node.py`에서 `/joint_states` 토픽을 발행하지 않아 `strawberry_motion_node`와 `robot_control_adapter`가 현재 관절각을 수신하지 못함 | `sim_bridge_node.py`에 `JointState`(`/joint_states`) 매 스텝 발행 추가 |
| 4 | `[Harvest] Moving to Pre-approach` 로그 출력 후 18초 이상 무한 정지 | `harvest_params.yaml`에 `use_sim_time: true`가 설정되어 있으나 현재 통합 씬이 `/clock`을 발행하지 않아 `strawberry_motion_node._sleep_sim()`과 `robot_control_adapter` 타이머의 ROS 시계가 `0`에서 정지 | `harvest_1_to_10.launch.py`에서 모든 노드에 런치 인자 `use_sim_time`(`false`)을 덮어쓰도록 수정 → `Pre-approach` → `Approach` → `GripCutShake` → `Retreat`까지 `success=True` (`8.01s`, `8.31s`) 달성 |
| 5 | 그리퍼가 딸기보다 약 5 cm 뒤 허공에서 절단 모션 수행 | `m0609_kinematics.py`의 `_TCP_OFFSET_Z = 0.244 m`는 긴 팁의 커스텀 그리퍼(`sponge_prismatic_nipper`) 기준이나, 씬에는 짧은 일반 그리퍼(`m0609_rg2_cutter_d455.usd`)가 연결되어 있었음 | `1m_test_integration1.usd`의 `/World/M0609`를 `m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd`로 교체 |
| 6 | (진행 중 / 잔여 과제) 커팅 모션 완료 후 시뮬레이션 상 딸기가 실제로 잘려 떨어지지 않음 | 단독 테스트(`harvest_test`)는 `StrawberryRig`의 `dynamic_split`으로 절단 각도(`>= 1.130 rad`) 시 줄기를 실시간 분리하지만, 현재 통합 씬의 베드 딸기는 정적 에셋이며 `sim_bridge_node.py`에 물리 분리/절단 이벤트 핸들러가 아직 미연결 상태 | 향후 `sim_bridge_node.py`에 절단 각도 감지 시 딸기 분리/낙하 또는 `StrawberryRig` 연동 추가 필요 |

---

## 3. 발표자료용 정리 (슬라이드 초안)

### Slide 1. 1차 통합 아키텍처 (1~10단계 End-to-End)
- **목표**: 자율주행(Nav2) + 원거리 비전 탐지 + 정밀 RGB-D 파지점 추정 + 6축 매니퓰레이터 수확 제어의 단일 런치 통합
- **핵심 구성**:
  - **주행/구역 제어 (`taewon_nav_vision`)**: Nav2 통로 주행, 작업구역 감속(`0.50 → 0.25 m/s`), `Scan Pose` 자동 전환, 완숙 딸기 정지 트리거
  - **정밀 비전 (`Hoteasik`)**: YOLO Pose + Depth 역투영 + TF2(`camera_color_optical_frame → m0609_base`) 기반 3D 파지점 서비스
  - **수확 제어 (`strawberry_harvest`)**: IK 직선 접근(`Pre-approach → Approach`) + 2단계 파지/절단(`Pre-grasp 1.06 rad → Shear Cut 1.165 rad`) + 후퇴(`Retreat`)
  - **통합 오케스트레이터 (`strawberry_integration`)**: `/robot/world_pose` → `/vision/get_grasp_point` → 순차 수확(`HarvestStem`) → `/nav/resume_patrol`

### Slide 2. 주요 통합 이슈 및 해결 (Problem & Solution)
1. **시뮬레이션·ROS2 시간/TF 정합**:
   - `PublishCameraInfo` 추가, `useSystemTime` 통일, 동적 카메라 TF(`USD_TO_OPTICAL` 변환) 및 `/joint_states` 브리지 구축
   - `harvest_params.yaml`의 `use_sim_time: true` 충돌을 런치 레벨 오버라이드로 해결 → **제어 정지(Hang) 해소**
2. **작업반경·신뢰도·그리퍼 TCP 정합**:
   - 실제 베드 거리(`0.74~0.83 m`)에 맞춘 `r_safe_max_m: 0.85 m` 확장 및 `min_ripeness: 0.50` 튜닝
   - IK `_TCP_OFFSET_Z = 0.244 m`와 일치하는 커스텀 뾰족 니퍼 그리퍼(`sponge_prismatic_nipper`) 씬 적용

### Slide 3. 1차 통합 검증 결과 및 향후 계획
- **검증 결과**:
  - 단위 테스트: `strawberry_integration` (`1 passed`), `taewon_nav_vision` workspace 필터 (`13 passed`)
  - 실 시뮬레이션(`1m_test_integration1.usd`): 통로 주행 → 완숙 딸기 탐지 정지 → 정밀 파지점 수신 → 2연속 `HarvestStem` 모션 완료(`success=True`, 각 `8.01s`, `8.31s`) 확인
- **향후 계획 (Next Step)**:
  - `sim_bridge_node.py`에 절단 트리거(`finger_joint >= 1.130 rad`) 연동 줄기 분리/낙하 물리 이벤트 구현
  - `grasp_z_offset_m` 미세 튜닝 및 수확 후 바구니 이송(`PlaceBerry`)·주행 재개(`2-A`) 전체 루프 완성
