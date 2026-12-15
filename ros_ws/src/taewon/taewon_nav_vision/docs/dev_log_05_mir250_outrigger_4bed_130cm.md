# 개발 로그 05: MiR250 + 4점 아웃리거 및 4베드(1.30m 통로) 3통로 S자 순회 구축

> **작성일**: 2026-12-14  
> **브랜치**: `taewon_nav-vision`  
> **담당 범위**: 1~5단계 (Nav2 주행, 구역 제어, 사전 스캔, 1차 원거리 탐지, Isaac Sim 로봇·환경)

---

## 1. 작업 목표
1. 1~5파트 고도화(남은 Waypoint 재개, 재정지 방지 쿨다운, `WP_ALIGN` 사전 정렬, `Home(0°)` 경유 제자리 양면 스캔·잠금) 적용
2. `M0609` 로봇팔 동작 시 하부 AMR(`NovaCarter`)의 반작용 튐·바퀴 구름 문제 근본 해결
3. `W = 1.30 m` 4베드 환경 및 3개 통로 전체 S자 순회 · RViz 시각화 구축

---

## 2. 구현 내용

### 2.1 주행·구역·양면 스캔 고도화 (`taewon_nav_vision`)
- **남은 Waypoint 재개 & `0.30 m` 쿨다운** (`nav2_patrol_node.py`, `strawberry_detector_node.py`):
  - `/nav/resume_patrol` 수신 시 통과 완료 Waypoint를 건너뛰고 다음 미방문 Waypoint부터 `NavigateThroughPoses` 재개
  - 주행 재개 후 `0.30 m` 이동 전까지 1차 탐지 정지 트리거를 비활성화해 동일 지점 중복 정지 방지
- **제자리 양면 순차 스캔 & 잠금** (`zone_camera_bridge_node.py`):
  - `arm/switch_to_right_scan` (`Home 0° → 우측 -78°`, 팔 잠금)
  - `arm/restore_left_scan` (`Home 0° → 좌측 +78°`, 잠금 해제)
  - `Smoothstep` 관절 궤적 보간(`arm_ramp_duration_sec=1.5 s`, `arm_ramp_rate_hz=30.0 Hz`) 적용

### 2.2 AMR 교체(`MiR250`) + 4점 전동 아웃리거
- **결합 로봇 USD** (`world/robot/mir250_m0609_mounted.usd`):
  - `NovaCarter(49.6 kg)` → **`MiR250(99.4 kg, 0.80 × 0.58 m)`** 상판 정중앙(`x=0.0, z=0.5543 m`) 페데스탈 마운트
  - 4코너(`x=±0.34, y=±0.25`) 전동 아웃리거(`outrigger_FL/FR/RL/RR_joint`, `PrismaticJoint`) + 고마찰 고무 패드(`staticFriction=10.0, dynamicFriction=8.0, frictionCombineMode=max`) 장착
- **자동 전개·수납 제어** (`isaac_ws/isaacpjt/taewon/sim_bridge_node.py`):
  - `/World/MiR250` 및 `/World/NovaCarter/chassis_link` 자동 감지
  - `/cmd_vel` 구독: 주행 시 수납(`+0.055 m`), 정지 후 `0.20 s` 경과 시 자동 전개(`-0.004 m`)
- **Nav2 풋프린트 동기화** (`config/nav2_params.yaml`):
  - `footprint: '[[0.40, 0.29], [0.40, -0.29], [-0.40, -0.29], [-0.40, 0.29]]'`

### 2.3 4베드 · `W = 1.30 m` 3통로 S자 순회 환경 & RViz
- **테스트 씬** (`world/taewon_part_test/longbed_mir250_test.usd`):
  - `Row_00~03` 4개 베드 배치(중심간 `1.92 m`, 순 통로 폭 `W ≈ 1.30 m`), `Row_04~05` 비활성화
  - 외곽 벽면(`Row_00 -Y`, `Row_03 +Y`) 딸기 비활성화(유효 `CutJoint` `820개`)
  - `ROS2_Bridge/PublishMapTF` 시작 좌표 `(-1.5, 1.92, 0)` 동기화
- **설정 및 RViz**:
  - 맵: `maps/house_4bed_130cm.yaml`, `maps/house_4bed_130cm.png` (`10.6 × 7.7 m`)
  - 구역/경로: `config/zones_4bed_130cm.yaml`, `config/nav_waypoints_4bed_130cm.yaml` (`통로 1 y=+1.92 → 통로 2 y=0.00 → 통로 3 y=-1.92`)
  - 탐지 범위: `robot_workspace.yaml` `r_safe_max_m: 1.05 m`
  - RViz: `rviz/nav2_patrol.rviz` 및 `nav2_patrol.launch.py` `use_rviz:=true` 옵션 추가

---

## 3. 실행 명령어
```bash
# 터미널 1 (Isaac Sim)
ready --scene world/taewon_part_test/longbed_mir250_test.usd

# 터미널 2 (ROS 2 + RViz)
source /opt/ros/jazzy/setup.bash && source ~/cobot3-taewon/ros_ws/install/setup.bash
ros2 launch taewon_nav_vision nav2_patrol.launch.py \
  use_rviz:=true \
  map:=$(ros2 pkg prefix taewon_nav_vision)/share/taewon_nav_vision/maps/house_4bed_130cm.yaml \
  zones_yaml:=$(ros2 pkg prefix taewon_nav_vision)/share/taewon_nav_vision/config/zones_4bed_130cm.yaml \
  waypoints_yaml:=$(ros2 pkg prefix taewon_nav_vision)/share/taewon_nav_vision/config/nav_waypoints_4bed_130cm.yaml
```
