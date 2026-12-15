# 금일 작업 정리 및 발표자료 (2026-12-14)

> **문서 구분**: 발표자료 (`presentation`)  
> **발표 기준일**: 2026-12-14  
> **관련 개발기록**: [개발기록 04](../dev_log/04_2026-12-14_dev_log.md)

> **담당 파트**: 1~5단계 (주행·구역 제어·사전 스캔·1차 원거리 탐지·시뮬레이션 로봇/환경 구성)  
> **브랜치**: `taewon_nav-vision` (`develop` 최신 동기화 반영)

---

## 1. 금일 주요 작업 내용

### 1) 주행·구역·양면 스캔 고도화 (`taewon_nav_vision`)
- **남은 Waypoint 재개 & 쿨다운** (`nav2_patrol_node.py`, `strawberry_detector_node.py`):
  - `/nav/resume_patrol` 호출 시 이미 통과한 Waypoint를 건너뛰고 다음 미방문 Waypoint부터 `NavigateThroughPoses` 재개
  - 주행 재개 후 `0.30 m` 쿨다운 적용으로 정지 위치에서 중복 정지 방지
- **제자리 양면 순차 스캔 & 잠금(Lock)** (`zone_camera_bridge_node.py`):
  - `WP_ALIGN` 구역 진입 전 사전 정렬 및 `Scan Pose` 전환
  - `arm/switch_to_right_scan` · `arm/restore_left_scan` 서비스 추가 (`Home 0°` 경유 회전 및 수확 중 팔 덮어쓰기 잠금)
  - `Smoothstep` 관절 보간(`1.5 s`, `30 Hz`) 적용으로 팔 회전 시 차체 반작용 최소화

### 2) AMR 베이스 교체 (`NovaCarter → MiR250`) & 4점 전동 아웃리거 장착
- **결합 로봇 USD 구축** (`world/robot/mir250_m0609_mounted.usd`):
  - 하부 AMR을 `NovaCarter(49.6 kg)`에서 **`MiR250(99.4 kg, 0.80 × 0.58 m)`** 으로 교체하고, 상판 정중앙(`x=0.0, z=0.5543 m`)에 페데스탈 마운트로 `M0609` 고정
  - 차체 4코너(`x=±0.34, y=±0.25`)에 **전동 아웃리거(`PrismaticJoint`) + 고마찰 고무 패드(`staticFriction=10.0, dynamicFriction=8.0, frictionCombineMode=max`)** 장착
- **자동 전개·수납 & Nav2 풋프린트 동기화** (`sim_bridge_node.py`, `nav2_params.yaml`):
  - `/cmd_vel` 구독으로 주행 시 아웃리거 수납(`+0.055 m`), 정지(`0.20 s` 이후) 시 자동 전개(`-0.004 m`)
  - `nav2_params.yaml` 풋프린트를 MiR250 대칭 규격(`[[0.40, 0.29], [0.40, -0.29], [-0.40, -0.29], [-0.40, 0.29]]`)으로 수정

### 3) 4베드 · `W = 1.30 m` 3통로 전체 S자 순회 환경 & RViz 구축
- **5m 4베드 테스트 씬** (`world/taewon_part_test/longbed_mir250_test.usd`):
  - `Row_00~03` 4개 베드 배치(중심간 간격 `1.92 m`, 순 통로 폭 **`W ≈ 1.30 m`**), `Row_04~05` 비활성화
  - 통로로만 작업하므로 **베드 1(`Row_00`)·베드 4(`Row_03`) 외곽 벽면 딸기 제거**(유효 `CutJoint` `820개`)
- **3통로 S자 순회 설정 & RViz** (`taewon_nav_vision`):
  - `통로 1 (y=+1.92, +X)` → `동측 선회` → `통로 2 (y=0.00, -X)` → `서측 선회` → `통로 3 (y=-1.92, +X)`
  - [house_4bed_130cm.yaml](../../maps/house_4bed_130cm.yaml), [zones_4bed_130cm.yaml](../../config/zones_4bed_130cm.yaml), [nav_waypoints_4bed_130cm.yaml](../../config/nav_waypoints_4bed_130cm.yaml) 추가
  - [nav2_patrol.rviz](../../rviz/nav2_patrol.rviz) 및 `nav2_patrol.launch.py` `use_rviz:=true` 연동

---

## 2. 주요 트러블슈팅

| 번호 | 문제 현상 | 원인 | 해결 방법 |
|---|---|---|---|
| **1** | 로봇팔(`M0609`) 동작 시 차체가 튀거나 바퀴가 미세하게 굴러 좌표 오차 발생 | `NovaCarter` 경량(`49.6 kg`)·단일 각도 명령 반작용 + 정지 중 바퀴 구름 | ① `Smoothstep(1.5s)` 보간 적용<br>② `MiR250(99.4 kg)` 정중앙 마운트 교체<br>③ **4점 전동 아웃리거**(`staticFriction=10.0`) 장착 및 `/cmd_vel` 자동 전개/수납 |
| **2** | 4베드 `W=1.30 m` 확장 후 Nav2 `Goal outside bounds` 및 시작 위치 `(-1.49, -2.60)` 오차 | `world1.yaml(4×4 m)` 맵 경계 초과 + `ROS2_Bridge/PublishMapTF`가 기존 `(-1.5, -2.6, 0)` 발행 | `house_4bed_130cm.yaml(10.6×7.7 m)` 생성 및 `PublishMapTF`를 `(-1.5, 1.92, 0)`으로 동기화 |
| **3** | 통로 폭 확대(`1.30 m`) 후 딸기를 인식하지 않고 계속 주행 | 베드 거리 증가(`0.34→0.65 m`) + 전방 `60°` 대각선 조준으로 `r > r_safe_max_m(0.85 m)` 초과 탈락 | `scan_pose_deg`를 `±78°`(측면)로 보정하고 `r_safe_max_m`을 `1.05 m`로 상향 |
| **4** | USD 베드 이동 시 딸기가 공중에 남거나 `Row_04/05`가 잔류 | `CutJoint` `body0=[]` 월드 좌표 고정 + 서브레이어 프림 `RemovePrim` 복원 | `CutJoint` `localPos0` Y좌표 동반 이동 + `SetActive(False)` 적용 |
| **5** | 2통로만 주행 시 중간 통로 양면(베드 2·3 내측) 수확 누락 | 중간 통로 생략 구조 | 3개 통로 전체 S자 순회(`y=+1.92 → 0.00 → -1.92`)로 변경, 베드 1·4 외곽 딸기 제거 |

---

## 3. 검증 결과
- `colcon build --packages-select taewon_nav_vision`: 성공 (`0.67s`)
- `pytest -v src/taewon/taewon_nav_vision` (`ROS_DOMAIN_ID=99`): **`17 passed in 4.55s`**
- `ament_flake8 src/taewon/taewon_nav_vision`: **`18 files checked, No problems found`**
- Isaac Sim `sim_bridge_node.py` (`longbed_mir250_test.usd`):
  - `Articulation prim: /World/MiR250`, `M0609 관절 인덱스: [5, 4, 2, 0, 1, 3], finger_idx=16, outrigger_indices=[12, 13, 14, 15]`, `CutJoint: 820개`
- 실주행·선회 확인: 통로 끝 S자 베드 선회(충돌 없음), 아웃리거 정지 고정·주행 수납, RViz 시각화 동작 확인 (시연 영상: `베드간선회_10_25s.webm`, `mir250_아웃리거 고정영상.webm`)

---

## 4. 발표자료 구성안 (슬라이드 요약)

### Slide 1. 금일 목표 및 핵심 개선 방향
- **목표**: 1~5단계(주행·구역·양면 스캔·원거리 탐지) 고도화 및 팔 동작 시 차체 흔들림 근본 해결
- **핵심 전략**: `NovaCarter → MiR250` 베이스 교체 + **4점 전동 아웃리거** 도입 + **`W=1.30 m` 4베드 3통로 S자 순회** 체계 구축

### Slide 2. 로봇 하드웨어·물리 안정화 (`MiR250 + 아웃리거`)
- **문제**: 팔 회전 반작용으로 차체 튐·바퀴 구름 발생 → 수확 정밀 좌표 틀어짐
- **해결**:
  - `MiR250(99.4 kg)` 정중앙에 `M0609` 페데스탈 마운트 결합
  - 4코너 전동 아웃리거(`PrismaticJoint`, 고무 패드 마찰 `10.0`, `combine=max`) 장착
  - `/cmd_vel` 연동으로 **주행 시 수납(`+5.5 cm`) / 정지 시 자동 전개(`-0.4 cm`)** → 작업 중 차체 완전 고정

### Slide 3. `W = 1.30 m` 4베드 3통로 S자 순회 & 양면 스캔
- **통로 설계**: 베드 중심간 `1.92 m` → 순 통로 폭 `W ≈ 1.30 m` (MiR250 `0.58 m` + 양측 여유 확보)
- **3통로 S자 완주**: `통로 1(+1.92, +X)` → `선회` → `통로 2(0.00, -X)` → `선회` → `통로 3(-1.92, +X)` (베드 1~4 마주보는 모든 면 100% 커버)
- **탐지·스캔 튜닝**: `±78°` 측면 스캔 + `r_safe_max_m=1.05 m` + `Smoothstep(1.5s)` 보간 + `0.30 m` 재주행 쿨다운

### Slide 4. 트러블슈팅 & 검증 결과
- **주요 해결**: `PublishMapTF`/전체 맵 정합, `CutJoint` 좌표 동기화, `WP` S자 선회 충돌 회피(`footprint 0.80×0.58 m`)
- **검증**: 단위·연동 테스트 `17/17 passed`, `ament_flake8` 0건, Isaac Sim 실주행·S자 선회·아웃리거 고정 및 RViz 시각화 확인 완료
