# 트러블슈팅: MiR250 + 아웃리거 및 4베드(1.30m 통로) 환경 구축 (2026-12-14)

> **문서 구분**: 트러블슈팅 (`troubleshooting`)  
> **발생·해결일**: 2026-12-14 ~ 2026-12-15  
> **관련 개발기록**: [개발기록 04](../dev_log/04_2026-12-14_dev_log.md)

## 1. 로봇팔 동작 시 차체 튐 및 정지 중 바퀴 구름
- **현상**: `M0609`이 스캔 자세를 전환하거나 움직일 때 하부 AMR(`NovaCarter`, `49.6 kg`)이 반작용으로 튀거나 바퀴가 미세하게 굴러 차체 위치/각도가 틀어짐.
- **원인**:
  1. 목표 각도를 단일 스텝으로 쏘아 순간 각가속도 반작용이 큼.
  2. `NovaCarter` 자체 중량이 가볍고, 정지(`cmd_vel = 0`) 중에도 바퀴 조인트가 외부 토크에 의해 구름.
- **해결**:
  1. `zone_camera_bridge_node.py`에 `Smoothstep(1.5 s, 30 Hz)` 관절 보간 적용.
  2. 하부 베이스를 **`MiR250(99.4 kg)`** 으로 교체하고, M0609을 상판 정중앙에 장착(`world/robot/mir250_m0609_mounted.usd`).
  3. 차체 4코너에 **전동 아웃리거(`PrismaticJoint`) + 고마찰 패드(`staticFriction=10.0, frictionCombineMode=max`)** 장착 및 `sim_bridge_node.py` `/cmd_vel` 연동 자동 전개(`-0.004 m`)/수납(`+0.055 m`) 구현.

---

## 2. 통로 확장(`1.30 m`) 후 Nav2 `Goal outside bounds` 및 시작 좌표 오차
- **현상**: `planner_server`가 `failed to plan from (-1.49, -2.60) to (-1.50, 1.92): "Goal Coordinates ... was outside bounds"` 오류로 즉시 안전 정지(`[301]`).
- **원인**:
  1. `longbed_mir250_test.usd` 내부 `/World/ROS2_Bridge/PublishMapTF`가 여전히 `(-1.5, -2.6, 0)`을 발행하고 있었음.
  2. 런치 기본 맵 `world1.yaml`이 `4 m × 4 m`(`y=[-4.975, -0.975]`) 범위여서 새 통로(`y=+1.92`, `x=5.85`)가 맵 경계를 벗어남.
- **해결**:
  1. `PublishMapTF`의 `inputs:translation`을 `(-1.5, 1.92, 0)`으로 수정.
  2. 4베드 전체 온실용 `maps/house_4bed_130cm.yaml`(`10.6 × 7.7 m`) 생성 및 런치 인자 연결.

---

## 3. `W = 1.30 m` 통로에서 딸기를 인식하지 않고 계속 주행
- **현상**: 작업 구역 진입 후에도 `strawberry_detector_node`가 정지 트리거를 발행하지 않음.
- **원인**: 통로 폭이 `~0.68 m → 1.30 m`로 넓어지며 베드까지 측면 거리가 `0.65 m`로 증가, 기존 전방 `60°` 대각선 조준 시 `r = hypot(x, y)`가 `r_safe_max_m(0.85 m)`을 초과해 `WorkspaceFilter`에서 전부 차단됨.
- **해결**:
  1. `zone_camera_bridge_node.py` 스캔 각도를 `±60° → ±78°`(측면 조준)로 보정.
  2. `config/robot_workspace.yaml`의 `r_safe_max_m`을 `0.85 → 1.05 m`로 상향(`1차 정지 트리거` 안정화).

---

## 4. USD 베드 이동 시 딸기 공중 잔류 및 `Row_04/05` 미제거
- **현상**: 베드(`Row_00~03`)를 Y축 이동하자 딸기가 기존 위치에 남거나, `Row_04/05`가 여전히 씬에 남아 있음.
- **원인**:
  1. 딸기 `CutJoint`의 `body0=[]`(월드 고정)이라 `localPos0` Y좌표가 그대로 유지됨.
  2. `Row_04/05`가 서브레이어에서 정의된 프림이라 루트 레이어 `RemovePrim`만으로는 다시 나타남.
- **해결**: 베드 이동량 `dy`만큼 모든 `CutJoint` `localPos0[1]`을 동반 이동하고, `Row_04/05`는 `SetActive(False)`로 비활성화.

---

## 5. 중간 통로 생략 시 베드 양면 수확 누락
- **현상**: 2개 통로만 주행하고 중간 통로(`y = 0.00`)를 건너뛰면 베드 2 윗면·베드 3 아랫면 수확 불가.
- **해결**: 3개 통로(`y = +1.92 → 0.00 → -1.92`) 전체 S자 순회로 변경하고, 통로가 없는 베드 1(`Row_00 -Y`)·베드 4(`Row_03 +Y`) 외곽 딸기는 비활성화.
---

## 6. 수확 후 주행 재개 시 동일 지점 재정지 & 웨이포인트 초기화
- **현상**: 수확 완료 후 `/nav/resume_patrol`을 호출하면 이미 지난 Waypoint부터 재주행하거나, 직전 수확 지점의 잔여 탐지로 즉시 재정지함.
- **해결**:
  1. `nav2_patrol_node.py`: 통과 완료 Waypoint를 건너뛰고 다음 미방문 Waypoint부터 `NavigateThroughPoses` 재개.
  2. `strawberry_detector_node.py`: 주행 재개 후 `0.30 m` 이동 전까지 1차 탐지 정지 트리거 비활성화(쿨다운).

---

## 7. 제자리 양면 스캔 전환 중 `zone_camera_bridge_node` 팔 자세 덮어쓰기
- **현상**: 한쪽(`+78°`) 수확 후 반대편(`-78°`) 스캔·수확 중 `zone_camera_bridge_node`가 기존 좌측 `Scan Pose` 명령을 다시 발행할 위험.
- **해결**: `arm/switch_to_right_scan` 호출 시 팔 잠금(lock) 처리, `arm/restore_left_scan` 호출 시 잠금 해제 및 복귀.

---

## 8. 코드 스타일(`ament_flake8`) 및 `git pull` 후 `install/` 미반영 테스트 실패
- **현상**: `ament_flake8` 99자 제한 초과 또는 `git pull` 직후 재빌드 전 `pytest` 실행 시 구버전 `install/` 참조로 실패(`60.0°` vs `78.0°`).
- **해결**: 99자 이내 줄바꿈 유지 및 `colcon build --packages-select taewon_nav_vision && source install/setup.bash` 후 `pytest` 재실행.
