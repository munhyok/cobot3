# 최종 통합 고도화 설계 구상 (대형 온실 · 양면 작업 · 편대 협업)

- **작성일**: 2026-12-14 (v2 보완)
- **기준 브랜치 / 패키지**: `taewon_nav-vision` / `taewon_nav_vision`, `strawberry_integration`
- **목적**: 1차 통합(1~12단계 1m 단구간 완주) 이후, **진입 정렬 · 제자리 양면 순차 작업 · 대형 온실 확장**을 위한 고도화 설계 및 적재 로봇 협업 기준 정리

---

## 1. 우선순위별 고도화 로드맵

### 1순위 — 주행·스캔·양면 작업 루프 안정화 (태원 파트 핵심)
1. **구역 진입 전 정렬 Waypoint(`WP_ALIGN`) + `Scan Pose` 사전 전환**
   - 구역(`x1`) 진입 직전(`0.5~0.8 m` 앞)에 통로 중심(`y_center`)·방향(`yaw`)을 맞추는 **사전 정렬 Waypoint**를 배치한다.
   - `zone_camera_bridge_node`의 `arm_pre_scan_margin_m(0.8 m)`를 활용해 진입 전에 미리 팔을 `Scan Pose`로 전환해 두고, 구역 경계 통과 즉시 흔들림 없이 1차 탐지를 시작한다.
   - **안전 조건**: 통로 끝 베드 선회(회전) 구간과는 마진이 겹치지 않도록 선회 완료 후 직진 정렬 지점부터 활성화한다.

2. **제자리 양면 순차 스캔·수확 방식 (이동 최소화)**
   - **기존**: 한쪽 베드 전체를 끝까지 작업한 뒤 넘어가서 반대편 베드를 작업.
   - **변경**: 통로 구역 안에서 한쪽 베드(`예: 좌측`) 때문에 정지하면, **차체를 이동하지 않고 제자리에서 양쪽 베드를 모두 처리한 뒤** 다음 구간으로 전진한다.
   - **세부 동작 흐름**:
     1) 주행 중 좌측(`+60°`) 스캔으로 딸기 확정 시 정지 → 좌측 베드 수확(`HarvestStem`) 완료
     2) 차체 정지 유지 상태에서 팔을 `Home Pose(0°)` 경유로 **반대편(`우측, -60°/-90°`)으로 안전 회전**
     3) 반대편 `GetGraspPoint` 호출 → 수확 대상 있으면 연속 수확, `NO_TARGET`이면 바로 종료
     4) 팔을 다시 좌측 `Scan Pose(+60°)`로 복귀한 뒤 `/nav/resume_patrol` 호출로 전진
   - **주의/보완 사항**:
     - 반대편 수확 중 `zone_camera_bridge_node`가 기존 좌측 `Scan Pose`를 덮어쓰지 않도록 수확 중 팔 제어 잠금 처리 필요.
     - 좌측에 딸기가 전혀 없고 우측에만 있는 구간을 놓치지 않으려면, `일정 거리마다 정지해 양쪽 확인` 또는 `통로 복귀 주행`과 병행 여부 확인 필요.
   - **양면 작업용 통로 폭 · 주행 정렬 권장 규격**:
     - **베드 간 순수 통로 폭 (`W_aisle`)**: **`1.20 ~ 1.40 m`** (최적 **`1.30 m`** — `Nova Carter` 폭 `0.50 m` 기준 양옆 `0.40 m` 여유 확보)
     - **로봇 중심 ↔ 좌·우 딸기 거리**: 정측면 **`0.60 ~ 0.70 m`** (`0.65 m` 기준 전방 30° 대각선 거리 `~0.75 m` → `r_min 0.35 m` ~ `r_safe_max 0.85 m` 이내 안정 포함)
     - **주행 정렬 오차 (`nav_waypoints.yaml`)**: 통로 정중앙(`(y_left + y_right) / 2`) 기준 **`±0.05 m`** 이내 일직선 정렬 (편측 쏠림 시 반대편 베드 도달 불가 방지)
     - **구역 허용 폭 (`zones_*.yaml`)**: 중심 기준 `y_center ± 0.15 ~ 0.25 m`

3. **정지·수확 후 재개 시 "남은 Waypoint부터" 이어가기 & 재정지 방지 쿨다운**
   - `nav2_patrol_node.py`: `/nav/resume_patrol` 수신 시 이미 통과한 Waypoint는 건너뛰고 **다음 미방문 Waypoint부터 `NavigateThroughPoses` 재개** (호출 전 `Home`/`Scan Pose` 복귀 확인).
   - `strawberry_detector_node.py`: 재개 직후 방금 수확한 자리 때문에 즉시 재정지하지 않도록 **일정 거리(`0.25~0.35 m`) 전진 쿨다운** 적용.

### 2순위 — 대형 온실 맵 · 다중 구역 · 베드 선회 경로 확장
1. **대형 2D 맵 생성 & `PublishMapTF` 원점 통일**
   - 최종 하우스 USD 치수에 맞춰 전체 2D 맵(`.yaml`, `.png`) 재생성 및 노션 합의 원점(`0, 0, 0`, `+X` 진행 방향) 정합.
2. **다중 구역 YAML (`zones_full.yaml`) & 베드 선회 Waypoint**
   - `zone_manager.py`에 전체 베드 구역 등록 및 통로 끝단에 `출구 직진 → 90° 선회 → 다음 통로 앞 정렬 → 진입` 경유점 배치 (`Home Pose` 접힘 상태에서만 회전).
3. **`nav2_params.yaml` 선회·동적 회피 파라미터 튜닝**
   - 선회 시 모서리(`~0.72 × 0.50 m`) 충돌 방지를 위해 직사각형 `footprint` 전환 검토, `obstacle_layer`(`/scan`) 및 `use_collision_detection` 활성화 검토, `rotate_to_heading_angular_vel(0.8 rad/s)` 회전 시 팔 접힘 유지.

### 3순위 — 적재 로봇(`robot_a`, `robot_b`) 연동 *(후순위 — 적재 파트 완료 후 적용)*
> 적재 담당 파트가 아직 진행 중이므로 구현은 후순위로 두고, 아래 협업 기준만 유지한다.

---

## 2. 수확 로봇 ↔ 적재 로봇(`robot_a`, `robot_b`) 협업 방식 정리

1. **편대 배치 및 위치 공유 (`LE22`)**
   - 전방 `robot_a`(`FRONT`, `+0.65 m`), 후방 `robot_b`(`REAR`, `-0.65 m`)가 수확 로봇을 앞뒤로 추종한다.
   - 수확 로봇은 팀 명세대로 **루트(`/`) 네임스페이스**를 유지하고, 편대 제어기(`formation_controller.py`)용 **`/harvest/odom` + `TF2`**만 리매핑/발행해 제공한다.
2. **정지·수확·적재 중 상호 잠금 (`SetMotionLock` ↔ `/nav/resume_patrol`)**
   - 수확 로봇이 딸기 수확을 위해 정지(`/robot/world_pose`)하면, `fleet_manager`가 적재 로봇 주행을 `SetMotionLock`으로 잠그고 11단계 적재를 수행한다.
   - 수확 로봇은 양면 수확·적재가 모두 끝나고 `/nav/resume_patrol`을 받을 때까지 정지를 유지한다.
3. **선회 및 장애물 오인 방지**
   - 통로 끝 베드 선회 시에는 적재 로봇이 통로 밖에서 일시 대기하거나 간격을 넓혀 회전 반경을 확보한다.
   - 주행 중 전방 `0.65 m`의 `robot_a`를 수확 로봇 `Nav2`가 장애물(`301 ERR_NAV_BLOCKED`)로 오인하지 않도록 Costmap 마스킹/편대 대기 규칙을 맞춘다.

---

## 3. 팀 합의 필요 사항
1. **`/nav/resume_patrol` 최종 호출 주체 확정**: 11~12단계(`PlaceBerry` + `/farm/harvest_ready`) 통합 시 `ros_main_node` vs `harvest_coordinator` 확정
2. **예외 로그(`ErrorLog.msg`) DB 연동**: `301`/`302` 예외 발생 시 MongoDB(`error_logs`) 적재 여부 협의
3. **대형 맵 위치 추정 방식**: 시뮬레이션 `PublishMapTF` 유지 vs 2D LiDAR(`/scan`) 기반 `AMCL` 활성화 여부 결정

---

## 4. 추후 개선 방향 참고 후보 (미확정, `future_improvements.md` 연계)

| 제안 항목 | 태원 파트 연결 지점 | 활용 가능 기존 구조 |
|---|---|---|
| **3.4 수확 지도 & 4.2.1 미숙 딸기 재방문 계획** | 수확/미숙 구역 선택 재방문 및 이미 수확한 딸기 앞 정지 방지 | `zone_manager.py` (`PENDING/ACTIVE/DONE`), `route_order`, 쿨다운 |
| **4.3.2 센서 잡음 & 조명 무작위화** | 조도 변화·D455 노이즈 환경에서 1차 탐지 강건성 검증 | `world/light/place_greenhouse_lights.py`, `strawberry_detector_node.py` |
| **4.4.3 작업자 안전 감시** | 통로 내 작업자 진입 시 감속·일시정지 및 안전 복귀 | `nav2_patrol_node.py` (`SpeedLimit`, `[301]` 정지·복귀) |
| **4.4.4 자연어 작업 지시** | 지시문 기반 구역·측면·숙도 기준 동적 전환 | `zones_*.yaml`, `robot_workspace.yaml` |
