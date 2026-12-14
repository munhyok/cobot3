# 최종 통합 고도화 설계 구상 (대형 온실 · 편대 주행 · 다중 구역)

- **작성일**: 2026-12-13
- **기준 브랜치 / 패키지**: `taewon_nav-vision` / `taewon_nav_vision`, `strawberry_integration`
- **목적**: 1차 통합(1~12단계 1m 단구간 완주) 이후, 최종 대형 온실 환경과 편대 적재 로봇(`robot_a`, `robot_b`) 통합을 위한 고도화 항목 및 우선순위 정리

---

## 1. 우선순위별 고도화 로드맵

### 1순위 — 주행·수확 루프 안정화 (1차 통합 직후 바로 적용)
1. **정지·수확 후 재개 시 "남은 Waypoint부터" 이어가기 (`nav2_patrol_node.py`)**
   - 현재: 딸기 발견 시 `CancelGoal`로 정지 후 `/nav/resume_patrol`을 받으면 처음 Waypoint부터 재전송될 수 있음.
   - 고도화: 이미 통과한 Waypoint를 제외하고 **다음 미방문 Waypoint부터 `NavigateThroughPoses`를 재개**하도록 인덱스 추적 추가.
   - 규약 준수: `/nav/resume_patrol` 호출 전 팔이 `Home`/`Scan Pose`로 복귀했는지 확인 후 주행 재개.
2. **수확 완료 직후 무한 재정지 방지 쿨다운 (`strawberry_detector_node.py`)**
   - 현재: 1-B 다중 수확 완료 후 출발할 때, 방금 딴 자리나 인접 미수확 객체 때문에 출발 직후 바로 재정지할 위험이 있음.
   - 고도화: `/nav/resume_patrol` 직후 일정 거리(예: `0.25~0.35 m`) 전진할 때까지 1차 탐지 트리거를 일시 유예(쿨다운).

### 2순위 — 앞·뒤 적재 로봇(`robot_a`, `robot_b`) 편대 연동 & 네임스페이스 분리
1. **로봇 3대 ROS 2 네임스페이스 규칙 준수 (`strawberry_robot_flowchart_main_1.md`)**
   - 수확 로봇은 팀 명세대로 **루트(`/`) 네임스페이스**(`/cmd_vel`, `/odom`, `/scan`, `/tf`, `/robot/world_pose`, `/nav/resume_patrol`)를 유지하고, 적재 로봇 2대만 **`/robot_a/...`, `/robot_b/...`**를 사용.
   - 수확 로봇 전체를 `/harvest/...`로 묶으면 `/robot/world_pose`, `/vision/get_grasp_point` 등 기존 팀 인터페이스와 충돌하므로 금지.
2. **편대 추종 위치 공유 (`LE22`: `/harvest/odom` + `TF2`)**
   - 민관 `formation_controller.py`가 구독하는 **`/harvest/odom`만 `/odom`에서 리매핑/추가 발행**해 제공.
   - 전방(`robot_a`, `+0.65 m`)·후방(`robot_b`, `-0.65 m`) 추종 간격 유지 및 11단계 적재 중 `SetMotionLock` ↔ `/nav/resume_patrol` 정지 상태 동기화.
3. **Nav2 Costmap의 편대 로봇 오인 방지**
   - 전방 `0.65 m` 위치의 `robot_a`를 통로 장애물(`301 ERR_NAV_BLOCKED`)로 오인하지 않도록 Costmap/장애물 마스킹 및 편대 대기 상태 조정.

### 3순위 — 대형 온실 맵 · 다중 구역 · 베드 선회 경로 확장
1. **대형 2D 맵 생성 & `PublishMapTF` 원점 통일**
   - 최종 하우스 USD 치수에 맞춰 전체 2D 맵(`.yaml`, `.png`) 재생성 및 노션 합의 원점(`0, 0, 0`, `+X` 진행 방향) 정합.
2. **다중 구역 YAML (`zones_full.yaml`) 및 좌/우 스캔 확장**
   - `zone_manager.py`의 다중 구역(`route_order`, `PENDING → ACTIVE → DONE`)에 전체 베드 구역 등록.
   - S자 베드 선회 시 진행 방향에 따라 `side`(`left_pass` / `right_pass`)별로 `joint_1 = +60° / -60°` 자동 선택.
3. **베드 선회(건너뛰기) Waypoint & 안전 자세 복귀**
   - 수확 로봇 + 앞·뒤 적재 로봇 편대 회전 반경을 고려해 통로 끝단에 `출구 직진 → 90° 선회 → 다음 통로 앞 정렬 → 진입` 경유점 배치.
   - `zone/active == False`인 선회 구간에서는 팔이 베드/적재 로봇과 부딪히지 않도록 `Home Pose` 복귀 유지(`arm_pre_scan_margin_m` 간격 조정).
4. **`nav2_params.yaml` 선회·동적 회피 파라미터 튜닝**
   - **`footprint` 전환**: 현재 원형 `robot_radius: 0.28 m`는 직진 폭 기준이므로, 베드 끝 선회 시 모서리(`~0.72 × 0.50 m`) 충돌 방지를 위해 직사각형 `footprint` 또는 코너 여유 재검토.
   - **동적 장애물 레이어 활성화**: 현재 꺼져 있는 `local_costmap`의 `obstacle_layer`(`/scan`)와 `FollowPath`의 `use_collision_detection`을 작업자 감시/동적 회피 시 활성화(전방 `robot_a` 오인 마스킹과 병행).
   - **선회 각속도 안전 확인**: `rotate_to_heading_angular_vel: 0.8 rad/s` 회전 시 반드시 `Home Pose` 접힘 상태 유지.

---

## 2. 팀 합의 필요 사항
1. **`/harvest/odom` 리매핑 및 `/nav/resume_patrol` 호출 주체 확정**: 수확 로봇 루트(`/`) 유지 상태에서 `/harvest/odom` 제공 방식, 11~12단계(`PlaceBerry` + `/farm/harvest_ready`) 통합 시 `/nav/resume_patrol` 최종 호출 주체(`ros_main_node` vs `harvest_coordinator`) 확정
2. **선회 시 편대 동작 & Costmap 마스킹**: 통로 끝 베드 선회 시 `robot_a`·`robot_b` 대기/동시 선회 규칙 및 주행 중 전방 `robot_a`의 `301 ERR_NAV_BLOCKED` 오인 방지 방식 협의
3. **예외 로그(`ErrorLog.msg`) DB 연동**: `301`/`302` 예외 발생 시 MongoDB(`error_logs`) 적재를 위해 `db_node.py`로 `ErrorLog` 토픽을 발행할지 협의
4. **대형 맵 위치 추정 방식**: 시뮬레이션 `PublishMapTF` 유지 vs 2D LiDAR(`/scan`) 기반 `AMCL` 활성화 여부 결정

---

## 3. 추후 개선 방향 참고 후보 (미확정, `future_improvements.md` 연계)

아래 항목은 팀 내 미확정 제안 사항 중 **1~5단계(`taewon_nav_vision`, `sim_bridge_node`, `world/light/`)와 직접 맞물리는 확장 포인트**이며, 채택 시 우선순위에 맞춰 반영한다.

| 제안 항목 | 태원 파트 연결 지점 | 활용 가능 기존 구조 |
|---|---|---|
| **3.4 수확 지도 & 4.2.1 미숙 딸기 재방문 계획** | 수확/미숙 구역 선택 재방문 및 이미 수확한 딸기 앞 정지 방지 | `zone_manager.py` 상태(`PENDING/ACTIVE/DONE`), `route_order`, 쿨다운 로직 |
| **4.3.2 센서 잡음 & 조명 무작위화** | 조도 변화·D455 노이즈 환경에서 1차 탐지 강건성 검증 | `world/light/place_greenhouse_lights.py`, `strawberry_detector_node.py` (`K-of-N`) |
| **4.4.3 작업자 안전 감시** | 통로 내 작업자 진입 시 감속·일시정지 및 안전 복귀 | `nav2_patrol_node.py` (`SpeedLimit`, `[301]` 정지·복귀 구조) |
| **4.4.4 자연어 작업 지시** | 지시문 기반 구역·측면·숙도 기준 동적 전환 | `zones_*.yaml` (`route_order`), `robot_workspace.yaml` (`harvest_side`, `require_ripe`) |
