# 금일 작업 진행 발표 (2026-12-12)

> **문서 구분**: 발표자료 (`presentation`)  
> **발표 기준일**: 2026-12-12  
> **관련 개발기록**: [개발기록 02](../dev_log/02_2026-12-12_dev_log.md)

- **담당 파트**: 태원 (1~5단계: 시뮬레이션 브리지 · Nav2 주행 · 구역 진입 · 1차 탐지 · 정지 인계)
- **브랜치 / 패키지**: `taewon_nav-vision` / `taewon_nav_vision`

---

## 슬라이드 1. 오늘 작업 내용
- **Nav2 + 2D 맵(`world1.yaml`) 연동**: `nav2_params.yaml`, `nav_waypoints.yaml`, `nav2_patrol.launch.py` 구축 및 Isaac Sim ↔ Nav2 ↔ RViz2 실시간 시각화·수동 주행(`Nav2 Goal`) 검증
- **1단계 Isaac Sim 브리지 구현**: `sim_bridge_node.py`로 `world/1m_test.usd` 자동 로드, M0609 홈 포즈 고정, `/sim/ready` 발행 자동화
- **온실 조명 환경 USD 구축 (`world/light/`)**: 과노출(HSV 백화) 방지를 위한 비전 안정화 조명 레이아웃 및 하우스 크기 자동 배치 스크립트 추가
- **검증 및 동기화**: `pytest` 13건 · 린트 · 빌드 통과, 최신 `develop` 병합 충돌 없음 확인

---

## 슬라이드 2. Nav2 + 2D 맵 연동 및 RViz 시각화
- **맵 & 설정 반영**: `maps/world1.yaml` (`80 × 80 @ 0.05 m/cell`), `farm_navigation.png`, `nav2_params.yaml` (`amcl` 미사용으로 Isaac Sim `/tf` 충돌 방지)
- **순찰 노드 고도화 (`nav2_patrol_node.py`)**:
  - `NavigateThroughPoses` 액션 클라이언트, `SpeedLimit`, `CancelGoal` 연동
  - `use_patrol_node:=false` 분리 인자로 RViz 수동 `Nav2 Goal` 테스트 지원
- **시각화 검증**: `Isaac Sim` 주행 ↔ `RViz2` 지도(`/map`) · `TF` · `/odom` 실시간 일치 확인

---

## 슬라이드 3. 1단계 Isaac 브리지 & 온실 조명 환경
- **`isaac_ws/isaacpjt/taewon/sim_bridge_node.py`**:
  - `world/1m_test.usd` 자동 로드 → 60스텝 물리 안정화 & M0609 홈 포즈(`[0, 0, 90, 0, 90, 0] deg`) 고정 → `/sim/ready` (`Bool`, `RELIABLE + TRANSIENT_LOCAL`) 발행
- **온실 비전 안정화 조명 (`world/light/`)**:
  - 팀 검증 조도(`Dome 250 + Sun 900`) 기반 `greenhouse_lights_layout.usd` + 단일 LED 등기구 `greenhouse_led_light.usd` (`@./...@` 상대경로)
  - `place_greenhouse_lights.py`: 하우스 USD 확정 시 `~/isaacsim/python.sh --house-usd ...`로 자동 배치 갱신 가능

---

## 슬라이드 4. 테스트 및 검증 결과
- **Isaac Sim + Nav2 + RViz2 연동 확인**:
  - `/map`, `/odom`, `/tf`, RViz 수동 `Nav2 Goal` 주행 검증 완료
  - GPU PC 1m 파이프라인 재검증 (`tf2_echo`, 원거리 탐지 `5/5`, `/robot/world_pose` QoS, `/nav/resume_patrol`)
- **로컬 자동화 검증 전체 통과**:
  - `pytest -v`: **13 passed**
  - `ament_flake8` / `ament_pep257` / `ament_xmllint` / `colcon build`: **0 errors**

---

## 슬라이드 5. 주요 트러블슈팅 (핵심 5건)
1. **Nav2 `Transform data too old` (52s vs 시스템 시각)**: `ReadSimTime` 제거 후 `IsaacReadSystemTime` 연결로 타임스탬프 일치
2. **RViz `Nav2 Goal` 시 `Feedback: aborted` (맵 밖 위치)**: `PublishMapTF`에 `(-0.6, -2.6, 0.0)` 오프셋 반영
3. **수동 `Nav2 Goal` 시 `/cmd_vel = 0.0` 덮어쓰기 충돌**: `nav2_patrol.launch.py`에 `use_patrol_node:=false` 옵션 추가
4. **Isaac Sim 5.1 `Articulation.apply_action` API 오류**: `set_joint_position_targets(..., joint_indices=...)`로 수정
5. **`world1.yaml` 맵 이미지 경로 오류**: `sim_scene_1m.png` → `farm_navigation.png`로 수정

---

## 슬라이드 6. 다음 할 일 (기능 연동)
- `use_patrol_node:=true` 상태에서 **수확로봇 이동 & 딸기 탐지 → 정지 → `/robot/world_pose` 발신** 전체 파이프라인 실물 주행 검증
- 후속 파트(6~12단계: 수확·절단·적재)와 `/robot/world_pose` ↔ `/nav/resume_patrol` 1차 통합 연동
