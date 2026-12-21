# 금일 작업 진행 발표 (2026-12-11)

> **문서 구분**: 발표자료 (`presentation`)  
> **발표 기준일**: 2026-12-11  
> **관련 개발기록**: [개발기록 01](../dev_log/01_2026-12-11_dev_log.md)

- **담당 파트**: 태원 (1~5단계: 주행 · 구역 진입 · 1차 원거리 탐지 · 정지 인계)
- **브랜치 / 패키지**: `taewon_nav-vision` / `taewon_nav_vision`

---

## 슬라이드 1. 오늘 작업 내용
- **월드 환경 구성 & 브랜치 정리**: `sim_scene_1m.usd` (`NovaCarter + M0609 + D455`, 베드 1.5배 확장, Action Graph) 구축 및 상대 경로 정리 후 `taewon_nav-vision` 브랜치 반영
- **내비게이션 맵 제작**: Isaac Sim 온실 1m 씬 기준 2D 맵 생성 (`ros_ws/src/taewon/navigation/world1.yaml`, `farm_navigation.png`)
- **ROS 2 1m 파이프라인 & TF 노드 추가**: `tf_broadcaster_node` 추가 및 `zone_camera_bridge`, `strawberry_detector_node`, `nav2_patrol_node` 구현·TF2 연동
- **Isaac Sim 실물 연동 & 자동 검증**: 1m 구역 감속·탐지·정지·재개 실물 확인 + `pytest` 12건 · 린트 · 빌드 통과

---

## 슬라이드 2. 로봇 결합 및 TF 좌표계 통합
- **로봇 구성**: `Nova Carter` + `Doosan M0609` + `RG2 그리퍼/커터` + `RealSense D455`
- **실측 반영 (`sim_scene_1m.usd`)**:
  - `chassis_link → m0609_base` 장착 높이: **`z = 0.5543 m`**
  - 딸기 높이(`0.76 ~ 0.88 m`) 반영 → M0609 실효 높이 **`z = 0.05 ~ 0.50 m`**, 반경 **`0.35 ~ 0.72 m`** (~80% 안전 제한)
- **TF 트리 연결**: `tf_broadcaster` 노드로 `base_link → m0609_base` Static TF 발행 및 기존 노드 `TF2` 연동

---

## 슬라이드 3. 구현한 ROS 2 아키텍처 (`taewon_nav_vision`)

| 노드 | 핵심 역할 |
|---|---|
| `tf_broadcaster` | `base_link → m0609_base` (`0.5543 m`) `/tf_static` 발행 |
| `zone_camera_bridge` | 1m 구역 진입 판정 → 저속 전환(`0.50 → 0.25 m/s`) & `Scan Pose` 회전 |
| `strawberry_detector_node` | 완숙 딸기 + M0609 실효범위 + `K-of-N(3/5)` 확정 → 정지 트리거 발행 |
| `nav2_patrol_node` | 감속 정지(`|v| < 0.005 m/s`) → `/robot/world_pose` 발행 & `/nav/resume_patrol` 재개 |

- **다음 파트 인계**: `/robot/world_pose` (`Reliable + Transient Local`) → 6~12단계(호태식·문혁·민관)

---

## 슬라이드 4. 테스트 및 검증 결과

- **Isaac Sim 1m 실물 연동 테스트 통과**:
  - 구역 진입 감속(`0.50 → 0.25 m/s`) 및 `M0609 Scan Pose` 좌측 베드 회전 확인
  - 완숙 딸기 확정(`5/5`) 후 진동 없이 정지 및 `/nav/resume_patrol` 주행 재개 확인
- **로컬 자동화 검증 전체 통과**:
  - `pytest`: **12 passed** (단위 + 1m 통합 + `/tf` 단독 구역 판정)
  - `ament_flake8` / `ament_pep257` / `colcon build`: **0 errors**

---

## 슬라이드 5. 주요 트러블슈팅 (핵심 4건)

1. **PhysX 중첩 `ArticulationRootAPI` 충돌 해결**: `M0609`를 `/World/M0609`로 분리하고 `FixedJoint`로 `chassis_link`에 연결해 관절 구동 확보
2. **1차 탐지 후 제자리 진동 해결**: bang-bang 정렬(`640 px`)을 비활성화(`align_enabled=False`)하고 `1280 px`·`2 s` 상한 적용
3. **`302` 센서 타임아웃 고착 개선**: 20Hz 로그 도배를 1회 로깅으로 줄이고 `/odom` 재수신 시 자동 복구 추가
4. **`Scan Pose` 충돌 및 베드 확장 시 딸기 낙하 해결**: 자세 하향 조정 + D455 그리퍼 하단 이동 + `CutJoint` 좌표 동기화

---

## 슬라이드 6. 향후 계획 (내일)
- Isaac Sim 내부 Standalone ROS 2 노드 구성 (`docs/isaac_sim_ros_node_guide.md`)
- 호태식(줄기 탐지) · 문혁(절단) · 민관(적재) 파트와 **`/robot/world_pose` ↔ `/nav/resume_patrol` 1차 통합 연동**
