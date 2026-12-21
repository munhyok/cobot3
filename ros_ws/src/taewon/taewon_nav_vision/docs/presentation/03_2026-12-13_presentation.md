# 금일 작업 진행 발표: 1~10단계 1차 통합 (2026-12-13)

> **문서 구분**: 발표자료 (`presentation`)  
> **발표 기준일**: 2026-12-13  
> **관련 개발기록**: [개발기록 03](../dev_log/03_2026-12-13_dev_log.md)

- **담당 / 브랜치**: 태원 · `taewon_nav-vision` / `integration1`
- **대상 환경**: Isaac Sim 5.1 + ROS 2 Jazzy (`cobot3-taewon`)

---

## 슬라이드 1. 1차 통합 아키텍처 (1~10단계 End-to-End)
* **목표**: 자율주행(Nav2) + 원거리 비전 탐지 + 정밀 RGB-D 파지점 추정 + 6축 매니퓰레이터 수확 제어의 단일 런치 통합
* **핵심 구성**:
  * **주행·구역 제어 (`taewon_nav_vision`)**: Nav2 통로 주행, 작업구역 감속(`0.50 → 0.25 m/s`), 전방 30° 대각선 `Scan Pose` 자동 전환, 완숙 딸기 정지 트리거 및 `/robot/world_pose` 발행
  * **정밀 비전 (`Hoteasik`)**: YOLO Pose + Depth 역투영 + TF2(`camera_color_optical_frame → m0609_base`) 기반 `/vision/get_grasp_point` 서비스
  * **수확 제어 (`strawberry_harvest`)**: IK 직선 접근(`Pre-approach → Approach`) + 2단계 파지/절단(`Pre-grasp 1.060 rad → Shear Cut 1.165 rad`) + 후퇴(`Retreat 8 cm`)
  * **통합 오케스트레이터 (`strawberry_integration`)**: `/robot/world_pose` → `/vision/get_grasp_point` → 다중 딸기 순차 `HarvestStem` → `/nav/resume_patrol`

---

## 슬라이드 2. 주요 통합 이슈 및 해결 (Problem & Solution)
1. **시뮬레이션·ROS 2 시간/TF 정합**:
   * `1m_test_integration1.usd`에 `PublishCameraInfo` 추가 및 `useSystemTime = True` 통일
   * `sim_bridge_node.py`에 동적 카메라 TF(`USD_TO_OPTICAL`) 및 `/joint_states` 브리지 구축
   * `harvest_params.yaml`의 `use_sim_time: true` 충돌을 런치 레벨 오버라이드로 해결 → **제어 정지(Hang) 해소**
2. **작업반경·신뢰도·그리퍼 TCP 정합**:
   * 실제 베드 거리(`0.74~0.83 m`)에 맞춘 `r_safe_max_m: 0.85 m` 확장 및 `min_ripeness: 0.50` 튜닝
   * IK `_TCP_OFFSET_Z = 0.244 m`와 일치하는 커스텀 뾰족 니퍼 그리퍼(`sponge_prismatic_nipper`) 씬 적용

---

## 슬라이드 3. 1차 통합 검증 결과 및 향후 계획
* **검증 결과**:
  * 단위 테스트: `strawberry_integration` (**1 passed**), `taewon_nav_vision` (**13 passed**)
  * 실 시뮬레이션(`world/1m_test_integration1.usd`): 통로 주행 → 완숙 딸기 탐지 정지 → 정밀 파지점 수신 → **2연속 `HarvestStem` 모션 완료(`success=True`, 각 `8.01s`, `8.31s`)** 확인
* **향후 계획 (Next Step)**:
  * `sim_bridge_node.py`에 절단 트리거(`finger_joint >= 1.130 rad`) 연동 줄기 분리/낙하 물리 이벤트 구현
  * `grasp_z_offset_m` 미세 튜닝 및 수확 후 바구니 이송(`PlaceBerry`)·주행 재개(`2-A`) 전체 루프 완성
