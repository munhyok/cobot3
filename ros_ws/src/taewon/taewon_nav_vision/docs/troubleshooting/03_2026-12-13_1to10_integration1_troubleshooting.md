# 트러블슈팅: 1~10단계 1차 통합 (`integration1`) 실물 연동 (2026-12-13)

> **문서 구분**: 트러블슈팅 (`troubleshooting`)  
> **발생·해결일**: 2026-12-13  
> **관련 개발기록**: [개발기록 03](../dev_log/03_2026-12-13_dev_log.md)

- 작성자: taewon
- 관련 파일: `world/1m_test_integration1.usd`, `isaac_ws/isaacpjt/taewon/sim_bridge_node.py`, `ros_ws/src/integration/strawberry_integration/launch/harvest_1_to_10.launch.py`, `ros_ws/src/taewon/taewon_nav_vision/config/robot_workspace.yaml`

---

## 1. `grasp_point_detector`의 `CAPTURE_FAILED` 및 `TF 없음` 오류

**문제**
7단계(`grasp_point_detector`) 서비스 호출 시 `CAPTURE_FAILED`가 발생하거나 `camera_color_optical_frame -> m0609_base` TF 조회에 실패했다.

**원인**
1) USD 씬에 `PublishCameraInfo`가 누락되었고 RGB/Depth의 `useSystemTime`이 꺼져 있어 과거 시뮬레이션 시간(`50.x s`)으로 발행되었다.
2) `m0609_base -> camera_color_optical_frame` 동적 TF가 발행되지 않고 있었다.

**해결**
- `world/1m_test_integration1.usd`에 `PublishCameraInfo`를 추가하고 RGB/Depth/CameraInfo 모두 `useSystemTime = True`를 적용했다.
- `sim_bridge_node.py`에 `USD_TO_OPTICAL` 변환을 적용한 `m0609_base -> camera_color_optical_frame` 동적 TF 발행을 추가했다.

**확인**
`/vision/get_grasp_point` 호출 시 RGB-D 동기화 및 `m0609_base` 기준 3D 파지점 변환이 정상 성공함을 확인했다.

---

## 2. 7단계 `NO_TARGET` 반환 후 수확 없이 주행 재개

**문제**
정지 후 7단계가 `NO_TARGET`을 반환해 수확 동작 없이 바로 주행을 재개했다.

**원인**
1) `harvest_1_to_10.launch.py` 기본 `min_ripeness = 0.80`보다 실제 추론 신뢰도(`0.50~0.79`)가 낮았다.
2) `robot_workspace.yaml`의 `r_safe_max_m = 0.72 m`보다 실제 베드 딸기 거리(`0.74~0.83 m`)가 더 멀었다.

**해결**
- `min_ripeness` 기본값을 `0.5`로 낮추고, `r_safe_max_m`을 `0.85 m`로 상향(`test_workspace_filter.py` 갱신)했다.

**확인**
베드 딸기가 안정적으로 탐지되어 `HarvestStem` 수확 시퀀스로 정상 인계됨을 확인했다.

---

## 3. `HarvestStem`이 `NO_JOINT_STATES`로 즉시 실패

**문제**
8단계 `HarvestStem` 액션 호출 즉시 `NO_JOINT_STATES`로 실패했다.

**원인**
`sim_bridge_node.py`에서 `/joint_states` 토픽을 발행하지 않아 `strawberry_motion_node`와 `robot_control_adapter`가 현재 관절각을 받지 못했다.

**해결**
- `sim_bridge_node.py` 매 스텝 루프에 `JointState`(`/joint_states`) 발행을 추가했다.

**확인**
`strawberry_motion_node`가 현재 M0609 관절 상태를 정상 수신해 `Pre-approach` 단계로 진입함을 확인했다.

---

## 4. `[Harvest] Moving to Pre-approach` 출력 후 18초 이상 무한 정지

**문제**
`Pre-approach` 진입 로그 이후 18초 이상 로봇이 움직이지 않고 정지 상태에 빠졌다.

**원인**
`harvest_params.yaml`에 `use_sim_time: true`가 설정되어 있었으나 통합 씬이 `/clock`을 발행하지 않아 `strawberry_motion_node._sleep_sim()`과 `robot_control_adapter` 타이머의 ROS 시계가 `0`에서 멈춰 있었다.

**해결**
- `harvest_1_to_10.launch.py`에서 모든 노드에 런치 인자 `use_sim_time`(`false`)을 일괄 오버라이드하도록 수정했다.

**확인**
`Pre-approach` → `Approach` → `GripCutShake` → `Retreat`까지 **2연속 `success=True` (`8.01s`, `8.31s`)**로 완료됨을 확인했다.

---

## 5. 그리퍼가 딸기보다 약 5 cm 뒤 허공에서 절단 모션 수행

**문제**
`GripCutShake` 동작 시 그리퍼가 실제 딸기 줄기보다 약 `5 cm` 뒤쪽 허공에서 닫혔다.

**원인**
`m0609_kinematics.py`의 `_TCP_OFFSET_Z = 0.244 m`는 긴 팁의 커스텀 니퍼 그리퍼(`sponge_prismatic_nipper`) 기준인데, 씬에는 짧은 일반 그리퍼(`m0609_rg2_cutter_d455.usd`)가 연결되어 있었다.

**해결**
- `world/1m_test_integration1.usd`의 `/World/M0609`를 커스텀 뾰족 니퍼 그리퍼(`m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd`)로 교체했다.

**확인**
그리퍼 끝단 위치가 목표 파지점과 정렬되어 절단 모션이 정상 수행됨을 확인했다.

---

## 6. (진행 중 / 잔여 과제) 절단 모션 후 시뮬레이션 상 딸기 미분리

**문제**
커팅 모션(`>= 1.130 rad`) 완료 후에도 시뮬레이션 화면에서 딸기가 줄기에서 떨어지지 않는다.

**원인**
단독 테스트(`harvest_test`)는 `StrawberryRig`의 `dynamic_split`으로 절단 각도 시 실시간 분리를 처리하지만, 현재 통합 씬의 베드 딸기는 정적 에셋이며 `sim_bridge_node.py`에 물리 절단 이벤트 핸들러가 아직 연결되지 않았다.

**향후 해결 계획**
- `sim_bridge_node.py`에 절단 각도(`finger_joint >= 1.130 rad`) 감지 시 딸기 분리/낙하(`CutJoint` 해제 또는 `StrawberryRig` 연동) 이벤트를 추가할 예정이다.
