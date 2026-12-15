# 트러블슈팅: Isaac Sim 5.1 + ROS 2 Jazzy 1m 연동 및 로봇 결합 (2026-12-11)

> **문서 구분**: 트러블슈팅 (`troubleshooting`)  
> **발생·해결일**: 2026-12-11  
> **관련 개발기록**: [개발기록 01](../dev_log/01_2026-12-11_dev_log.md)

- 작성자: taewon
- 관련 파일: `ros_ws/src/taewon/sim_scene_1m.usd`, `ros_ws/src/taewon/taewon_nav_vision/`, `isaac_ws/isaacpjt/M0609/robot/m0609_rg2.urdf`

---

## 1. 이종 로봇 결합 시 PhysX `ArticulationRootAPI` 중첩 충돌 (`CreateJoint - no bodies defined`)

**문제**
`NovaCarter` 위에 `M0609`를 올릴 때 `/World/NovaCarter/chassis_link` 하위에 `m0609_rg2_cutter`를 중첩 배치했더니, PhysX가 `CreateJoint - no bodies defined` 경고를 내며 `joint_1 ~ joint_6`가 전혀 움직이지 않았다.

**원인**
`NovaCarter/chassis_link`가 이미 `PhysicsRigidBodyAPI` 및 상위 `ArticulationRootAPI`에 속해 있어, 그 아래에 또 다른 `ArticulationRoot`를 중첩하면 PhysX가 하위 강체와 조인트를 무시한다.

**해결**
- `M0609`를 `/World/M0609`로 분리 배치하고 `root_joint`의 중첩 `ArticulationRootAPI`를 제거했다.
- `root_joint`(`PhysicsFixedJoint`)의 `body0`을 `/World/NovaCarter/chassis_link`에 연결(`z = 0.5543 m`)해 차체와 함께 이동하도록 구성했다.

**확인**
`/joint_command` (`sensor_msgs/JointState`)로 `joint_1 ~ joint_6` 제어 시 차체에 고정된 상태로 `Scan Pose` 회전이 정상 구동됨을 확인했다.

---

## 2. 이종 로봇 편심 하중 안전 설계 및 분리 TF 트리 통합

**문제**
1) `M0609 + RG2` 결합 시 팔 전개에 따른 편심 하중(전복 위험)과 실물 하드웨어 호환성 검증이 필요했다.
2) 두 로봇을 별도 `Articulation`으로 분리 배치하면서 ROS 2 TF 트리에서 `base_link`와 `m0609_base`가 끊어졌다.

**해결**
- **작업 반경 안전 마진 (`robot_workspace.yaml`)**: `m0609_rg2.urdf` 기준 질량(`~28.5 kg`)과 편심 모멘트를 고려해 최대 반경(`0.90 m`)의 ~80%인 **`r_safe_max_m = 0.72 m`**로 제한하고, 저속(`0.25 m/s`) 주행 후 완전 정지(`|v| < 0.005 m/s`) 상태에서만 팔을 구동하도록 설계했다.
- **TF2 트리 통합 (`tf_broadcaster_node.py`)**: `StaticTransformBroadcaster`로 `base_link → m0609_base` (`z = 0.5543 m`)를 발행하고, 기존 3개 노드(`zone_camera_bridge`, `strawberry_detector_node`, `nav2_patrol_node`)가 `tf2_ros` 조회(미수신 시 폴백 유지)를 사용하도록 연동했다.

**확인**
`test_tf_broadcaster.py`에서 `/odom` 없이 `/tf` (`map → odom → base_link`)만으로 구역 진입(`zone/active = True`) 및 `base_link → m0609_base` 조회가 정상 동작함을 검증했다.

---

## 3. 1차 탐지 후 주행하지 않고 제자리 진동(헌팅) 발생

**문제**
완숙 딸기를 1차로 인식한 뒤 정지하지 않고 앞뒤로 미세 진동(헌팅)을 반복했다.

**원인**
`nav2_patrol_node.py`의 `align_enabled=True`가 `±0.05 m/s` 온-오프(bang-bang) 제어를 수행하고, 기본 이미지 폭이 `640 px`(실제 Isaac Sim `1280x720`)로 설정되어 정지 조건에 수렴하지 못했다.

**해결**
`align_enabled` 기본값을 `False`로 변경해 4단계 확정 즉시 감속 정지하도록 수정하고, `DEFAULT_IMAGE_WIDTH_PX = 1280.0`, `DEFAULT_MAX_ALIGN_SEC = 2.0 s` 안전 상한을 추가했다.

**확인**
Isaac Sim 재테스트에서 진동 없이 정지 후 `완숙 딸기 확정 (5/5) -> 정지 트리거 발행` 및 `/nav/resume_patrol` 주행 재개를 확인했다.

---

## 4. `[302] odom 타임아웃` 상태 머신 영구 고착 및 로그 폭주

**문제**
Isaac Sim 일시정지/재시작 등으로 `/odom`이 200ms 이상 끊기면 `[302] odom 타임아웃 -> 안전 정지` 로그가 초당 20회씩 출력되고, 이후 `/odom`이 재개되어도 `ERR_STOP`에서 풀리지 않았다.

**원인**
`STATE_ERROR_STOP` 진입 후 매 제어 루프(20Hz)마다 에러 로그를 출력하고 센서 재개 시 복구 조건이 없었다.

**해결**
`STATE_ERROR_STOP` 진입 시 1회만 로그를 출력하도록 변경하고, `/odom` 수신 재개 시 자동 복구(`auto_recover_sensor_timeout=True`) 및 `/nav/resume_patrol` 복귀를 허용했다.

---

## 5. `Scan Pose` 충돌·시야 가림 해결 및 `CutJoint` 월드 좌표 동기화

**문제**
1) 초기 `Scan Pose`(`[90, 15, 90, 0, 75, 0]`)에서 관절각 합이 수직 하향(`180°`)해 바닥을 보며 베드와 충돌했고, D455가 그리퍼 상단에 있어 그리퍼가 시야를 가렸다.
2) 통로 여유 확보를 위해 베드(`Row_XX`) 간격을 1.5배 확장한 뒤 딸기와 줄기가 공중에서 낙하했다.

**해결**
- `Scan Pose`를 `[90.0, -5.0, 100.0, 0.0, -5.0, 90.0]`으로 재설계하고, D455를 그리퍼 아래(`y = -0.055 m`, `-25°` 하향)로 이동시켰다.
- 베드 이동량(`delta_y`)만큼 모든 딸기 `CutJoint`의 월드 고정 좌표(`localPos0[1]`, `body0=[]`)를 함께 이동시켜 물리 고정을 유지했다.

---

## 6. Isaac Sim(Python 3.11) ↔ ROS 2 Jazzy(Python 3.12) ABI 충돌 및 그래프 타입 정합

**문제**
1) `source /opt/ros/jazzy/setup.bash`가 적용된 터미널에서 Isaac Sim을 실행하면 `_rclpy_pybind11` 로드에 실패했다.
2) Action Graph에서 `ROS2SubscribeTwist`를 `DifferentialController`에 직접 연결하자 타입 불일치 경고가 발생했다.

**해결**
- Isaac Sim 실행 터미널에서는 시스템 ROS 2(Python 3.12)를 `source`하지 않고, 내장 Jazzy 브리지 환경변수(`isaacsim.ros2.bridge/jazzy/lib`)만 격리 설정해 실행했다.
- `ROS2SubscribeTwist` 출력(`double3`)과 `DifferentialController` 입력(`double`) 사이에 `omni.graph.nodes.BreakVector3` 2개를 연결해 각각 `x`와 `z` 성분만 전달했다.
