# 트러블슈팅: Isaac Sim 5.1 + ROS 2 Jazzy 1m 연동 및 로봇 결합 (2026-12-11)

- 작성자: taewon
- 관련 파일: `ros_ws/src/taewon/sim_scene_1m.usd`, `ros_ws/src/taewon/taewon_nav_vision/`, `isaac_ws/isaacpjt/M0609/robot/m0609_rg2.urdf`

---

## 1. `ros2 topic list -t`에 `/odom`, 카메라 토픽이 안 뜨던 문제

**문제**
Isaac Sim 실행 후 `ros2 topic list -t`를 확인해도 `/odom`, `/camera/color/image_raw`, `/camera/depth/image_raw` 토픽이 나타나지 않았다.

**원인**
개별 베드 파츠(`bed_00.usd`)만 열려 있었고, 씬에 ROS 2 Bridge Action Graph가 구성되어 있지 않았다.

**해결**
하우스 + `NovaCarter` + `M0609` + `D455` + `/World/ROS2_Bridge` Action Graph를 포함한 `sim_scene_1m.usd`를 구성했다.

---

## 2. Isaac Sim GUI에서 `NovaCarter` 위치(`Translate`) 수정 불가 경고

**문제**
뷰포트에서 로봇을 이동하려 할 때 `Translate`가 수정되지 않는 경고가 발생했다.

**원인**
로봇 루트가 아니라 `Instanceable` 자식 메쉬(`/Nova_Carter/chassis_link/visual/top_body`)를 선택했다.

**해결**
Stage에서 최상위 로봇 Prim(`/World/NovaCarter`)을 선택해 이동했다.

---

## 3. Isaac Sim 실행 시 `rclpy` Python 버전 충돌

**문제**
터미널에서 Isaac Sim을 실행할 때 `_rclpy_pybind11` 로드에 실패했다.

**원인**
`source /opt/ros/jazzy/setup.bash`가 적용된 터미널(시스템 Python 3.12)에서 Isaac Sim(내장 Python 3.11)을 실행해 바이너리 버전이 충돌했다.

**해결**
Isaac Sim 전용 터미널에서는 ROS 2를 `source`하지 않고, 내장 Jazzy 브리지 환경변수(`ROS_DISTRO=jazzy`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `LD_LIBRARY_PATH`에 `isaacsim.ros2.bridge/jazzy/lib` 추가)만 설정해 실행했다.

---

## 4. `ROS2SubscribeTwist` ↔ `DifferentialController` 타입 불일치 경고

**문제**
Action Graph에서 `/cmd_vel` 구독 노드를 `DifferentialController`에 직접 연결하자 타입 불일치 경고가 발생했다.

**원인**
`ROS2SubscribeTwist`의 `linearVelocity`, `angularVelocity` 출력은 `double3` 벡터이고, `DifferentialController` 입력은 스칼라 `double`이다.

**해결**
중간에 `omni.graph.nodes.BreakVector3` 2개를 연결해 각각 `x`(선속도)와 `z`(각속도) 성분만 전달했다.

---

## 5. 딸기 미탐지 (`WorkspaceFilter` 범위 이탈 및 시선 불일치)

**문제**
카메라 영상은 들어오는데 `strawberry_detector_node`가 정지 트리거를 발행하지 않았다.

**원인**
대상 딸기와의 거리가 `r_min_m = 0.35 m` 미만이거나, 카메라가 통로 정면(`+X`)을 보고 있었고, `robot_workspace.yaml`의 높이 범위(`z_min/z_max`)가 실측값과 달랐다.

**해결**
`Row_01` 딸기(`y ≈ -2.19 m`, `z = 0.76 ~ 0.88 m`, 거리 `~0.41 m`)와 `chassis_link → m0609_base` 실측 높이(`z = 0.5543 m`)를 반영해 `z_min_m: 0.05 m`, `z_max_m: 0.50 m`로 조정했다.

---

## 6. 초기 `Scan Pose`에서 팔이 바닥을 보고 베드와 충돌

**문제**
`DEFAULT_SCAN_POSE_DEG = [90, 15, 90, 0, 75, 0]` 실행 시 손목이 수직 하향(`15 + 90 + 75 = 180°`)해 바닥을 보며 옆 베드와 충돌했고, D455가 그리퍼 상단에 있어 그리퍼가 시야를 가렸다.

**원인**
관절 각도 합이 수직 하향이었고, 카메라 장착 위치 및 통로 폭이 여유롭지 않았다.

**해결**
- `Scan Pose`를 `[90.0, -5.0, 100.0, 0.0, -5.0, 90.0]`으로 조정해 고설베드 하단 딸기 높이에 맞췄다.
- D455를 그리퍼 아래(`y = -0.055 m`, `-25°` 하향)로 이동하고, 베드 간격을 1.5배 확장했다.

---

## 7. 베드 간격 1.5배 확장 후 딸기·줄기 낙하

**문제**
베드(`Row_XX`) 간격을 1.5배 넓힌 뒤 Play를 누르자 딸기와 줄기가 공중에서 바닥으로 떨어졌다.

**원인**
베드 위치만 이동하고, 각 딸기 `CutJoint`의 월드 고정 좌표(`localPos0`, `body0=[]`)는 기존 Y 좌표에 남아 있었다.

**해결**
베드 이동량(`delta_y`)만큼 모든 딸기 `CutJoint`의 `localPos0[1]`을 함께 이동시켜 베드에 고정을 유지했다.

---

## 8. 두 터미널에서 `one_meter_test.launch.py` 동시 실행 충돌

**문제**
로봇 주행과 팔 동작이 불규칙하게 튀었다.

**원인**
2개 터미널에서 `one_meter_test.launch.py`를 동시에 실행해 `/cmd_vel`과 `/joint_command`가 충돌했다.

**해결**
테스트 런치는 반드시 1개 터미널에서만 실행하도록 정리했다.

---

## 9. 첫 딸기 인식 후 주행하지 않고 제자리 진동

**문제**
완숙 딸기를 1차로 인식한 뒤 멈추지 않고 앞뒤로 미세 진동(헌팅)을 반복했다.

**원인**
`nav2_patrol_node.py`의 `align_enabled=True`가 `±0.05 m/s` 온-오프(bang-bang) 제어를 수행하고, 기본 이미지 폭이 `640 px`(실제 Isaac Sim `1280x720`)로 설정되어 정지 조건에 수렴하지 못했다.

**해결**
`align_enabled` 기본값을 `False`로 변경해 4단계 확정 즉시 감속 정지하도록 수정하고, `DEFAULT_IMAGE_WIDTH_PX = 1280.0`, `DEFAULT_MAX_ALIGN_SEC = 2.0 s` 안전 상한을 추가했다.

---

## 10. `[302] odom 타임아웃` 로그 20Hz 도배 및 영구 정지 고착

**문제**
Isaac Sim 일시정지/재시작 등으로 `/odom`이 200ms 이상 끊기면 `[302] odom 타임아웃 -> 안전 정지` 로그가 초당 20회씩 출력되고, 이후 `/odom`이 재개되어도 `ERR_STOP`에서 풀리지 않았다.

**원인**
`STATE_ERROR_STOP` 진입 후 매 루프 에러 로그를 출력하고 복구 조건이 없었다. *(참고: 로거 출력만 늘어날 뿐 ROS 토픽 개수나 트래픽은 증가하지 않는다.)*

**해결**
`STATE_ERROR_STOP` 진입 시 1회만 로그를 출력하도록 변경하고, `/odom` 수신 재개 시 자동 복구(`auto_recover_sensor_timeout=True`) 및 `/nav/resume_patrol` 복귀를 허용했다.

---

## 11. 중첩 Git 링크(`cobot3`), 중복 USD, 절대 경로 정리

**문제**
GPU PC 커밋 과정에서 루트 `cobot3` 서브모듈 링크(`mode 160000`), 중복 `sim_scene_1m.usd`, `/home/rokey/...` 절대 경로가 혼입되었다.

**해결**
`cobot3` 링크 제거(`2d490e8`), `sim_scene_1m.usd` 단일화 및 상대 경로 전환(`../../../ws/src/djshs2017/strawberry_sim/out/house_dev_1m_02.usd` 등)으로 다른 팀원 PC에서도 열리도록 정리했다.

---

## 12. ROS 2 린트(`ament_pep257`, `ament_flake8`) 오류 수정

**문제**
`ament_pep257`에서 `D213` 2건, `ament_flake8`에서 import 순서(`I100`) 및 줄 길이(`E501`, `104 > 99`) 오류가 검출되었다.

**해결**
다중 줄 docstring의 요약 문장을 2번째 줄부터 시작하도록 수정하고, 알파벳 import 순서 및 99자 줄 제한을 맞춰 `pytest`(10건) + `ament_flake8` + `ament_pep257` + `ament_xmllint` 모두 0 에러를 확인했다.

---

## 13. 시뮬레이션에서 `M0609` 관절 미작동 (`CreateJoint - no bodies defined`)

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

## 14. 중량·편심 밸런스 및 실제 하드웨어 호환성 체크

**문제**
`M0609 + RG2` 결합 시 차체 하중, 팔 전개 시 전복(밸런스) 위험, 실물 하드웨어 연결 가능 여부에 대한 사전 확인이 필요했다.

**확인 결과**
- **질량 (`m0609_rg2.urdf`)**: `M0609` 본체(`27.4 kg`) + `RG2`(`~1.05 kg`) = **약 `28.5 kg`**으로 Nova Carter 상단 페이로드 범위 내.
- **편심 안정성 대응**: 팔을 좌측(`+y`)으로 최대 반경(`0.90 m`)까지 뻗을 때 편심 모멘트를 막기 위해 `robot_workspace.yaml`에서 **`r_safe_max_m = 0.72 m`(~80%)**로 제한하고, 구역 내 저속(`0.25 m/s`) 주행 후 완전 정지(`|v| < 0.005 m/s`) 상태에서만 팔을 구동하도록 설계했다.
- **하드웨어 실물 연동 체크**:
  - 통신(Jetson AGX Orin ↔ `doosan-robot2` 이더넷 ↔ RealSense D455 USB 3.0)은 ROS 2에서 직접 호환 가능.
  - 실물 제작 시 **알루미늄 어댑터 마운트 플레이트** 가공 및 **M0609 컨트롤 박스용 별도 전원(배터리·인버터)/탑재 공간** 설계가 추가로 필요하다.

---

## 15. 분리된 두 로봇 간 TF 트리 연결 필요

**문제**
두 로봇을 별도 `Articulation`으로 분리 배치하면 ROS 2 TF 트리에서 `base_link`와 `m0609_base`가 끊어질 수 있다.

**해결 계획**
`base_link → m0609_base` (`z = 0.5543 m`)를 잇는 Static TF 노드를 추가해 `NovaCarter`, `M0609`, `camera_color_optical_frame` 좌표를 단일 TF 트리로 통합한다.
