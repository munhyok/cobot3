# `taewon_nav_vision`

딸기 수확 로봇 프로젝트 1~5단계(통로 주행, 구역 진입 및 저속 전환, 1차 원거리 딸기 탐지, 정지 정렬 및 `/robot/world_pose` 인계)를 담당하는 ROS 2 Jazzy 패키지입니다.

## 1. 로봇 구성 및 실측 기준 (`sim_scene_1m.usd`)
- **모바일 베이스**: `Nova Carter` (`base_link`, Isaac Sim 본체 링크 `chassis_link`)
- **매니퓰레이터**: `Doosan M0609` (`m0609_base`) + `OnRobot RG2` 그리퍼/커터 (`m0609_rg2.urdf` 기준 총 질량 **약 `28.5 kg`**)
- **카메라**: `Intel RealSense D455` (`camera_color_optical_frame`, 그리퍼 하단 장착)
- **실측 장착 높이 (`T_amr_m0609`)**: `chassis_link → m0609_base` `z = 0.5543 m`
- **실효 작업 범위 (4대 안전 마진 적용)**:
  - 수평 반경: `r = 0.35 ~ 0.72 m` (이론 최대 `0.90 m`의 ~80%, 충돌 방지 및 편심/안정성 확보)
  - 작업 방향: 좌측(`left`) 베드 방위각 `45° ~ 135°` (건너편 베드 오탐 차단)
  - 수직 높이: `z = 0.05 ~ 0.50 m` (`m0609_base` 기준, `Row_01` 실측 딸기 `0.76 ~ 0.88 m` 반영)
  - 전·후방 적재 여유(`loading_clearance`): `0.65 m`

> **참고**: 실물 하드웨어 연결 시 어댑터 마운트 플레이트와 M0609 컨트롤 박스용 별도 전원(배터리/인버터) 확보가 필요합니다.

## 2. 패키지 구성
- `taewon_nav_vision/zone_manager.py`: 2D AABB + 히스테리시스(`0.08 m`) + FSM(`PENDING → ACTIVE → DONE`)
- `taewon_nav_vision/workspace_filter.py`: M0609 4대 기준 실효범위 + 완숙 판별 + K-of-N(`3/5`, `conf >= 0.75`)
- `taewon_nav_vision/nav_exception_handler.py`: `200ms` TF/센서 타임아웃(`302`), Nav2 차단(`301`), 카메라 드롭(`E3`), 슬립(`E5`)
- `taewon_nav_vision/tf_broadcaster_node.py`: Static TF(`/tf_static`) 발행 (`base_link → m0609_base`, `z = 0.5543 m`)
- `taewon_nav_vision/zone_camera_bridge_node.py`: TF2(`map → base_link`, `/odom` 폴백) 기반 구역 진입 감속(`0.50 → 0.25 m/s`), `Scan Pose` 전환, RGB-D 감시
- `taewon_nav_vision/strawberry_detector_node.py`: 활성 구역 내 1차 원거리 탐지 + TF2(`m0609_base → camera_color_optical_frame`) 변환 → `vision/strawberry_detected` 발행
- `taewon_nav_vision/nav2_patrol_node.py`: 주행·정지 안정화(`|v| < 0.005 m/s`) → `robot/world_pose` (`map`, Transient Local, TF2 우선) 발행, `nav/resume_patrol` 서비스 서버

## 3. 빌드 및 실행

```bash
cd ~/cobot3/ros_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select taewon_nav_vision
source install/setup.bash

# 단위·통합 테스트 및 린트 검증
cd ~/cobot3/ros_ws/src/taewon/taewon_nav_vision
pytest -v
ament_flake8 --linelength 99 taewon_nav_vision test launch setup.py
ament_pep257 taewon_nav_vision test launch setup.py

# 1m 시뮬레이션 테스트 실행
ros2 launch taewon_nav_vision one_meter_test.launch.py use_arm_scan_pose:=true
```
