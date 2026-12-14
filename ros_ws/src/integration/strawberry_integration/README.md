# strawberry_integration

1~10단계 통합 패키지입니다. 주행하다 딸기를 찾으면 멈추고, 파지점을 받아 수확한 뒤 다시 주행합니다.

- 2~5단계 주행·원거리 탐지: `taewon_nav_vision`
- 7단계 파지점 탐지: `Hoteasik/perception/grasp_point_detector.py` (.venv Python)
- 8~10단계 접근·절단: `strawberry_harvest` (문혁)
- 이 패키지: 위 단계를 잇는 오케스트레이터 노드 `harvest_coordinator_node`와 통합 런치

구역을 나눠 정지 수확하는 방식은 [`strawberry_zone_harvest`](../strawberry_zone_harvest)와
[`strawberry_zone_harvest_v2`](../strawberry_zone_harvest_v2)를 보세요.

## 흐름

```
/robot/world_pose 수신 (주행 노드가 딸기 앞에서 정지)
  -> /vision/get_grasp_point 호출 (7단계, 파지점 목록)
  -> 파지점마다 /motion/harvest_stem 액션 (8~10단계, 순서대로)
  -> /nav/resume_patrol 호출 (주행 재개)
```

- 수확 진행 중 들어온 `/robot/world_pose`는 무시합니다.
- 파지점이 없거나 서비스가 응답하지 않으면 수확 없이 바로 주행을 재개합니다.
- 접근 자세는 `build_horizontal_approach_quat`(툴 +Z 수평으로 딸기 방향, 툴 +Y 위)를 씁니다.

## 실행

```bash
cd ~/Desktop/cobot3/ros_ws
colcon build --packages-select strawberry_integration
source install/setup.bash
ros2 launch strawberry_integration harvest_1_to_10.launch.py use_sim_time:=true
```

런치 인자

| 인자 | 기본값 | 설명 |
|---|---|---|
| `use_sim_time` | `false` | Isaac Sim이면 `true` |
| `use_arm_scan_pose` | `true` | `taewon_nav_vision` 런치로 전달 |
| `use_patrol_node` | `true` | `taewon_nav_vision` 런치로 전달 |
| `launch_detector` | `true` | 7단계 탐지기를 같이 실행 |
| `detector_python` | `~/strawberry_ml/.venv/bin/python` | 탐지기를 돌릴 Python |
| `rgb_topic` | `/camera/color/image_raw` | 탐지기 RGB 토픽 |
| `depth_topic` | `/camera/depth/image_raw` | 탐지기 깊이 토픽 |
| `camera_info_topic` | `/camera/color/camera_info` | 탐지기 카메라 정보 토픽 |
| `min_ripeness` | `0.5` | 이 숙도 이상만 수확 |

런치가 띄우는 것: `taewon_nav_vision/nav2_patrol.launch.py`, `robot_control_adapter`,
`gripper_cutter_ctrl`, `strawberry_motion_node`, `harvest_coordinator_node`, 탐지기.

## 노드: harvest_coordinator_node

| 종류 | 이름 | 타입 |
|---|---|---|
| 구독 | `/robot/world_pose` | `geometry_msgs/PoseStamped` (TRANSIENT_LOCAL) |
| 서비스 클라이언트 | `/vision/get_grasp_point` | `strawberry_msgs/GetGraspPoint` |
| 액션 클라이언트 | `/motion/harvest_stem` | `strawberry_harvest_msgs/HarvestStem` |
| 서비스 클라이언트 | `/nav/resume_patrol` | `std_srvs/Trigger` |

파라미터

| 이름 | 기본값 | 설명 |
|---|---|---|
| `min_ripeness` | `0.8` | 파지점 요청 숙도 기준 (런치는 0.5로 넘김) |
| `base_frame` | `m0609_base` | 파지점 frame_id가 비었을 때 쓸 프레임 |
| `service_timeout_s` | `10.0` | 서비스·액션 서버 대기 시간 |
| `action_timeout_s` | `60.0` | 수확 액션 결과 대기 시간 |
| `max_reapproach_retries` | `3` | HarvestStem 재접근 횟수 |
| `max_shake_retries` | `2` | HarvestStem 흔들기 횟수 |

## 테스트

```bash
cd ~/Desktop/cobot3/ros_ws/src/integration/strawberry_integration
python3 -m pytest test -q
```
