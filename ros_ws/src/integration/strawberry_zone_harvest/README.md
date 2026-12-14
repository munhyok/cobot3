# strawberry_zone_harvest

`1m_test_v2` 맵에서 구역마다 멈춰서 수확하는 패키지입니다. 주행 중에는 탐지하지 않습니다.
복도를 같은 길이의 구역으로 나누고, 각 구역 중앙에 멈춘 뒤 팔만 돌려 양쪽 베드를 수확합니다.

개선판은 [`strawberry_zone_harvest_v2`](../strawberry_zone_harvest_v2)에 있습니다.
v2에는 카메라 항상 위, 자르는 순서 표시, 딸기 늘어짐 수정, 구역 미세 정렬이 들어 있습니다.

## 흐름

```
zone_patrol: 다음 구역 정지 위치로 NavigateToPose
  -> 정지 안정화 (|v| < 0.005 m/s 또는 5 s)
  -> /zone/active_id, /robot/world_pose 발행
harvest_coordinator_v2: 구역의 쪽(left/right)마다
  -> 관측 자세 3개 (정면, J1 +15°, J1 -15°)
  -> 자세마다 /vision/get_grasp_point
  -> 처음 보는 딸기만 /motion/harvest_stem (3 cm 안이면 같은 딸기로 보고 건너뜀)
  -> Home 자세 -> /nav/resume_patrol
zone_patrol: 다음 구역
```

## 구성

| 경로 | 내용 |
|---|---|
| `strawberry_zone_harvest/zone_patrol_node.py` | 구역 순회 노드 (`zone_patrol`) |
| `strawberry_zone_harvest/harvest_coordinator_v2_node.py` | 구역 수확 코디네이터 (`harvest_coordinator_v2`) |
| `strawberry_zone_harvest/zone_config.py` | `zones_v2.yaml`을 읽어 구역·관측 자세 계산 (ROS 의존 없음) |
| `strawberry_zone_harvest/approach_planner.py` | 카메라가 그리퍼 위인 수확 접근 자세 계획 |
| `config/zones_v2.yaml` | 구역, 복도, 팔 자세, 지도·USD 생성 설정 |
| `maps/farm_v2.{pgm,yaml}` | Nav2 정적 지도 (`tools/build_v2_assets.py`로 생성) |
| `launch/zone_harvest_v2.launch.py` | 통합 런치 |
| `tools/build_v2_assets.py` | 지도와 구역 시각화 USD 레이어 생성 |
| `tools/run_cut_sim.py` | Isaac Sim 실행 + 문혁 절단 물리 적용 |

## 실행

Isaac Sim (ROS를 source하지 않은 터미널)

```bash
isaac_ros
isaac_python ~/Desktop/cobot3/ros_ws/src/integration/strawberry_zone_harvest/tools/run_cut_sim.py
# 옵션: --cut-zones aisle0_z1 aisle0_z2  --stem-flexibility medium|soft  --headless  --no-play
```

GUI에서 USD를 열고 Play만 누르면 절단 로직이 돌지 않습니다. 반드시 이 스크립트로 실행하세요.
Stop(■)을 누르면 잘린 딸기와 줄기가 원래대로 돌아갑니다.

ROS

```bash
cd ~/Desktop/cobot3/ros_ws
colcon build --packages-select strawberry_zone_harvest
source install/setup.bash
ros2 launch strawberry_zone_harvest zone_harvest_v2.launch.py   # use_sim_time 기본값 false 그대로
ros2 run rqt_image_view rqt_image_view /grasp_service_image   # 파지점 (주황색 원)
```

런치 인자: `use_sim_time`, `map`, `nav2_params_file`(기본 `taewon_nav_vision/config/nav2_params.yaml`),
`zones_file`, `min_ripeness`(0.5), `launch_detector`(true), `detector_python`.

런치가 띄우는 것: Nav2(map_server, controller, planner, behavior, bt_navigator, lifecycle_manager),
`tf_broadcaster`(base_link -> m0609_base), `zone_patrol`, `harvest_coordinator_v2`,
`robot_control_adapter`, `gripper_cutter_ctrl`, `strawberry_motion_node`, 탐지기.

## 지도·USD 다시 만들기

`zones_v2.yaml`의 구역이나 장애물을 바꿨다면 다시 만듭니다.

```bash
cd ~/Desktop/cobot3/ros_ws/src/integration/strawberry_zone_harvest
python3 tools/build_v2_assets.py --zones config/zones_v2.yaml --map-out maps/farm_v2 \
    --usd-out ~/Desktop/cobot3/world/1m_test_v2_zones.usda --base-usd ./1m_test_v2.usd
```

생성된 USD는 원본 `1m_test_v2.usd`를 subLayer로 불러올 뿐이고, 원본은 수정하지 않습니다.
더하는 것: 구역 시각화(`/World/ZoneViz`), map->odom 보정, 카메라 TF, camera_info, joint_states,
베드 높이 +0.3 m, 그리퍼 교체.

## 토픽·서비스

| 노드 | 종류 | 이름 |
|---|---|---|
| zone_patrol | 액션 클라이언트 | `navigate_to_pose` |
| zone_patrol | 발행 (latched) | `/zone/active_id`, `/robot/world_pose` |
| zone_patrol | 서비스 | `/nav/resume_patrol` |
| zone_patrol | 구독 | `/odom`, TF map->base_link |
| harvest_coordinator_v2 | 발행 | `/adapter/arm_joint_target` |
| harvest_coordinator_v2 | 구독 | `/joint_states`, `/zone/active_id`, `/robot/world_pose` |
| harvest_coordinator_v2 | 클라이언트 | `/vision/get_grasp_point`, `/motion/harvest_stem`, `/nav/resume_patrol` |

## 주요 설정 (`config/zones_v2.yaml`)

- `segments`: 딸기 분포 x 범위와 복도당 구역 수 (기본 2구역, 0.62 m씩)
- `aisles`: 복도 y, 진행 방향, 베드가 있는 쪽 (지그재그 순서)
- `arm.home_pose_deg`: 주행 중 자세
- `arm.scan_pose_left_deg`, `right_j1_offset_deg`, `scan_j1_offsets_deg`: 관측 자세
- `arm.harvest_tool_roll_deg`: 수확 접근 자세 roll (180°로 카메라를 그리퍼 위에 둠)
- `arm.arm_speed_deg_s`, `command_hz`: 관절 직선 보간 속도
- `arm.harvest_motion`: `strawberry_harvest/config/harvest_params.yaml`과 같아야 함

## 테스트

```bash
cd ~/Desktop/cobot3/ros_ws/src/integration/strawberry_zone_harvest
python3 -m pytest test -q
```
