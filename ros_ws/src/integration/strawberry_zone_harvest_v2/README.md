# strawberry_zone_harvest_v2

[`strawberry_zone_harvest`](../strawberry_zone_harvest)를 복사해서 개선한 패키지입니다.
기본 흐름(구역마다 정지 -> 팔만 돌려 양쪽 베드 수확)은 같습니다.
원본과 노드 이름이 같으므로 두 런치를 동시에 띄우지 마세요.

## v1에서 바뀐 점

### 1. 카메라가 항상 그리퍼 위

- 시작할 때 팔을 Home 자세(카메라가 그리퍼보다 약 19 cm 위)로 먼저 옮깁니다.
  그 다음 `/zone/arm_ready`를 발행하고, 그 신호가 와야 순회를 시작합니다.
- 관측 자세 -> 사전 접근 -> 직선 접근 -> 절단 -> 후퇴 -> 관측 자세 복귀까지 경로 전체를 FK로 검사합니다.
  카메라 z와 그리퍼 중심 z의 차이가 `min_camera_above_m`(2 cm) 이상인 yaw 후보만 씁니다.
- IK warm start는 관측 자세입니다. `goal.backup_joints`로 모션 노드에도 같은 값을 넘겨,
  모션 노드가 같은 해를 계산하게 합니다.
- 딸기 하나를 자를 때마다 관측 자세로 돌아갑니다. 그래야 다음 딸기도 같은 출발 자세에서 계획됩니다.
- 카메라가 위인 경로가 없는 딸기는 자르지 않고 건너뜁니다.
- 카메라 위치(`camera_offset_link6_m`)는 `world/1m_test_v2_zones.usda`에서 link_6 기준으로 잰 값입니다.

### 2. 자르는 순서 표시

- `/grasp_service_image`의 주황색 원 왼쪽에 실제 자르는 순서 `#1`, `#2`…를 그립니다.
  결과는 `/zone/harvest_order_image`로 발행합니다. 번호는 구역 안에서 이어집니다.
- 이미 시도한 딸기는 `dup`, 카메라가 위인 경로가 없는 딸기는 `X`로 회색 표시합니다.

```bash
ros2 run rqt_image_view rqt_image_view /zone/harvest_order_image
```

### 3. 딸기 늘어짐 수정 (`tools/run_cut_sim.py`)

- 원인: 절단 물리(`PlantVariantCutter`)는 딸기를 아주 약한 D6 드라이브(0.00025 N·m/deg)로 매달고,
  딸기가 움직인 만큼 줄기(Stalk) 메시 아래쪽을 끌어당깁니다. Play하면 비스듬히 달린 딸기가
  중력에 처지고, 그만큼 과육 위 줄기가 늘어나 보입니다. 절단 물리가 붙은 식물에서만 생깁니다.
- 수정: 잘리기 전 딸기는 중력을 끕니다. 드라이브 목표가 원래 자세라 그대로 멈춰 있고,
  니퍼에 밀리면 여전히 부드럽게 휩니다. 잘리는 순간 그 딸기만 중력을 켜서 떨어지게 합니다.
- Play 후 `--sag-report-s`초(기본 3초)에 `딸기 처짐 최대 … mm`를 출력합니다.
- 예전 동작과 비교하려면 `--fruit-gravity-before-cut`을 붙입니다.
- 화면 없이 실행해서 확인한 결과(aisle0_z1, 딸기 16개, Play 3초 후 처짐):
  중력을 켜면 최대 1158 mm(딸기가 떨어져 나감), 끄면 16개 중 14개는 0 mm, 1개는 5 mm, 1개(`Truss_2_Fruit_1_8`)는 24 mm.
  남은 2개는 원인을 아직 모릅니다(다른 충돌체와 겹친 것으로 추정).

### 시작 크래시 방지 (`tools/run_cut_sim.py`)

- 앱이 다 뜨기 전에 스테이지를 열면, 여는 중 첫 update에서 Isaac OmniGraph(`omni.graph.image.core`)가
  간헐적으로 크래시합니다. v1 스크립트에서도 똑같이 났습니다.
- 스테이지를 열기 전에 `app.update()`를 `--warmup-updates`번(기본 30) 돌립니다.
  2026-12-14 시험: 이 단계 없이 7번 중 6번 크래시, 넣은 뒤 7번 모두 정상.

### 4. 구역 정렬

- Nav2 도착 허용오차를 줄였습니다 (`config/nav2_params_v2.yaml`).
  위치 0.15 m -> 0.05 m, 방향 0.25 rad -> 0.10 rad.
- Nav2 도착 후 `zone_patrol`이 map->base_link TF를 보고 `cmd_vel`로 직접 맞춥니다.
  목표점 쪽으로 돌고, 직진하거나 후진한 뒤, 구역 방향으로 회전합니다.
  기본 목표는 위치 1 cm, 방향 1°입니다. 30초 안에 못 맞추면 경고만 남기고 진행합니다.
- 정렬 전후 오차와 정지 시 오차를 로그로 남깁니다.

### 5. Isaac Play / Pause / Stop 따라가기

`isaac_ws/isaacpjt/M0609/basic/L5_main_loop_*.py`의 메인 루프 패턴(Stop을 감지해 두고 다음 Play 때 처음부터, Play 중에만 제어)을 ROS 노드까지 넓혔습니다.

- `tools/run_cut_sim.py`가 타임라인 상태를 `/sim/state`(`std_msgs/String`, latched)로 냅니다. 값은 `playing`, `paused`, `stopped`이고, 바뀔 때 바로, 그리고 1초마다 다시 냅니다.
- **Pause**: 그 자리에서 대기합니다.
  - `zone_patrol`은 주행 중이면 Nav2 Goal을 취소하고, Play하면 같은 구역으로 다시 출발합니다.
  - 코디네이터는 팔 보간과 다음 명령을 멈춥니다.
  - 정렬·안정화·도달 대기 같은 시간 제한도 멈춥니다(재생 시간으로 잼).
- **Stop**: 하던 일을 취소합니다.
  - 주행 Goal과 수확 Goal을 취소하고 `/zone/arm_ready`를 false로 내립니다.
  - 순회는 첫 구역으로 되돌아가고, 취소한 구역의 주행 재개는 하지 않습니다.
- **Stop 다음 Play**: 처음부터 다시 합니다. 코디네이터가 팔을 Home으로 옮기고 arm_ready를 내면, 첫 구역부터 출발합니다.
- `/sim/state`를 한 번도 받지 못했으면 계속 재생 중으로 봅니다. 그래서 `run_cut_sim.py` 없이 띄워도 예전처럼 동작합니다.
  끄려면 두 노드에 `follow_sim_state:=false`를, Isaac 쪽에 `--no-sim-state`를 줍니다.
- **한계**: 문혁 `strawberry_motion_node`는 수정하지 않았습니다. 이미 시작된 수확 동작(접근 → 절단 → 후퇴, 약 4초)은 Pause·Stop 중에도 명령을 끝까지 보냅니다. Isaac이 멈춰 있으면 팔은 움직이지 않습니다.

### 6. 카메라 기울어짐 수정, 관측 6방향, 자세마다 3번 탐지

- **카메라 기울어짐**: 공용 맵 `world/1m_test_v2.usd`의 `/World/M0609/angle_bracket/realsense_d455`
  `xformOp:rotateZYX`가 `(-90, -25, -90)`이었습니다. 이 -25°는 카메라를 시선 축 기준으로 25° 돌려서,
  사진이 기울어져 찍혔습니다. `(-90, 0, -90)`으로 고쳤습니다(맵에서 바뀐 것은 이 한 줄).
  - 고친 뒤 link_6 기준 카메라: 위치 `(-0.0115, -0.0550, 0.0526)` m, 시선 = 툴 +Z, 영상 위쪽 = 툴 +Y.
    `zones_v2.yaml`의 `camera_offset_link6_m`도 이 값으로 바꿨습니다.
  - 공용 맵이라 v1과 다른 팀원 작업에도 영향이 있습니다. v1 관측 자세(J6 58.9°)는 -25°에 맞춰 정한 값이라
    v1에서는 이제 사진이 25° 기울어 보입니다.
- **관측 6방향**: 쪽마다 베드를 좌우 3 × 위아래 2 = 6방향으로 봅니다(`arm.scan_poses_left_deg`).
  - 카메라 위치 m0609_base `(0, 0, 0.60)` m 고정, 방위 -15° / 0° / +15°, 아래로 22° / 32°.
  - 6자세 모두 영상 위쪽 = 월드 위쪽, 카메라가 그리퍼보다 21 mm(22°) / 55 mm(32°) 위, 자세 사이 이동 중에도 21 mm 이상.
  - 팔은 +Y 0.25 m까지만 나갑니다(베드 가장자리 0.38 m).
  - 계산으로 aisle0_z1·z2 딸기 98개가 모두 시야 안에 들고 그 자세에서 수확 계획이 됩니다. 잎·거터 가림은 계산하지 않았습니다.
  - 순서는 22° 줄 -15 → 0 → +15, 32° 줄 +15 → 0 → -15 (지그재그). 오른쪽 베드는 J1만 -180°.
  - `scan_poses_left_deg`를 지우면 v1처럼 `scan_pose_left_deg` + `scan_j1_offsets_deg`를 씁니다.
- **자세마다 3번 탐지**: 한 장만 보면 같은 자세에서도 탐지가 0개 ↔ 3개로 바뀌어 딸기를 놓쳤습니다.
  관측 자세마다 `/vision/get_grasp_point`를 0.3초 간격으로 3번 부르고, 같은 딸기(`duplicate_tol_m` 안)는 하나로 합칩니다.
  로그 예: `탐지 3회 파지점 [0, 2, 1] -> 합쳐서 2개`. 순서 이미지는 첫 응답 이미지에 합친 점을 모두 그립니다.

## 흐름

```
harvest_coordinator_v2: 팔 -> Home (카메라 위) -> /zone/arm_ready
zone_patrol: arm_ready 대기 -> 구역 정지 위치로 NavigateToPose
  -> 미세 정렬 (cmd_vel) -> 정지 안정화 -> /zone/active_id, /robot/world_pose
harvest_coordinator_v2: 쪽(left/right)마다 관측 자세 6개 (좌우 3 x 위아래 2)
  -> /vision/get_grasp_point 3번 -> 같은 딸기 합치기 -> 순서 이미지 발행
  -> 새 딸기마다: 카메라-위 경로 계획 -> #n 표시 -> /motion/harvest_stem -> 관측 자세 복귀
  -> Home -> /nav/resume_patrol
```

## 실행

Isaac Sim (ROS를 source하지 않은 터미널)

```bash
isaac_ros
isaac_python ~/Desktop/cobot3/ros_ws/src/integration/strawberry_zone_harvest_v2/tools/run_cut_sim.py
# 옵션: --cut-zones aisle0_z1 aisle0_z2  --stem-flexibility medium|soft
#       --fruit-gravity-before-cut  --sag-report-s 3  --headless  --no-play
```

ROS

```bash
cd ~/Desktop/cobot3/ros_ws
colcon build --packages-select strawberry_zone_harvest_v2
source install/setup.bash
ros2 launch strawberry_zone_harvest_v2 zone_harvest_v2.launch.py   # use_sim_time 기본값 false 그대로
ros2 run rqt_image_view rqt_image_view /zone/harvest_order_image
```

`use_sim_time:=true`는 쓰지 마세요. 이 월드는 `/clock`을 발행하지 않고 영상·TF·joint_states를 시스템 시간으로 냅니다.
`true`로 띄우면 ROS 시계가 0에 멈춥니다. 그러면 `robot_control_adapter` 타이머가 돌지 않아 팔이 움직이지 않고,
`/zone/arm_ready`가 나오지 않아 순회도 시작되지 않습니다.
확인: `ros2 topic echo --once /clock`이 "not published"이면 `false`(기본값)로 실행합니다.

런치 인자: `use_sim_time`, `map`, `nav2_params_file`(기본 `config/nav2_params_v2.yaml`),
`zones_file`, `min_ripeness`(0.5), `launch_detector`(true), `detector_python`.

## 구성

| 경로 | 내용 |
|---|---|
| `strawberry_zone_harvest_v2/zone_patrol_node.py` | 구역 순회 + arm_ready 대기 + 미세 정렬 (`align_command`) |
| `strawberry_zone_harvest_v2/harvest_coordinator_v2_node.py` | 시작 자세, 구역 수확, 순서 이미지 |
| `strawberry_zone_harvest_v2/approach_planner.py` | 카메라-위 접근 계획과 경로 전체 카메라 높이 검사 |
| `strawberry_zone_harvest_v2/order_overlay.py` | 순서 라벨 그리기, 투영, 이미지 변환 (ROS 의존 없음) |
| `strawberry_zone_harvest_v2/zone_config.py` | `zones_v2.yaml` 읽기 (카메라 설정 추가) |
| `config/zones_v2.yaml` | 구역·팔 설정 (`camera_offset_link6_m`, `min_camera_above_m` 추가) |
| `config/nav2_params_v2.yaml` | `taewon_nav_vision` Nav2 설정 복사본 (허용오차만 변경) |
| `tools/run_cut_sim.py` | Isaac Sim 실행 + 절단 물리 + 딸기 중력 처리 |
| `tools/build_v2_assets.py` | 지도·구역 USD 레이어 생성 (v1과 같음) |

## v2에서 추가된 토픽·파라미터

| 노드 | 종류 | 이름 |
|---|---|---|
| harvest_coordinator_v2 | 발행 (latched) | `/zone/arm_ready` (`std_msgs/Bool`) |
| harvest_coordinator_v2 | 발행 | `/zone/harvest_order_image` (`sensor_msgs/Image`, bgr8) |
| harvest_coordinator_v2 | 구독 | `/grasp_service_image`, `/camera/color/camera_info`, TF |
| zone_patrol | 구독 | `/zone/arm_ready` |
| zone_patrol | 발행 | `/cmd_vel` (미세 정렬 중에만) |

harvest_coordinator_v2

| 이름 | 기본값 | 설명 |
|---|---|---|
| `init_arm_on_start` | `true` | 시작 시 Home으로 옮긴 뒤 arm_ready 발행 |
| `service_image_topic` | `/grasp_service_image` | 탐지기 서비스 이미지 |
| `camera_info_topic` | `/camera/color/camera_info` | 투영용 K |
| `order_image_topic` | `/zone/harvest_order_image` | 순서 이미지 출력 |
| `service_image_wait_s` | `1.0` | 응답과 같은 시각의 이미지를 기다리는 시간 |
| `captures_per_pose` | `3` | 관측 자세마다 탐지 서비스 호출 횟수 (결과를 합침) |
| `capture_interval_s` | `0.3` | 탐지 호출 사이 대기 (새 카메라 프레임) |
| `follow_sim_state` | `true` | `/sim/state`로 Pause·Stop 따라가기 (zone_patrol도 같음) |

zone_patrol

| 이름 | 기본값 | 설명 |
|---|---|---|
| `wait_arm_ready` | `true` | arm_ready 전에는 출발하지 않음 |
| `align_enabled` | `true` | Nav2 도착 후 미세 정렬 |
| `align_xy_tol_m` | `0.01` | 위치 허용오차 |
| `align_yaw_tol_deg` | `1.0` | 방향 허용오차 |
| `align_max_lin_mps` | `0.05` | 최대 직진 속도 |
| `align_max_ang_radps` | `0.25` | 최대 회전 속도 |
| `align_kp_lin`, `align_kp_ang` | `1.0`, `1.5` | 비례 이득 |
| `align_timeout_s` | `30.0` | 정렬 시간 제한 |

## 테스트

```bash
cd ~/Desktop/cobot3/ros_ws/src/integration/strawberry_zone_harvest_v2
source /opt/ros/jazzy/setup.bash && source ../../../install/setup.bash
python3 -m pytest test -q
```

56개 테스트가 있습니다. 경로 전체 카메라 높이, v1 계획이 카메라를 내리는 경우(회귀 확인),
순서 라벨 위치·색, 시작 자세 후 arm_ready, arm_ready 전 출발 안 함, 차동 구동 정렬 수렴,
Pause·Stop 따라가기, 관측 6방향(영상 똑바로·카메라 위), 탐지가 깜빡여도 3번 합쳐 수확하는지를 확인합니다.

## 아직 확인 안 된 것

- Isaac Sim에서 직접 돌려보지 않았습니다 (단위·노드 테스트만 통과).
- 실행 중에 `disableGravity`를 바꾸는 게 PhysX에 바로 반영되는지 확인해야 합니다.
  `딸기 처짐 최대` 로그와 잘린 딸기가 떨어지는지 보세요.
- 수확 중 로봇 몸체가 밀리는 것은 다루지 않습니다. 정렬은 구역 도착 때만 합니다.
- 카메라 기울기 수정과 관측 6방향은 FK·시야 계산으로만 확인했습니다. Isaac에서 실제 영상이 똑바른지,
  잎·거터에 가리지 않는지, 3번 탐지로 관측 시간이 얼마나 늘어나는지 확인해야 합니다.
