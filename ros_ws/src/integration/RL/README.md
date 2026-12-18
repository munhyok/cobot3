# integration_rl (폴더 `integration/RL`)

`integration_v3` 를 통째로 복사한 패키지에서 **수확 모션의 "사전 접근점 → 딸기" 접근 구간만 강화학습(RL) 정책으로** 바꿨다.
주행·정차·관측·탐지·경로 계획·사전 접근 이동·절단(재시도 포함)·후퇴·적재·교환은 모두 integration_v3 / 문혁 규칙 기반 그대로다.
다른 PC 에서도 같은 결과가 나오도록 모델 파일과 추론 코드를 패키지 안에 넣었다 (torch 불필요, numpy 만).

- 설계·플로우차트: `docs/flowchart/RL/20261217_integration_RL_설계_플로우차트.md`
- 모델: `pc2_v4_oc_seed7.npz` (v4 named Option-Critic, 학습 환경 평가 수확 76.0%, 상위 정책 approach 100%)
  - 읽는 순서: `rl_model_path` 파라미터 → **`ros_ws/src/RL/RL_integration/pc2_v4_oc_seed7.npz`** → 패키지 `models/` 복사본(다른 PC 대비).
    기동 로그 `[RL] 정책 (workspace|package|param) <경로>` 로 실제로 쓴 파일을 확인한다.
  원본 `~/shared/strawberry_hrl/pc2_v4_oc_seed7.pt` → `RL/tools/export_policy_npz.py` 로 변환 (md5 `4b952f33…`)
- integration_v3 와 노드 이름이 같으므로 **두 런치를 동시에 띄우지 말 것.**

## 무엇이 바뀌었나

| 파일 | 내용 |
|---|---|
| `integration_rl/rl_motion_node.py` | 문혁 `strawberry_motion_node.py` 복사본. 접근 구간만 RL 로 분기 (`rl_enabled`). 원본 규칙 코드는 들여쓰기 외 변경 없음 |
| `integration_rl/rl_core.py` | 관측 40차원·행동 변환·접근 판정·미숙 딸기 선택 (순수 numpy) |
| `integration_rl/rl_policy.py` | `.npz` numpy 추론 (`RL/hrl_harvest/npz_policy.py` 복사) |
| `models/pc2_v4_oc_seed7.npz` | 정책 가중치 |
| `launch/*.launch.py` | 모션 노드를 `integration_rl rl_motion_node` 로 교체 (노드 이름은 `strawberry_motion_node` 유지 → `harvest_params.yaml` 규칙 설정 그대로 적용) |
| 그 외 | 패키지 이름 `integration_v3` → `integration_rl` (import·launch·setup). DB `source_id` 문자열과 설명 문구는 그대로 |

## RL 접근 동작

1. goal 수신 직후(팔 = 관측 자세) `/vision/get_grasp_point` 를 `min_ripeness=0` 으로 1회 호출 → 숙도 < `rl_unripe_threshold` 인 딸기 중 목표 근처 4개를 장애물 스냅샷으로 사용 (비전).
2. 규칙 기반 사전 접근 이동 (원본 그대로) → 니퍼 0.90 rad 개방.
3. 1/30 s 마다: 관측 40차원 → 상위 정책(π_Ω) 이 고른 옵션의 actor → TCP 목표(1스텝 ≤ 1 cm, yaw ≤ 0.05 rad) → IK → `/adapter/arm_joint_target`.
   - **진동 방지** (2026-12-17 실측 후 추가): IK 결과를 그대로 보내면 한 스텝(1/30 s)에 관절이 최대 13° (≈400°/s) 튀어
     MiR 가 넘어졌다. 한 스텝 관절 변화 중 최댓값이 `rl_max_joint_speed_deg_s`/30 을 넘으면 **모든 관절을 같은 비율로** 줄이고
     (관절별로 따로 자르면 손목이 틀어져 cam_below), 60 Hz 로 나눠 보간해 보낸다. IK 시작값·제한 기준은 직전 명령.
     기구학 폐루프(목표 20개): 15°/s 에서 20/20 성공, 성공까지 중앙 50 스텝(≈1.7 s), 스텝당 최대 0.5°.
   - **손목 가지 맞추기** (2026-12-17 추가): 같은 툴 자세라도 손목이 뒤집힌 관절 배치(J4≈±180°)는 정책이 본 적 없는 입력이라
     접근이 발산한다 (기구학 폐루프: 뒤집힌 가지 timeout 22 cm, 정상 가지 51 스텝 성공). RL 이 켜져 있고 warm start 가 없거나
     뒤집혀 있으면 사전 접근 IK 를 학습 리셋 seed(`TRAINING_IK_SEED_DEG`, J1 만 베드 방향으로 회전)로 푼다.
   - **베드 방향 프레임**: 학습은 베드가 로봇 +x(J1≈0), 통합은 베드가 m0609_base ±y(관측 J1=±90°). 베이스를 z 축으로 ±90° 돌린 프레임에서 관측·행동을 계산한다 (`rl_frame_mode=side`).
4. TCP−목표 ≤ 2.5 cm 이고 yaw 오차 ≤ 10° 면 원본 절단 단계로. 카메라가 TCP 보다 2 cm 미만 위 / 300 스텝 / IK 연속 실패면
   니퍼를 열고 **사전 접근 자세로 돌아가 RL 접근을 다시** 한다 (`rl_max_attempts`, 기본 총 3번, 미숙 딸기 스냅샷은 처음 것 재사용).
   3번 다 실패하면 니퍼 열고 후퇴, `fail_reason=RL_*`, `reapproach_count` = 재시도 횟수.
5. **최종 진입 모드 `rl_final_mode`**
   - `rule_line` (기본, 지금 모델): RL 이 허용치(2.5 cm) 안에 들어오면 남은 거리를 규칙 기반 직선으로 목표까지 진입한 뒤 절단.
     2026-12-17 실측: RL 이 2.4~2.5 cm 에서 멈춘 4건 중 2건이 절단 미감지 → 원본처럼 목표 위치까지 넣기 위해 추가.
   - `none` (B 모델용): RL 이 멈춘 곳에서 바로 절단. 허용치를 줄여(예 1.2 cm) 다시 학습한 모델에 쓴다.
6. **Isaac Play/Pause/Stop 따라가기** (`rl_follow_sim_state`, 기본 true, `/sim/state`): RL 접근 중 Pause 면 스텝·시간을 멈추고 기다리며,
   Stop 이면 접근을 중단한다(`RL_SIM_STOPPED`, 재시도 안 함). 재시도 복귀 이동도 Pause 가 풀린 뒤 시작한다.
   (사전 접근 이동·절단·후퇴는 원본 규칙 코드라 이전과 같이 Pause 를 따르지 않는다.)
7. 절단·재시도·후퇴는 원본 규칙 (후퇴 경로는 RL·최종 진입이 끝난 자세 기준으로 다시 계획).
8. 로그 `[RL] step=…` 에 **명령-실제 관절 차이**(지금/최대)를 찍는다. 크게 벌어지면 팔이 명령을 못 따라가는 것 (접촉·관절 한계 의심).
- 상위 정책이 observe·push 를 고르면 경고 후 approach 로 대체한다 (이 노드는 접근 중 장애물을 실시간으로 다시 보지 않으므로 push 종료 판정을 할 수 없음). 학습 환경 평가에서는 approach 100% 였다.

## 실행

```bash
# 빌드
cd ~/Desktop/cobot3/ros_ws
colcon build --packages-select integration_rl
source install/setup.bash

# Isaac (ROS 를 source 하지 않은 새 터미널) — integration_v3 와 같은 월드
# isaac_ros 를 먼저 해야 Isaac 내장 rclpy 가 로드되어 /joint_states·/tf 가 나온다
# (빠뜨리면 "ROS 브리지 비활성 (rclpy 없음)" → 코디네이터가 "/joint_states 대기" 에서 멈춤)
isaac_ros
isaac_python ~/Desktop/cobot3/ros_ws/src/integration/RL/tools/run_full_cycle_sim.py

# ROS — RL 접근
ros2 launch integration_rl full_cycle_mir250.launch.py
# 비교용 — 같은 패키지에서 원본 규칙 접근
ros2 launch integration_rl full_cycle_mir250.launch.py rl_enabled:=false
# B 모델(허용치 축소 재학습)로 바꿀 때 — 최종 직선 진입 끄기
ros2 launch integration_rl full_cycle_mir250.launch.py rl_model_path:=<B 모델 .npz> rl_final_mode:=none rl_approach_tol_m:=0.012
```

런치 인자 (추가분): `rl_enabled` (기본 true), `rl_model_path` (기본 패키지 모델), `rl_final_mode` (기본 rule_line),
`rl_approach_tol_m` (기본 0.025), `min_ripeness` → `rl_unripe_threshold` 로도 전달.

`rl_motion_node` RL 파라미터 (기본값): `rl_control_hz` 30, `rl_max_steps` 300, `rl_frame_mode` side, `rl_approach_tol_m` 0.025,
`rl_approach_yaw_tol_deg` 10, `rl_min_camera_above_m` 0.02, `rl_ik_fail_max` 5, `rl_max_attempts` 3,
`rl_max_joint_speed_deg_s` 15 (진동 방지, 원본 사전 접근 속도와 같음, 0 = 제한 없음), `rl_action_smoothing` 1.0 (1 = 끔),
`rl_final_mode` rule_line, `rl_final_speed_mps` 0.02, `rl_follow_sim_state` true, `sim_state_topic` /sim/state, `rl_vision_service` /vision/get_grasp_point,
`rl_vision_timeout_s` 5, `rl_unripe_threshold` 0.7, `rl_same_berry_radius_m` 0.02, `rl_fruit_center_offset_m` 0.0
(목표·장애물이 같은 검출기의 파지점이라 상대 위치가 학습과 같아지도록 0).

## 확인한 것 (2026-12-17)

| 항목 | 결과 |
|---|---|
| 관측·행동 변환 = 학습 코드(torch) | 50 표본 최대 오차: 관측 8.9e-8, link_6 목표 1.0e-7 |
| 기구학 폐루프 (물리 없음, 장애물 없음, 목표 20개씩) | 베드 방향 프레임: 왼쪽 20/20, 오른쪽 20/20 성공 · 프레임 회전 없이: 0/40 (전부 시간 초과) |
| 단위 테스트 `test/test_rl_core.py`, `test_rl_policy.py` | 14 통과 |
| 복사한 integration_v3 테스트 | 실패 목록이 원본 integration_v3 와 같은 집합 안 (원본도 zone_patrol·coordinator 타이밍 테스트 실패) |
| 노드 기동 | 모델 로드, `harvest_params.yaml` 적용, 액션 서버 준비 확인 |
| ROS 액션 + 가짜 로봇 (명령을 그대로 /joint_states 로 되돌림, Isaac 없음) | 학습 seed 로 사전 접근 → RL 61 스텝에 2.5 cm 도달 (20 스텝째 Pause 4 s 동안 대기 후 재개) → 최종 직선 진입 2.5 cm → 절단 단계 진입 (절단 서비스는 없어서 CUT_FAIL, 예상대로) |

**아직 확인 안 함**: Isaac 통합 시뮬레이션에서 실제 수확 (설계 문서 §8 2~4단계), 비전 미숙 딸기 위치 오차, m0609_base 높이가 학습 로컬 프레임(바닥 + 0.5543 m)과 같은지.

---

# integration_v3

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
- 카메라 위치(`camera_offset_link6_m`)는 `world/1m_test_integration_v2.usda`에서 link_6 기준으로 잰 값입니다.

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

## 흐름

```
harvest_coordinator_v2: 팔 -> Home (카메라 위) -> /zone/arm_ready
zone_patrol: arm_ready 대기 -> 구역 정지 위치로 NavigateToPose
  -> 미세 정렬 (cmd_vel) -> 정지 안정화 -> /zone/active_id, /robot/world_pose
harvest_coordinator_v2: 쪽(left/right)마다 관측 자세 3개
  -> /vision/get_grasp_point -> 순서 이미지 발행
  -> 새 딸기마다: 카메라-위 경로 계획 -> #n 표시 -> /motion/harvest_stem -> 관측 자세 복귀
  -> Home -> /nav/resume_patrol
```

## 실행

Isaac Sim (ROS를 source하지 않은 터미널)

```bash
isaac_ros
isaac_python ~/Desktop/cobot3/ros_ws/src/integration/integration_v3/tools/run_cut_sim.py
# 옵션: --cut-zones aisle0_z1 aisle0_z2  --stem-flexibility medium|soft
#       --fruit-gravity-before-cut  --sag-report-s 3  --headless  --no-play
```

ROS

```bash
cd ~/Desktop/cobot3/ros_ws
colcon build --packages-select integration_v3
source install/setup.bash
ros2 launch integration_v3 zone_harvest_v2.launch.py   # use_sim_time 기본값 false 그대로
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
| `integration_v3/zone_patrol_node.py` | 구역 순회 + arm_ready 대기 + 미세 정렬 (`align_command`) |
| `integration_v3/harvest_coordinator_v2_node.py` | 시작 자세, 구역 수확, 순서 이미지 |
| `integration_v3/approach_planner.py` | 카메라-위 접근 계획과 경로 전체 카메라 높이 검사 |
| `integration_v3/order_overlay.py` | 순서 라벨 그리기, 투영, 이미지 변환 (ROS 의존 없음) |
| `integration_v3/zone_config.py` | `zones_v2.yaml` 읽기 (카메라 설정 추가) |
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
cd ~/Desktop/cobot3/ros_ws/src/integration/integration_v3
source /opt/ros/jazzy/setup.bash && source ../../../install/setup.bash
python3 -m pytest test -q
```

37개 테스트가 있습니다. 경로 전체 카메라 높이, v1 계획이 카메라를 내리는 경우(회귀 확인),
순서 라벨 위치·색, 시작 자세 후 arm_ready, arm_ready 전 출발 안 함, 차동 구동 정렬 수렴을 확인합니다.

## 아직 확인 안 된 것

- Isaac Sim에서 직접 돌려보지 않았습니다 (단위·노드 테스트만 통과).
- 실행 중에 `disableGravity`를 바꾸는 게 PhysX에 바로 반영되는지 확인해야 합니다.
  `딸기 처짐 최대` 로그와 잘린 딸기가 떨어지는지 보세요.
- 수확 중 로봇 몸체가 밀리는 것은 다루지 않습니다. 정렬은 구역 도착 때만 합니다.
