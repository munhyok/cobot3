# strawberry_place

자른 딸기를 M0609(+커터 개조 RG2)로 적재 상자의 구역까지 옮겨 내려놓는 부분 (순서도 4.4의 팔 동작).
ROS 없이 도는 핵심 모듈과, 이를 액션으로 감싼 적재 노드 `place_controller`가 있다 (2026-12-14). 팔 실행은 아직 가짜 실행기뿐이다 (아래 "적재 노드").

## 동작 순서 (2026-12-12 기준)

1. 후퇴: 자른 자리에서 손끝 반대 방향으로 12 cm 직선 후퇴
2. 촬영 자세: 손목 D455가 상자 바닥 중심을 비스듬히 내려다보는 자세로 이동, 0.3 s 기다림
3. 측정: `strawberry_crate`가 상자 높이맵을 새로 잰다 (직전에 놓은 딸기 확인 포함). 계속 실패하면 측정 없이 진행
4. 예약: 채움 비율이 가장 낮은 구역과 파지 높이를 받는다
5. 이송 → 0.5 s 기다림 → 상자 자세 다시 확인
6. 2단 하강: 빠르게, 마지막 6 cm는 0.03 m/s (줄기를 쥐고 있어 딸기가 먼저 닿아 눕는다)
7. 놓기: 손가락을 0.99 rad까지만 벌림(약 10°) → 벌린 채 상승 → 상자 위에서 완전 개방
8. 장부 반영. 이 딸기가 들어갔는지는 다음 딸기의 3번 측정에서 확인된다

한 번에 걸리는 시간(계획값): 촬영 자세까지 약 3.7 s + 놓기 6~7 s.

## 기울여 놓기 (2026-12-13, 상자를 세로로 실었을 때)

상자 긴 변이 팔의 앞 방향이면 수직 자세로는 먼 열이 닿지 않는다 (간격 5 cm: 15구역 중 9, 10 cm: 6).
그래서 놓는 자세에 기울기 하나를 더했다. 위 순서 1 ~ 8은 그대로다.

- 손끝을 **팔에서 먼 쪽으로**, 손가락 축(상자 짧은 변) 둘레로만 기울인다. 방향은 상자 자세에서 계산한다.
- 기울기는 0°, 5°, … 35° 순으로 시도해 처음 되는 각을 쓴다. 대기 자세부터 놓을 때까지 그대로이고 **하강은 수직**이다.
- 파지점을 `0.065 × 0.5 × sin(기울기)` 만큼 팔 쪽으로 당긴다 (딸기 끝이 먼 벽 쪽으로 치우치는 것 보정, 0.5는 가정값).
- 손목 카메라(D455)를 충돌 구에 넣었다. 기울였을 때 두 손목 방향(0°/180°)이 다 되면 **카메라가 위로 가는 쪽**을 쓴다.
- 가로 배치(팔이 손가락 축 방향)에서는 기울이지 않는다 → 이전과 같은 동작.

| 시험 배치 (가정값) | 열별 기울기 (팔 쪽 → 먼 쪽) | 5열에서 파지점 당김 |
|---|---|---|
| 세로, 간격 5 cm | 0 · 0 · 0 · 15 · 25° | 14 mm |
| 세로, 간격 8 cm | 0 · 0 · 5 · 20 · 30° | — |
| 세로, 간격 10 cm | 0 · 0 · 10 · 20 · 35° | 16 ~ 19 mm (배치를 바꾸기 전 값) |
| 세로, 간격 12 cm | 0 · 0 · 10 · 25 · 35° | — |
| 세로, 간격 15 cm | 0 · 5 · 15 · 30° · **5열 3구역은 닿지 않음** | — |

수확 로봇과 적재 로봇 사이 간격(차체 앞 끝 ↔ 상자 바깥 면)이 12 cm까지는 15구역 모두 닿고, 15 cm에서는 가장 먼 열을 잃는다.

세로 배치의 치수는 장착 모델 `world/robot/novacarter_m0609_mounted.usd`를 Isaac에서 잰 값이다 (2026-12-14):

- 팔 베이스 = 차체 기준점(`chassis_link`, 구동 바퀴 축 가운데·바닥 높이)에서 뒤로 0.234 m, 높이 0.5543 m, 회전 없음
- 차체 앞 끝(구동 바퀴) = 기준점 앞 0.1407 m → 팔 베이스 → 앞 끝 **0.3747 m** (전에는 가정값 0.3625). 뒤 끝은 팔 뒤 0.3534 m
- 상자 안쪽 바닥 = 팔 베이스보다 **0.0513 m** 아래 (적재 로봇 덱 윗면 0.50 m는 `world/y_station` 설계값. 전에는 가정값 0.044)
- 차체 기준으로 받은 위치를 팔 기준으로 바꿀 때는 x에 0.234를 더한다 (아직 이 변환을 쓰는 코드는 없다)

파지점을 `link_6 + 0.244`로 맞춘 뒤(2026-12-14)의 값이다. 그 전(0.2198)에는 5 cm: 0·0·0·10·25°, 10 cm: 0·0·5·20·35°였다.

```mermaid
flowchart TD
    A[딸기를 자름] --> B[12 cm 후퇴 → 촬영 자세]
    B --> C{높이맵 측정 성공?}
    C -- 예 --> D[구역 예약: 채움 비율이 가장 낮은 구역]
    C -- "아니오 (재시도 후)" --> D2[측정 없이 예약: 한 층까지만]
    D --> E{상자 가득 참?}
    D2 --> E
    E -- "예 (구역이 다 찼거나 림 77 mm 초과)" --> X[상자 교환 요청]
    E -- 아니오 --> F[놓는 자세 찾기: 기울기 0° → 35°]
    F --> G{계획됨?}
    G -- "아니오" --> H[예약 해제 → 다른 구역]
    H --> D
    G -- 예 --> I[구역 위로 이송 → 0.5 s → 상자 자세 확인]
    I --> J[수직 하강: 빠르게 → 마지막 6 cm 천천히]
    J --> K[10°만 벌려 놓기 → 벌린 채 상승 → 완전 개방]
    K --> L[장부 반영. 들어갔는지는 다음 측정에서 확인]
```

Isaac Sim에서 맞춰야 하는 값과 확인할 것: [docs/task/isaac_checklist_2026-12-13.md](../docs/task/isaac_checklist_2026-12-13.md)

## 구성

| 파일 | 하는 일 |
|---|---|
| `core/arm_kinematics.py` | 관절 체인 FK, 수치 IK(세 점 오차 + 감쇠 최소제곱), 직선 경로 IK |
| `core/reachability.py` | 정차 위치별 도달 표 (구역마다 닿는지, 기울기, 손목 방향 0°/180°), 기울인 자세, 촬영 자세 후보, 캐시 |
| `core/collision_world.py` | 팔 충돌 구 + 손가락(닫힘/놓기 폭)·니퍼 팁·칼날·손목 카메라 + 매달린 딸기 ↔ 상자 벽·바닥·이웃 구역 더미 |
| `core/place_path.py` | 1단계 `plan_approach`(후퇴 → 촬영 자세), 2단계 `plan_place`(이송 → 하강 → 놓기 → 상승) |
| `core/place_sequence.py` | 측정 → 예약 → 계획 → 실행 순서와 예외 처리 (서비스·실행기는 꽂아 쓴다) |
| `config/arm_m0609_rg2.yaml` | 기본 RG2 팔 설정 (`scripts/generate_arm_config.py`가 URDF에서 생성) |
| `config/arm_m0609_rg2_cutter.yaml` | 커터 그리퍼용: TCP = 파지 위치(패드 중심), 손가락 구 제외 (`scripts/derive_cutter_config.py`) |
| `core/error_codes.py` | 이송 오류 코드 (`strawberry_crate.core.error_codes`와 같은 이름을 쓴다) |
| `place_bridge.py` | 노드가 쓰는 ROS 없는 부분: 단계 → 피드백, 결과 → `PlaceResult` 값, 상자 자세 신선도, 직전에 놓은 구역 기억, 가짜 팔 실행기(`TimedExecutor`) |
| `nodes/place_controller.py` | 적재 노드. 액션 `/harvest/place_berry`를 받아 `PlaceSequence`를 돌리고 측정·예약 서비스를 부른다 |

`core/`는 `strawberry_place/core/`를 줄여 쓴 것이다. 나머지 폴더:

| 파일 | 하는 일 |
|---|---|
| `scripts/generate_arm_config.py` | URDF + Lula 설명 YAML → `config/arm_<이름>.yaml` (팔 관절 체인, TCP, 충돌 구) |
| `scripts/derive_cutter_config.py` | `arm_m0609_rg2.yaml`(기본 RG2, 최대 개방) → `arm_m0609_rg2_cutter.yaml`(커터 개조 RG2, 놓기용) |
| `isaac/place_demo.py` | Isaac Sim 단독 실행: 딸기를 자른 자세에서 이어서 상자 구역에 내려놓는다 (ROS 없음) |
| `isaac/place_isaac.py` | `place_demo.py`의 Isaac 쪽 부품(장면, 물리 진행, 팔 실행기, 수확)을 떼어 낸 모듈. 전체 흐름 시험(`world/y_station/isaac_y_station_demo.py --harvest`)도 이것을 불러 쓴다. 계산은 팔 베이스 좌표로 하고 `T_BASE`로 월드와 오간다 |
| `isaac/place_demo_logic.py` | 위 시험에서 Isaac 없이 도는 부분: 팔·딸기·상자 배치, 자르는 자세, 실제 딸기 위치로 구역 높이 만들기 |
| `isaac/run_place_demo.sh` | Isaac Sim의 python으로 `place_demo.py`를 실행하는 래퍼 (`ISAAC_SIM_DIR`로 위치 지정) |
| `isaac/.gitignore` | `isaac/out/`(시험 결과 JSON)을 git에서 제외 |
| `test/_common.py` | 테스트 공통: 경로 설정, 팔 모델, 시험용 상자 배치, 실행 도구 |
| `test/test_<기능>.py` | 기능별 단독 테스트 (아래 표). `test_isaac_place_logic.py`는 `isaac/place_demo_logic.py`용 |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/strawberry_place` | ROS 2 파이썬 패키지 정의 (실행 이름은 아직 없음) |

높이는 모두 **파지 위치(패드 중심)의 상자 바닥 기준 높이**다.
- 대기 = 상자 깊이 0.077 + 매달린 딸기 0.065 + 여유 0.03 = 0.172 m
- 놓기 = 예약 응답의 `grasp_height` = 구역 최고 높이 + 0.042 m (빈 구역이면 니퍼 팁 끝이 바닥 위 10 mm)

## 기능별 단독 테스트

ROS·Isaac 없이 `python3`만으로 실행한다 (numpy, PyYAML 필요). 이 폴더에서 실행한다.

| 기능 | 실행 | 확인하는 것 |
|---|---|---|
| 기구학 | `python3 test/test_arm_kinematics.py` | URDF 치수와 FK 일치, IK 왕복, 뒤집힌 자세 거부, 직선 경로 |
| 도달 표·촬영 자세 | `python3 test/test_reachability.py` | 15구역 도달, 간격이 벌어지면 먼 줄부터 불가, 충돌 필터, 촬영 자세 IK, 캐시, 세로 배치의 열별 기울기·카메라 방향·이웃 더미 |
| 충돌 | `python3 test/test_collision_world.py` | 딸기 ↔ 벽·바닥, 니퍼 팁 ↔ 바닥, 벌린 손가락 ↔ 벽, 모서리 구역 통과, 카메라 구, 이웃 더미 상자 |
| 경로 | `python3 test/test_place_path.py` | 촬영 자세 도달·카메라 방향, 구간 순서·높이, 수직 하강, 놓는 각도, 속도·시간, 실패 코드, 먼 열 기울여 놓기·파지점 보정 |
| 노드 연결부 | `python3 test/test_place_bridge.py` | 단계 이름 → 피드백·진행률, 결과 → 메시지 값, 상자 자세 신선도, 요청 번호, 가짜 실행기로 전체 순서·취소(벌리기 전·후) |
| 순서 제어 | `python3 test/test_place_sequence.py` | 정상 흐름, 측정 실패 시 재시도·측정 없이 놓기, 재예약, 상자 자세 변화, 벌리기 전·후 실패, 중복 실행 방지 |

전체: `python3 -m pytest test -q`

가로 시험 배치(`test/_common.py`의 `CRATE_POSE`)는 알고리즘 시험용 고정값이다 (설계는 위의 세로 배치): 실제 상자(안쪽 바닥 455 × 280, 깊이 77 mm)를 가로로 놓고(긴 변이 팔의 좌우 방향),
상자 바닥이 팔 베이스보다 0.044 m 아래, 팔 베이스에서 상자 중심까지 0.5775 m (로봇과 상자 사이 간격 5 cm).
이 배치에서는 15구역 모두 닿는다. 간격이 10 cm 더 벌어지면 먼 줄부터 닿지 않는다.

## 적재 노드 (`place_controller`, 2026-12-14)

액션 `/harvest/place_berry`(`strawberry_crate_msgs/action/PlaceBerry`, 임시 패키지)를 받아 딸기 하나를 놓는다. 판단은 `PlaceSequence`가 하고 노드는 연결만 한다.

```bash
cd ~/cobot3/ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select strawberry_crate_msgs strawberry_crate strawberry_place
source install/setup.bash
ros2 run strawberry_place place_controller                      # --ros-args -p time_scale:=0.2 (가짜 팔 시간 배율)
python3 src/djshs2017/strawberry_place/test/ros_smoke_place_controller.py   # Isaac 없이 전체 흐름 시험 (13/13)
```

| 연결 | 채널 |
|---|---|
| 상자 자세 | `/<r>/crate_pose_in_arm` 구독. 0.5 s(`pose_max_age_sec`) 넘게 안 오면 `TF_INVALID` |
| 측정 | `/<r>/measure_crate` (PRE_SELECT). 직전에 놓은 구역을 `target_zone_index`로 보내 적재 확인을 겸한다 |
| 예약 · 풀기 · 확정 | `/farm/reserve_slot` (`allow_blind`, RELEASE `UNREACHABLE`, COMMIT `OCCUPIED`) |
| 결과 | 액션 Result + `/harvest/place_result` (`PlaceResult`) |

- 한 번에 하나만 받는다. 진행 중에 온 Goal, 모르는 `robot_id`, `release_gripper = false`는 거절한다.
- 같은 `task_id`를 다시 보내면: 이미 그리퍼를 벌린 작업은 앞 결과를 그대로 돌려준다. 벌리기 전에 멈춘 작업은 다시 한다.
- 취소: 벌리기 전이면 멈추고 예약을 푼다 (`status = CANCELED`, `holding_berry = true`). 벌린 뒤에는 끝까지 마무리한다.
- 이 딸기가 상자에 들어갔는지는 다음 딸기를 잴 때 확인된다 (`inside_known = false`). 안 들어왔으면 측정 노드가 높이맵에 `placement_result = NOT_FOUND`를 싣고, 장부 노드가 적재 수를 하나 줄인다.
- 그리퍼를 벌린 뒤 동작이 실패해도(`PLACEMENT_UNCERTAIN`) 장부에는 `OCCUPIED`로 확정한다. 실제로 없으면 위 확인에서 바로잡힌다.
- ⚠ 팔 실행기는 `executor:=fake`뿐이다: 팔을 움직이지 않고 구간 시간만 보내며, 작업마다 `start_joints_deg`(수확을 마친 자세)에서 시작한 것으로 본다.
- ⚠ `shoot_eyes_m`(촬영 위치 후보)과 `crate_inner_m`의 기본값은 세로 배치 가정값이다 (`isaac/place_demo_logic.py`와 같은 값).
- ⚠ `motion_lock_token`은 받기만 하고 확인하지 않는다.

## Isaac에서 자르기 → 놓기 이어 보기 (2026-12-14)

`isaac/place_demo.py` — 딸기를 자른 자세에서 이어서 `PlaceSequence`로 상자 구역에 내려놓는다 (ROS 없음).
로봇 USD·딸기 지그는 문혁 수확 시험(`ros_ws/src/munhyok/harvest_test`) 것을, 상자·딸기 모양은 호태식 것을 그대로 불러 쓴다.

```bash
ISAAC_SIM_DIR=/path/to/isaac-sim ./isaac/run_place_demo.sh --berries 3            # 화면 있음
ISAAC_SIM_DIR=/path/to/isaac-sim ./isaac/run_place_demo.sh --berries 3 --headless # 결과: isaac/out/place_demo_result.json
python3 test/test_isaac_place_logic.py                                             # Isaac 없이 도는 부분 (10개)
```

내려놓기만 상자가 찰 때까지 반복하려면 `--hold N` (수확을 건너뛰고, 자르는 자세와 같은 손 자세로 딸기를 쥔 상태에서 시작. 가득 참이면 멈춘다):

```bash
ISAAC_SIM_DIR=/path/to/isaac-sim ./isaac/run_place_demo.sh --hold 200 --keep-open
```

두 로봇을 세워 놓고 하려면 `--robots` (수확 로봇 = `world/robot/novacarter_m0609_mounted.usd`, 적재 로봇 = `world/y_station`의 MiR250 + 덱 컨베이어):

```bash
ISAAC_SIM_DIR=/path/to/isaac-sim ./isaac/run_place_demo.sh --robots --hold 200 --keep-open
```

- `--gap`은 이 모드에서 **두 로봇 사이 간격**(수확 로봇 앞 끝 ↔ 적재 로봇 차체 앞 끝), `--crate-rest`는 적재 로봇 차체 앞 끝 → 상자 중심
  (기본 0.40 = 덱 가운데, 허용 0.2725 ~ 0.5295)
- 놓기 계산이 쓰는 간격 = 로봇 간격 + 상자가 덱 안쪽으로 들어간 거리 (`place_demo_logic.RobotsLayout.crate_gap`). 덱 가운데면 13.75 cm가 더해진다
- 1차 범위: 두 차체는 세워 둔 상태(관절을 끄고 키네마틱), 팔은 월드에 고정, 상자는 덱 위에 잠긴 것으로 본다. 주행·도킹·상자 교환은 없다
- 적재 로봇은 덱의 열린 끝(상자가 드나드는 쪽)을 수확 로봇 쪽으로 둔다. Nova Carter 본체는 인터넷에서 받아 온다
- 시작할 때 도달 표를 만들어 닿지 않는 구역은 처음부터 후보에서 뺀다 (출력의 "도달 표" 줄). 모든 모드에 적용
- ⚠ 팔 링크에 `PhysxContactReportAPI`를 붙이면 Isaac 5.1에서 link_2 모양이 화면에서 갱신되지 않아 팔이 떠 보인다 → 붙이지 않는다
- 팔 ↔ 적재 로봇·자기 차체 접촉을 따로 센다 (요약의 "팔 ↔ 적재 로봇·자기 차체 접촉")

적재 로봇 2대(수확 로봇 앞 A, 뒤 B)는 `--loaders 2`:

```bash
ISAAC_SIM_DIR=/path/to/isaac-sim ./isaac/run_place_demo.sh --robots --loaders 2 --hold 200 --keep-open
```

- A를 먼저 채우고 가득 차면 B로 넘어간다 (`--first b`로 순서 바꿈). 상자마다 장부·도달 표가 따로다
- `--facing out`(기본): 두 적재 로봇이 수확 로봇을 등진다 → 스토퍼 쪽 끝이 수확 로봇을 향한다 (A는 앞으로, B는 뒤로 빠져나가는 운용).
  `--facing in`: 덱의 열린 끝이 수확 로봇을 향한다
- 뒤쪽은 팔 → 차체 뒤 끝이 0.3534 m로 앞(0.3747)보다 2 cm 가깝다. 뒤쪽 상자는 자리 좌표를 180° 돌려 "팔이 상자 −X 쪽"으로 맞춰 쓴다
  (`DemoServices.crate_pose`) → 구역 번호는 두 상자 모두 팔에서 먼 열이 4·9·14다
- `--max-per-crate N`: 상자 하나에 N개만 놓고 넘어간다 (넘어가기를 빨리 볼 때), `--shot PNG`: 끝 화면 저장
- 상자가 가득 차서 넘어갈 때 손에 든 딸기 1개는 그 자리에서 놓는다 (가득 참은 예약 단계에서야 알 수 있다)
- `--hold`에서는 "자른 점 너머 금지" 면(`plant_clearance`)을 끈다: 베드가 없고, 상자 쪽을 보고 쥐므로 그 면이 상자 쪽을 막는다
- Isaac 확인(12-14): `--loaders 2 --first b --hold 3` → B에 3/3. `--loaders 2 --hold 4 --max-per-crate 2` → A 2개, B 2개, 접촉 없음.
  B의 한 개는 목표 구역 3에서 55 mm 굴러 구역 2에 놓였고, 다음 딸기가 다시 구역 3으로 갔다

| 상자 자리 (차체 앞 끝 → 상자 중심) | 로봇 간격 0 cm | 5 cm | 10 cm |
|---|---|---|---|
| 0.40 (덱 가운데, 13.75 cm 안쪽) | 12/15 | 12/15 | 9/15 |
| 0.33 (6.75 cm 안쪽) | 15/15 | 15/15 | 12/15 |
| 0.2625 (앞 끝. 실제 최소는 0.2725) | 15/15 | 15/15 | 15/15 |

닿는 구역 수(계산). 12/15는 팔에서 가장 먼 열 3구역을, 9/15는 먼 두 열을 잃는다.
Isaac 확인(12-14, `--hold 3`): 덱 가운데·로봇 간격 5 cm → 먼 열 4·9·14가 `ARM_IK_FAILED`, 다음 열 3·8에는 놓임.
상자 자리 0.2725·로봇 간격 5 cm → 4·9·14에 3/3 놓임, 접촉 없음.

- `--speed K`: 팔 속도 배율 (기본 1.5, 이 시험에서만 적용. 1.0 = 코어 기본값). 딸기가 닿는 느린 하강 구간과 대기 시간은 그대로
- 1차 범위: 측정은 카메라 영상 대신 상자 안 딸기의 실제 자세·모양(캡슐 + 줄기)으로 구역 높이를 만든다 (5 mm 격자, 높이맵과 같은 평균 규칙).
  상자는 고정(덱에 잠긴 상태), 팔 ↔ 상자 배치는 가정값
- 12-14 오전까지는 딸기를 지름 30 mm 공으로 보고 높이를 만들어 실제보다 낮게 나왔고, 그래서 `fill_sim`보다 많이 실었다
- `fill_sim`과 딸기가 다르다: 여기는 지름 30 · 길이 40 mm 캡슐 + 줄기 21 mm, `fill_sim`은 호태식 딸기 14종(35 ~ 57 mm급) → 가득 참까지의 개수는 그대로 비교할 수 없다

실행 결과 (RTX 5060 Laptop, 화면 없이, 파지점 0.244로 맞춘 뒤):

| 실행 | 결과 |
|---|---|
| 딸기 3개 | 2/3 상자 안. 구역 4 → 9 → 14(놓침). 놓인 것은 구역 중심과 차이 15 mm 이내 |
| 딸기 5개 | 4/5 상자 안. 구역 4 → 9 → 14 → 3(놓침) → 3. 놓인 것은 구역 중심과 차이 13 mm 이내 |

두 실행 모두 로봇 ↔ 상자 접촉 0건, 놓는 자세에서 손가락 최저점은 바닥 위 16 ~ 17 mm (파지점 43 mm).
놓친 딸기는 둘 다 촬영 자세로 도는 구간(TO_SHOOT)에서 빠졌다.

**놓친 원인과 수정 (2026-12-14).** 접촉 기록으로 확인한 원인은 두 가지였다.
1. 딸기 지그의 가지 막대(`plant_anchor`, 줄기 위 3.4 cm 에 떠 있는 2.5 × 12 × 2 cm 상자)를 손가락이 쳤다 → 지그의 `hide_anchor` 옵션으로 막대를 만들지 않는다.
2. 팔 어깨보다 뒤(x < 0)에서 딴 딸기는 1번 관절이 150° → 0° 로 돌면서 팔이 같이 펴져, 손이 베드 쪽으로 부풀어 거터·남은 줄기를 쳤다 →
   `plan_approach` 가 **식물 쪽 금지 영역**(`plant_box`: 자른 점에서 `plant_clearance` = 5 cm 물러난 면 너머)을 검사하고,
   바로 가는 길이 걸리면 **1번 관절만 먼저 돌리는 구간 `SHOOT_TURN`** 을 `TO_SHOOT` 앞에 넣는다 (손끝이 옆을 보는 자른 자세에서만 적용).

수정 뒤: 딸기 5개 5/5, 전체 흐름(팀 월드, 출발 전 4개 + 복귀 뒤 2개) 6/6. 뒤쪽 딸기는 `SHOOT_TURN` 만큼 1 ~ 2 초 더 걸린다.

### 파지점 기준 (2026-12-14에 맞춤)

파지 좌표의 원점은 **닫힌 패드의 중심 = `link_6` + 0.244 m**다. 문혁 `strawberry_harvest/m0609_kinematics.py`의 `_TCP_OFFSET_Z`와 같은 기준이고, Isaac 실측은 0.2438 m.
그 전에는 0.2198 m여서 패드보다 24 mm 뒤였다 (자를 때 줄기가 패드에 안 물리고, 놓을 때 손끝이 바닥을 1 ~ 2 mm 눌렀다).

- `config/arm_m0609_rg2_cutter.yaml`의 `tcp.xyz`, `scripts/derive_cutter_config.py`, `strawberry_crate/config/gripper_rg2.yaml`의 `grasp_beyond_tcp_m`(0.059)
- `collision_world`: 카메라 위치(뒤로 204 mm), 손가락 기둥 길이(84 mm), 칼날 위치(실측: +y 6 mm)를 새 기준으로 옮겼다
- 손끝 길이(`tip_below`, `tool_below_grasp_m`)는 32 mm 그대로다. 니퍼 팁 끝의 실측은 26 mm이고, 기울였을 때 더 내려오는 몫으로 6 mm를 남겼다. 그래서 놓는 높이(구역 최고 높이 + 42 mm)는 바뀌지 않았다
- 문혁 수확 단독 시험(`harvest_test/run_harvest_unit_test.py`)은 아직 URDF `gripper_center`(0.185)를 쓴다 → 그 시험에서는 줄기가 패드 뒤에 있어 절단이 후퇴 도중에 난다

### Isaac에서 드러난 것 (아직 고치지 않음)

1. **옮기는 중에 딸기를 놓친다.** 촬영 자세로 도는 구간에서 3 ~ 5개 중 1개꼴로 빠진다. 도는 속도(`PlaceParams.joint_speed_scale`)를 줄일지, 무는 힘 문제인지는 아직 가르지 않았다.
2. **놓쳐도 모른다.** 딸기가 빠져도 `PlaceSequence`는 PLACED로 반영한다 (장부 loaded가 1 많아짐). 다음 측정에서 그 구역이 비어 있어 같은 구역을 다시 골랐다.
3. **딸기는 손끝 방향으로 매달리지 않는다.** 줄기를 가로로 문 채라 손끝을 아래로 돌려도 딸기 중심은 패드에서 손끝 방향 0 ~ 25 mm, 옆(칼날 반대쪽)으로 23 ~ 38 mm에 있다
   (충돌 모델의 가정: 손끝 방향 15 ~ 65 mm, 옆 0). 그래도 놓인 위치는 구역 안이었다.
4. **10° 벌림으로 놓인다.** 0.99 rad로 벌리면 줄기가 빠져 딸기가 구역 바닥에 놓였다.
5. **자른 뒤 12 cm 직선 후퇴가 안 되는 자세가 있다.** 딸기가 팔에 가까우면(줄기까지 0.495 m) `RETREAT`에서 `ARM_IK_FAILED`.
6. 촬영 자세 IK 씨앗 순서를 바꿨다 (`place_path.plan_approach`: 상자 쪽 팔꿈치-위 자세 먼저). 옆을 보던 자른 자세를 씨앗으로 먼저 쓰면 팔이 뒤로 꺾인 해가 나와 놓기 경로가 벽에 걸렸다.

## 가정값 · 아직 없는 것

- **손목 카메라 장착 위치**: 2026-12-14에 `m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd`에서 읽은 실제 값으로 바꿨다 (`collision_world.CAMERA_OFFSET = (0, 0.055, −0.204)` — y는 장착 모델이 카메라를 0.045 → 0.055로 옮긴 것을 반영, 광학 좌표 `CAMERA_OPTICAL_XYZ/ROT`). 카메라는 칼날 쪽(+y)에 있다. 브래킷 모양, 가림 마스크는 아직 가정값이다.
- **세로 배치 수치와 촬영 자세**: `test/_common.py`의 `crate_pose_long`, `LONG_SHOOT_EYES`는 가정값이다. 기본 `ShootParams`(가로용)는 세로에서 팔이 닿지 않는다.
- **이웃 구역 더미**: `zone_pile_boxes`는 있지만 `place_sequence`의 충돌 세계에는 아직 넣지 않았다 (높이맵 연결 후).
- **칼날 형상**: 메시 파일이 저장소에 없어 관절 위치에 작은 구 하나로만 넣었다.
- **실제 로봇의 부분 개방**: Isaac에서는 `finger_joint` 각도를 직접 준다. 실기 RG2는 열기/닫기 출력뿐이라 방법 확인이 필요하다.
- 실제 팔 실행기와 그리퍼 부분 개방 명령 (팔 실행 경계가 정해진 뒤). 액션 노드와 측정·예약 서비스 연결은 2026-12-14에 만들었다.
- 팔 자기 충돌 검사, MiR 윗면·수확 로봇 몸체 상자 (치수 미정 — `Box`로 추가하면 된다)
