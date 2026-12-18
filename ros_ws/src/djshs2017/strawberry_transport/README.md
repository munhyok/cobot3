# strawberry_transport

적재 로봇(MiR250 + 덱 컨베이어)이 **정해진 도로를 따라** 통로에서 교환대까지 가서 도킹하고, 상자를 바꾼 뒤 통로로 돌아오는 부분 (순서도 4.4의 LE4 ~ LE25).
센서(라이다·카메라)와 Nav2 를 쓰지 않는다. 로봇은 자기 위치와 다른 로봇들의 좌표만 받는다.
판단은 ROS 없이 도는 `core/` 모듈이 하고, ROS 노드는 `transport_controller` 하나다 (2026-12-14 추가, 아래 "주행 노드"). 통행 예약 노드(`traffic_manager`)와 컨베이어 노드는 아직 없다.

> ⚠ 순서도는 시뮬레이션에서 Nav2 `NavigateToPose` 를 쓰는 것으로 적혀 있다. 적재 로봇은 Nav2 대신 이 패키지를 쓴다 (2026-12-14 결정).
> 수확 로봇(Nova Carter)은 그대로 Nav2 를 쓴다. 서로의 위치는 좌표로만 주고받는다.

## 동작 방식

1. **도로 지도** (`config/roads_1m_test_v2.yaml`): 다닐 수 있는 길을 교차점 12개와 구간 15개로 적어 둔다. 로봇은 구간의 중심선 위로만 다니고, 방향은 교차점에서만 제자리 회전으로 바꾼다 (통로 폭 0.85 m 안에서는 0.84 × 0.58 차체가 돌 수 없다).
2. **경로 계획** (A\*): "도착 시간이 가장 짧은 길"을 고른다. 비용 = 주행 시간 + 회전 시간(한 번에 각도 / 0.5 rad/s + 1.5 s), 후진은 시간 × 1.5. 탐색 상태는 (교차점, 차체 방향)이다.
3. **다른 로봇 피하기**: 다른 로봇 좌표를 받아 그 로봇이 걸쳐 있는 구간·교차점을 막힌 것으로 보고 뺀다. 같은 통로에서 내 뒤에 있는 로봇은 막힌 것으로 보지 않는다.
4. **구간 예약**: 직선 하나를 달리기 전에 그 직선의 구간·교차점을 전부 예약한다 (전부 얻거나 하나도 얻지 않는다). 다 달리면 서 있는 교차점만 남기고 돌려준다. 좌표만 보면 두 로봇이 같은 빈 구간을 동시에 고를 수 있어서 필요하다.
5. **길 따라가기**: 중심선에서 벗어난 만큼 방향을 틀어 돌아온다. 전진·후진 모두 된다. 방향을 바꾸지 않고 이어지는 구간은 교차점에서 멈추지 않고 지나간다.
6. **막혔을 때**: 길이 없거나 예약을 못 하면 그 자리(교차점)에서 기다리며 1 s 마다 다시 계획한다. 달리는 중에 앞에 다른 로봇이 들어오면 세우고, 5 s 넘게 막혀 있으면 그 자리에서 다시 계획한다. 멀리 도는 길(15 s 넘게 더 걸리는 길)밖에 없으면 15 s 기다려 본 뒤에 그 길로 간다. 60 s 를 기다려도 안 풀리면 `PATH_BLOCKED` / `TRAFFIC_CONFLICT` 로 끝낸다.
7. 도킹 접근점(S)에 남쪽을 보고 서면 주행은 끝이다. 그 뒤 도킹은 `core/docking.py` 의 `DockingController` 가, 상자 교환은 `world/y_station` 의 `ExchangeController` 가 한다 (교환은 아직 노드에 연결되지 않았다).

```
 y= 3.00  S ───────────── W4 ════ aisle4 ════ E4
          │ dock           │                    │
 y= 1.90  D                │ west               │ east
 y= 1.44   [교환대]        W3 ════ aisle3 ════ E3
 y=-0.06                   W2 ════ aisle2 ════ E2
 y=-1.56                   W1 ════ aisle1 ════ E1
 y=-3.06                   W0 ════ aisle0 ════ E0
        x=-4.8           x=-1.5              x=2.0
```

통로 y 값은 수확 로봇 구역 설정(`zones_v2.yaml`)과 같다 (테스트가 확인한다). 다른 월드에서는 통로 y 와 도로 x, 교환대 교차점만 바꾸면 된다.

## 파일

| 파일 | 내용 | 순서도 자리 |
|---|---|---|
| `core/road_graph.py` | 교차점·구간·금지 구역, 설정에서 지도 만들기, 차체가 베드·교환대에 닿지 않는지 검사 | 지도 데이터 |
| `core/route_planner.py` | A\* (`plan`), 다른 로봇 좌표 → 막힌 구간 (`occupancy`), 직선 묶기 (`legs`) | `navigation_controller.py` (LE4) |
| `core/traffic.py` | 구간 예약·갱신·반환 `TrafficManager` | `traffic_manager.py`, `ReservePath.srv` (LE5) |
| `core/path_follower.py` | 직선 따라가기 `DriveLeg`, 제자리 회전 `TurnInPlace`, 시험용 차동 구동 모델 | `navigation_controller.py` (LE7) |
| `core/transport.py` | 계획 → 예약 → 주행 → 대기·재계획을 잇는 `TransportController` | `transport_controller.py` (LE4 ~ LE7) |
| `core/return_trip.py` | 교환 뒤 복귀 `ReturnController`: 출발 전 확인 → 도킹 해제(후진) → 수확 로봇 옆 자리로 주행, 복귀 자리 계산 `formation_slot` | `docking_controller.py` (LE20 ~ LE21), `formation_controller.py` (LE22 ~ LE25) |
| `core/docking.py` | 도킹 `DockingController`: 접근 → 정지 → 오차 판정(±3 mm · ±0.5°) → 재도킹 3회. 도킹 오차 계산 `dock_error`, 도로 지도 → 교환대 좌표계 `dock_frame`. 12-14 에 `world/y_station/docking.py` 에서 옮겨 왔다 (그 파일은 이것을 다시 내보낸다) | `docking_controller.py` (LE10 ~ LE15) |
| `core/exchange_mission.py` | 임무 한 번 `ExchangeMission`: 운반 → 도킹 → 교환 → 복귀를 차례로 돌린다. 가짜 교환 `FakeExchange`, 여러 로봇이 장부 하나를 같은 시계로 쓰게 하는 `ClockedTraffic` | `transport_controller.py` |
| `transport_bridge.py` | 노드에서 ROS 가 필요 없는 부분: 자세 보관(`OdomHolder`), 상태 글자, 결과 값 | |
| `nodes/transport_controller.py` | ROS 노드. 액션 `/<r>/exchange_crate` 를 받아 `ExchangeMission` 을 odom · cmd_vel 에 잇는다 | `transport_controller.py` |
| `config/roads_1m_test_v2.yaml` | `1m_test_v2.usd` + Y자 교환대용 도로 지도 | |
| `config/roads_longbed_4bed.yaml` | 4베드 5 m 하우스 + Y자 교환대용 도로 지도. `strawberry_sim/build_longbed.py` 가 만든다 (수확 로봇 길 + 적재 로봇 격자) | |
| `test/_common.py` | 테스트 공통: 경로 설정, 시험 지도, 여러 대를 같이 굴리는 도구, 실행 도구 | |
| `test/test_<기능>.py` | 기능별 단독 테스트 (아래 표) | |
| `test/ros_smoke_transport_controller.py` | 노드 시험 (ROS 필요, Isaac 불필요) | |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/strawberry_transport` | ROS 2 파이썬 패키지 정의. 실행 이름 `transport_controller` | |

`core/`는 `strawberry_transport/core/`를 줄여 쓴 것이다. Isaac Sim에서 이 패키지를 실제로 굴리는 스크립트는 `world/y_station/isaac_y_station_demo.py`다 (아래 "Isaac Sim 실행").

입력·출력은 ROS 로 옮기기 쉽게 잡았다: 자세 (x, y, yaw) = TF `map → base_link`, 속도 = `/odom`, 출력 (v, w) = `/cmd_vel`,
다른 로봇 좌표 = 각 로봇의 위치 토픽, `TrafficManager.reserve/renew/release` = `ReservePath.srv` 의 RESERVE / RENEW / RELEASE.

## 테스트 (ROS·Isaac 없이)

```bash
cd ws/src/djshs2017/strawberry_transport
for t in test/test_*.py; do python3 $t; done
```

| 파일 | 개수 | 확인하는 것 |
|---|---|---|
| `test_road_graph.py` | 6 | 지도 구성, 통로 y = 수확 구역 설정, 차체와 베드 사이 틈(가장 좁은 통로0 에서 9 cm), 잘못된 지도 검출 |
| `test_longbed_roads.py` | 3 | 4베드 지도: 통합 수확 구역 정지점 12곳이 전부 통로 위에 있다, 베드·교환대·온실과 여유, 수확 로봇 앞·뒤에서 교환대까지 도착 |
| `test_route_planner.py` | 7 | 대표 경로와 손으로 계산한 비용, **240가지 경우에서 A\* 비용 = 따로 짠 확인 계산**, 막힌 통로 우회, 통로 안 회전 없음 |
| `test_traffic.py` | 5 | 충돌·전부 아니면 전무·기한·들어간 구간은 기한이 지나도 유지 |
| `test_path_follower.py` | 7 | 옆 5 cm · 방향 4° 에서 출발해 선으로 수렴(전진·후진), 구간별 제한 속도, 실제로 멈춘 뒤에 완료, 제자리 회전 ±0.5° |
| `test_transport.py` | 10 | 통로2 → 접근점 주행, 예약이 로봇을 따라감, 막힘 대기·재계획, 3대 동시 주행(충돌·중복 예약 없음), 교착은 움직이지 않고 실패 |
| `test_return_trip.py` | 11 | 출발 전 확인 3가지, 복귀 자리 계산, 수확 로봇 너머로는 못 들어옴, 도킹 해제 → 복귀 자리 도착, 수확 로봇이 움직이면 자리 갱신, 접근점이 막히면 대기, 막힌 채면 `RETURN_FAILED` |
| `test_exchange_mission.py` | 13 | 왕복 전체(118 s, 24.1 m, 도킹 오차 0.7 mm 안, 복귀 자리 오차 3.3 mm), 도킹 실패 · 교환 실패 · 출발 전 확인 실패, 주행 중 취소, 교환 중 취소는 교환을 끝낸 뒤, 자세 끊김 0.5 s → `TF_INVALID`, dock 구간 대기, 두 대가 장부 하나로 차례로 왕복 |
| `test_transport_bridge.py` | 6 | 자세가 오래되면 없는 것으로 봄, 상태 글자, 성공 · 실패 · 취소 결과 값 |

## 교환 뒤 복귀 (2026-12-14 추가)

1. **출발 전 확인 (LE20).** 로봇 위에 빈 상자가 있다 · 잠금이 걸려 있다 · 벨트가 멈췄다. 하나라도 아니면 움직이지 않고 `UNDOCK_NOT_READY`.
2. **도킹 해제 (LE21).** `dock` 구간과 접근점 S 를 예약하고 D → S 1.10 m 를 0.25 m/s 로 후진한다. S 에 서면 `dock` 구간을 돌려준다. 접근점 근처에 다른 로봇이 있으면 나가지 않고 기다린다.
3. **복귀 자리 (LE22).** 수확 로봇의 지금 좌표에서 통로 방향으로 `gap` 만큼 떨어진 점이다 (`formation_slot`). 어느 쪽인지와 간격은 출발할 때의 자리를 따른다. 수확 로봇 좌표가 없으면 출발했던 자리로 돌아간다.
4. **주행 (LE23).** 복귀 자리를 지도에 정지점 `G` 로 넣는다 (`RoadGraph.with_stop`). 통로는 `aisleN.a` (서쪽 끝 ~ G) 와 `aisleN.b` (G ~ 동쪽 끝) 로 나뉜다. 수확 로봇이 있는 쪽 반은 막힌 구간이 되므로 로봇은 자리 쪽 끝에서만 들어온다. 통로 안에서는 돌 수 없으므로, 출발 때와 같은 방향으로 서려면 마지막 구간을 후진으로 들어온다.
5. **자리 갱신.** 수확 로봇이 움직여 자리가 5 cm 넘게 바뀌면 세운 뒤 목표를 고쳐 다시 계획한다. 도착했을 때 자리가 조금 옮겨 가 있으면 마저 맞춘다.
6. **도착 판정 (LE24 ~ LE25).** 자리 ±3 cm, 방향 ±2°. 주행이 실패하면 3회까지 다시 계획하고, 그래도 안 되면 `RETURN_FAILED`. 주행 중 상자 고정이 풀리면 `CRATE_LOST`.

복귀 판단 코드는 적재 로봇 한 대(A, 수확 로봇 앞쪽)만 다룬다. B 로봇의 후방 복귀와 두 대의 접근 시간 조정은 들어 있지 않다.

## 주행 노드 `transport_controller` (2026-12-14 추가)

교환 명령 하나를 받으면 통로 → 접근점 → 도킹 → 상자 교환 → 도킹 해제 → 통로 복귀까지 간다. 판단은 전부 `ExchangeMission` 이 한다.

| 연결 | 채널 | 타입 |
|---|---|---|
| 교환 명령 (액션 서버) | `/<r>/exchange_crate` | `strawberry_crate_msgs/action/ExchangeCrate` |
| 자세 · 속도 (구독) | `/<r>/odom` | `nav_msgs/Odometry` (⚠ 자세가 `map` 기준이라고 본다) |
| 수확 로봇 좌표 (구독) | `/harvest/odom` | `nav_msgs/Odometry` |
| 속도 명령 (발행) | `/<r>/cmd_vel` | `geometry_msgs/Twist` |
| 도킹 상태 (발행, 10 Hz) | `/<r>/docking_status` | `strawberry_crate_msgs/msg/DockingStatus` |
| 로봇 상태 (발행, 10 Hz) | `/<r>/status` | `strawberry_crate_msgs/msg/RobotStatus` |
| 교환 결과 (발행) | `/farm/exchange_result` | `strawberry_crate_msgs/msg/ExchangeResult` (액션 결과와 같다) |
| 출발 알림 · 교환 알림 (발행) | `/<r>/mir_moved`, `/<r>/crate_exchanged` | `std_msgs/Empty` (임시. 측정 · 장부 노드가 받는다) |

- **노드 하나가 로봇 전부(`robots` 파라미터, 기본 `robot_a`, `robot_b`)를 맡는다.** 통행 예약 장부가 노드 안에 하나 있어서다. 장부가 `/farm/reserve_path` 서비스로 나가면 로봇별로 나눌 수 있다.
- 로봇당 임무는 하나. 진행 중이면 거절한다. Goal 의 `robot_id` 가 액션 이름의 로봇과 다르면 거절한다.
- 자세(odom)가 0.3 s 넘게 안 오면 없는 것으로 본다. 출발 전이면 움직이지 않고, 임무 중이면 속도 0 을 내다가 0.5 s 뒤 `TF_INVALID` 로 끝낸다.
- 취소: 세우고 지금 선 자리의 예약만 남긴다. 상자 교환 중이면 교환을 끝낸 뒤 도킹한 채로 끝낸다.
- 돌아오는 자리는 출발한 자리다. 수확 로봇 좌표가 오면 그 옆 자리(출발할 때와 같은 쪽 · 같은 간격)를 따라간다.
- **상자 교환은 가짜다** (`exchange:=fake`, `fake_exchange_sec` 만 기다리고 새 상자 id `<r>-crate-NNN` 을 만든다). 컨베이어 노드가 생기면 바꾼다.
- 아직 없는 것: 교환대 예약 · 빈 상자 재고 조회, 주행 잠금(`SetMotionLock`), B 로봇의 후방 복귀. Isaac 과 같이 돌려 보지 않았다 (Isaac 쪽에 `/<r>/odom`, `/<r>/cmd_vel` 연결이 필요하다).
- 시각은 노드 시계다. Isaac 과 같이 돌릴 때는 `use_sim_time:=true` 를 준다.

```bash
cd ws && colcon build --packages-select strawberry_crate_msgs strawberry_transport && source install/setup.bash
ros2 run strawberry_transport transport_controller
ros2 action send_goal /robot_a/exchange_crate strawberry_crate_msgs/action/ExchangeCrate "{robot_id: robot_a, crate_id: crate-1}"
```

노드 시험 (가짜 로봇 2대가 `cmd_vel` 을 받아 자세를 적분해 `odom` 으로 돌려준다. 실제 시간으로 약 2분 반):

```bash
python3 test/ros_smoke_transport_controller.py
```

2026-12-14 결과 21/21: odom 없으면 출발하지 않음, 잘못된 `robot_id` · 진행 중 두 번째 명령 거절, A 왕복 성공(118.0 s, 24.1 m, 도킹 오차 x −0.43 mm · y +0.64 mm, 복귀 자리 오차 2.9 mm), 그동안 B 는 주행 중 취소되어 정지, 주행 중 odom 끊김 → 0.84 s 뒤 `TF_INVALID` 이고 그동안 속도 명령 0.

두 대를 같이 돌려 찾은 것:
- 복귀 자리 정지점 이름이 로봇마다 같은 `G` 라서 장부 하나를 같이 쓰면 서로 막았다. 임무에서는 `G.<로봇 id>` 로 준다 (`ReturnController(stop_node=...)`).
- A 가 떠난 지 20 s 뒤에 B 를 보내면 B 는 길이 비기를 60 s 넘게 기다리다 `PATH_BLOCKED` 로 끝난다. 접근 시간 조정이 없어서다 (한계 5).

## Isaac Sim 실행

```bash
cd world/y_station
/media/djshs2017/isaacsim/isaac-sim-5.1.0/python.sh isaac_y_station_demo.py --usd ../1m_test_v2_ystation.usd --route 1.0 -0.06 0 --harvester 0 -0.06
```

통로 출발 → 접근점 → 도킹 → 교환 → 도킹 해제 → 통로 복귀까지 한 번에 돈다. 편도만 보려면 `--no-return`.

`--harvester X Y [YAW]` = 수확 로봇(`world/robot/novacarter_m0609_mounted.usd`, Nova Carter + M0609)을 그 자리에 세운다. 이 실행에서만 넣는 것이고 월드 파일은 바뀌지 않는다. 팀 월드에 원래 있던 수확 로봇과 ROS 그래프는 이 실행 동안 끈다. 경로 계획에는 인자의 숫자가 아니라 시뮬레이션에서 매 칸 읽은 수확 로봇의 실제 좌표가 들어간다. Nova Carter 차체는 NVIDIA 서버에서 받아 오므로 인터넷이 필요하다.

`--route X Y YAW` = 적재 로봇(찬 상자를 실은 채)의 출발 자세, `--other X Y` = 다른 로봇 좌표 (여러 번 쓸 수 있다. 좌표만 넣는 것이고 장면에 물체가 생기지는 않는다).
접근점에 서면 도킹 → 상자 교환으로 이어진다.

Isaac Sim 5.1 headless 실측 (2026-12-14, 팀 월드 `1m_test_v2_ystation.usd`, 525 × 330 상자를 실은 채, 출발 (0.9, −0.06) 동쪽 방향, 수확 로봇 좌표 (0, −0.06)):

| 경우 | 고른 경로 | 주행 시간 (예상) | 접근점 오차 (x, y, yaw) | 중심선에서 최대 | 도킹 오차, 재도킹 | 교환 |
|---|---|---|---|---|---|---|
| 다른 로봇 없음 | 통로2 → 동쪽 도로 → 통로4 → 연결로 (회전 3회) | 51.1 s (42.0 s) | +4.7 mm, +1.6 mm, −0.44° | 4.7 mm | x −0.6, y +0.9 mm, −0.01°, 0회 | 29.5 s 완료 |
| 통로4 에 다른 로봇 (0.5, 3.0) | 통로2 → 동쪽 도로 → 통로3 → 서쪽 도로 → 연결로 (회전 5회) | 66.4 s (51.3 s) | +4.7 mm, +1.8 mm, −0.44° | 4.7 mm | x −0.6, y +0.8 mm, −0.01°, 0회 | 29.5 s 완료 |

왕복 실측 (2026-12-14, headless, `--route 1.0 -0.06 0 --harvester 0 -0.06`, 수확 로봇 모델이 장면에 서 있음):

| 단계 | 결과 |
|---|---|
| 가는 길 | 통로2 → 동쪽 도로 → 통로4 → 연결로, 50.8 s, 접근점 오차 +4.5 mm, +2.1 mm, −0.41° |
| 도킹 | 7.0 s, 재도킹 0회, 오차 x −0.4 mm, y +0.8 mm |
| 교환 | 29.5 s 완료, 로봇 위 빈 상자 오차 x −1.5 mm, y +0.8 mm |
| 도킹 해제 | 출발 전 확인 3가지 OK, 후진 1.10 m 에 7.2 s |
| 복귀 | 연결로 → 통로4 → 동쪽 도로 → 통로2 동쪽 반 (후진 진입), 도킹 해제 포함 57.5 s, 복귀 자리 오차 x +2.7 mm, y +0.2 mm, yaw −0.01°, 재계획 0회 |
| 수확 로봇 | 처음 자리에서 최대 2.1 mm 움직임 (서 있음), 적재 로봇 중심과의 최소 거리 1.012 m |

- 수확 로봇 모델 없이 `--route 0.9 -0.06 0 --other 0 -0.06` 로 돌리면 출발했던 자리로 돌아간다: 복귀 58.1 s, 자리 오차 x +3.2 mm, y +0.2 mm.
- 수확 로봇 좌표는 USD 에서 읽기만 한다. `SingleRigidPrim` 으로 Nova Carter 차체를 감싸면 물리 뷰가 깨져 속도 읽기가 매 칸 오류를 냈다.
- 수확 로봇이 움직이는 경우(자리 갱신)는 numpy 모델 테스트로만 확인했다. Isaac 에서는 수확 로봇이 서 있었다.
- **붙은 대형 (12-14 추가).** `--route` 없이 `--harvester 0 -0.06` 만 주면 적재 로봇이 수확 로봇 바로 앞에, 두 차체 사이 틈 `--formation-gap` (기본 0.10 m) 으로 서서 출발하고 같은 자리로 돌아온다. 실측: 출발 x +0.661, 가는 길 51.8 s, 복귀 58.6 s, 복귀 자리 오차 2.6 mm, 도착 뒤 두 차체 사이 틈 114 mm (수확 로봇이 처음에 12 mm 뒤로 내려앉아 0.10 보다 조금 크다).
- 수확 로봇 차체 범위는 Isaac BBox 로 쟀다: `chassis_link` 원점에서 앞 0.141 m, 뒤 0.588 m, 폭 ±0.238 m. 원점이 앞바퀴 축이라 막힘 판정에는 차체 가운데(원점에서 뒤로 0.22 m)를 중심으로 한 반지름 0.37 m 원을 쓴다.

- 주행 중 상자 ↔ 덱 어긋남은 최대 0.13 mm, 모듈 ↔ 차체는 0.00 mm 였다.
- 예상 시간보다 9 ~ 15 s 더 걸린다. 비용 계산에 가속·감속 시간이 들어 있지 않기 때문이다 (경로끼리의 순서를 정하는 데만 쓴다).
- 화면 없이 수치로만 확인했다. 다른 로봇은 좌표만 넣었고, 실제로 움직이는 다른 로봇과 같이 돌려 보지는 않았다.

## 한계

1. **교착은 풀지 못한다.** 두 로봇이 서로의 자리로 가려 하면 둘 다 길이 없어 기다리다 실패한다 (충돌은 없다). 3대 규모에서 자주 생기면 우선순위 규칙이 필요하다.
2. **다른 로봇이 어디로 갈지는 예측하지 않는다.** 지금 좌표와 예약만 본다.
3. **직선 하나를 통째로 예약한다.** 안전하지만 길게 이어진 도로에서는 뒤 로봇이 필요 이상으로 기다린다 (3대 테스트에서 C 가 W0 에서 약 29 s 대기).
4. **수확 로봇은 예약에 참여하지 않는다.** 좌표로만 피한다. 수확 로봇의 Nav2 는 적재 로봇의 도로와 교환대를 모른다.
5. 복귀는 적재 로봇 A 한 대만 다룬다. B 의 후방 복귀, 두 대의 접근 시간 조정, 교환대 자원 반환(`ReserveStation.srv` RELEASE)은 없다.
6. 제한 속도(통로 0.3, 도로 0.5 m/s), 다른 로봇 반지름 0.5 m, 틈 0.1 m 는 ⚠ 가정값이다.
7. 금지 구역은 USD 의 겉 범위(잎 포함)를 위에서 본 직사각형이다. 높이는 보지 않는다.
