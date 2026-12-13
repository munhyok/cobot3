# y_station — Y자 상자 교환대 (피벗 벨트)

통로 끝에 고정된 Y자 컨베이어. 적재 로봇이 줄기 끝에 도킹하면 **찬 상자를 받아 가지 A 에 쌓고, 가지 B 의 빈 상자를 로봇에 올려 준다.**
듀얼 컨베이어(상단 모듈 URDF 를 구하지 못함) 대신 쓰는 구조이며, 벨트는 URDF 없이 박스 + 표면 속도로 만든다.

![교환 1회 (위에서 본 모습)](docs_img/y_station_topview.png)

움직이는 모습: [docs_img/y_station_exchange.gif](docs_img/y_station_exchange.gif) (순수 numpy 모델로 그린 것. Isaac Sim 화면이 아니다. `python3 plot_y_station.py` 로 다시 만든다)

- 분기는 **피벗 벨트**(턴테이블 위의 0.625 m 직선 벨트)가 한다. 상자를 피벗 가운데에 세우고 → 벨트를 멈춘 채 피벗을 ±30° 돌리고 → 다시 벨트를 돌려 가지로 보낸다. 식품·포장 라인의 1→2 분배에 쓰는 방식이다.
- 상자는 농장 공통 수확상자(화성 멀티박스 525 × 330 × 80, 팀 모델 `world/box/`와 같은 바깥 치수)다. 긴 변이 벨트 진행 방향이고, 로봇 위에는 세로(긴 변이 로봇 길이 방향)로 실린다. 벽이 기운 모양은 무시하고 직육면체로 다룬다.
- 상자는 언제나 직선 벨트 위에 있고 벨트 방향과 나란하다. 모든 벨트 폭은 0.37 m (상자 330 + 양쪽 20).
- 벨트와 벨트 사이를 상자가 건너는 길이는 0.092 m 로, 허용값(벨트에 닿는 바닥 길이 455 의 1/3 = 0.152 m)보다 짧다.
- 상자 모양은 팀 USD 를 참조만 하고, 강체·질량과 충돌체 15조각(바닥, 기운 벽, 테두리, 손잡이 막대, 경첩 클립)은 `crate_asset.py` 가 만든다. 팀 USD 가 없으면 충돌 조각을 보이게 해서 대신한다.
- 가이드·스토퍼 높이는 85 mm 다. 가이드는 상자의 경첩 클립 끝(폭 330)을, 스토퍼는 손잡이 막대 끝(길이 525)을 받는다.
- 적재 로봇은 MiR250(팀 URDF USD, `--mir box` 면 치수만 맞춘 상자) 위에 덱 컨베이어 모듈(`mir_deck_conveyor.py`)을 올린 것이다. 벨트 윗면 0.50 m = MiR 윗면 0.30 + 모듈 0.20. 상자는 덱 가운데에 서고 덱 벨트에 잠긴다.
- 피벗은 가운데(P)를 축으로 돈다. 회전 원(반경 0.386 m) 밖 8 mm 에서 고정 구조물이 시작하고, 벨트 끝과 원 사이는 데드플레이트로 메운다.
- 기본 크기: 깊이 3.08 m × 폭 2.26 m, 벨트 높이 0.50 m, 찬 상자 자리 2, 빈 상자 자리 3, 교환 1회 약 31.5 초 (numpy 모델, 0.25 m/s, 피벗 20°/s).
- ROS 통신은 아직 없다 (2차). `ExchangeController` 가 그대로 `conveyor_controller.py` 의 `ControlConveyor` 액션 서버 로직이 된다.

## 예전 분기 패드가 직진했던 이유

예전에는 분기 패드의 `physxSurfaceVelocity:surfaceAngularVelocity` 로 상자를 원호로 돌렸다. 이 속성의 단위는 **deg/s** 인데 rad/s 값(0.25)을 넣어서 각속도가 1/57 이 됐고, 상자는 돌지 않고 직진해 쐐기에 부딪혔다. 지금은 각속도 속성을 쓰지 않는다. 피벗은 키네마틱 강체의 자세(`xformOp:rotateZ`)를 직접 바꾸고, 표면 속도는 선속도만 쓴다.

## 실행

```bash
cd world/y_station

# 1) 단독 검증 (numpy 만)
python3 test_y_station.py
python3 test_y_station.py test_interlock            # 이름에 이 글자가 들어간 테스트만
~/isaacsim/python.sh test_y_station.py --isaac      # USD 테스트까지 (pxr 는 Isaac 앱이 켜져야 import 된다)

# 2) Isaac Sim 에서 교환 구동 (씬이 없으면 자동으로 만든다. --build 는 다시 만들기)
~/isaacsim/python.sh isaac_y_station_demo.py --build              # 표면 속도(물리)
~/isaacsim/python.sh isaac_y_station_demo.py --cycles 2           # 2회 연속
~/isaacsim/python.sh isaac_y_station_demo.py --mode scripted      # 상자를 직접 옮김 (흐름 확인용)
~/isaacsim/python.sh isaac_y_station_demo.py --headless           # 화면 없이 물리만 (결과는 터미널 출력)

# 3) USD 만 생성 (usd-core 가 설치된 파이썬에서)
python3 y_station_usd.py --out out/y_station.usd                  # --dock X Y Z --dock-yaw DEG --angle 30 --n-empty 3
```

## 팀 월드에 올리기

`world/1m_test_v2_ystation.usd` = `1m_test_v2.usd`(하위 레이어, 원본 그대로) + 교환대. 온실 서쪽 입구 바깥에 바닥판을 깔고 그 위에 놓았다.

```bash
cd world/y_station
# 다시 만들기 (pxr 필요). 원본 월드는 읽기만 한다
python3 y_station_usd.py --into ../1m_test_v2.usd --out ../1m_test_v2_ystation.usd \
    --dock -4.8 1.5 0 --dock-yaw -90 --pad -6.5 -3.5 -3.0 3.5
# 그 월드에서 교환 구동
~/isaacsim/python.sh isaac_y_station_demo.py --usd ../1m_test_v2_ystation.usd
```

| 항목 | 값 (월드 좌표) |
|---|---|
| 바닥판 `/World/YStationPad` | x −6.5 ~ −3.0, y −3.5 ~ 3.5, 윗면 z = 0 (온실 바닥과 같은 높이, 두께 20 mm) |
| 도킹 지점 | (−4.8, 1.5, 0), yaw −90° → 적재 로봇은 북쪽에서 남쪽(−Y)을 보고 들어온다 |
| 교환대 범위 | x −5.80 ~ −3.46, y −1.61 ~ 1.5. 가지 A(찬 상자)가 바깥쪽(−X), 가지 B(빈 상자)가 온실 쪽 |

- 물리 씬·조명·바닥은 월드 것을 쓴다. 재질은 `/World/YStationLooks`, MiR250 USD 는 `assets/mir250.usd` (git 에 올린다. `out/` 은 안 올라간다).
- `1m_test_v2_ystation_info.json` 이 같이 나온다 (데모가 읽는다). 옮길 때는 `1m_test_v2.usd`, `box/`, `y_station/assets/` 와의 상대 위치를 유지한다.
- 다른 월드(`1m_test.usd` 등)는 이랑 배치가 달라 `--dock`·`--pad` 를 다시 잡아야 한다. Nav2 지도에는 아직 교환대가 없다.

## 파일

| 파일 | 역할 | 검증 |
|---|---|---|
| `y_station_layout.py` | 치수·벨트·피벗·가이드·데드플레이트·대기 위치 (`YStationConfig` 만 바꾸면 전체가 따라 바뀜) | ✅ 테스트 |
| `y_station_sim.py` | 인계 제어 `ExchangeController`, 상위 조정 `TransferCoordinator`, Isaac 없이 돌려 보는 `BeltFieldSim` | ✅ 테스트 |
| `y_station_usd.py` | USD 생성 (교환대, 피벗, 재질·가로줄·드럼·턴테이블 받침, 로봇 자리표시자, 상자, 잠금 관절) + `_info.json` | ✅ Isaac Sim 5.1 에서 생성·구조 확인 |
| `isaac_y_station_demo.py` | Isaac Sim 구동 스크립트 | ✅ Isaac Sim 5.1 headless: surface 2회 연속, scripted 1회 완료 |
| `crate_asset.py` | 팀 수확상자 감싸기: 치수(`box.json`), 충돌 조각, 강체·질량, 모양 참조 | ✅ 테스트 (USD 는 pxr 로 확인, Isaac 물리는 확인 전) |
| `mir_deck_conveyor.py` | MiR250 위 덱 컨베이어 모듈: 차체 맞춤 확인, 프레임 조각, 로봇 USD, 잠금 기준점 | ✅ 테스트 (위와 같음) |
| `test_y_station.py` | 검증 20개 (형상 3, 상자·모듈·도킹 4, 순서 6, 고장 3, 다른 치수 1, 제어 주기 1, USD 2: 단독 씬·팀 월드 합치기) | 20/20 통과 (USD 2개는 pxr 필요) |
| `plot_y_station.py` | `docs_img` 의 그림·GIF 생성 | 실행 확인 |

## flowchart 와의 대응

기준: `docs/flowchart/strawberry_robot_flowchart_main_1.md` 4.4 (상자 교환), 5.5.4 (듀얼 컨베이어·잠금 제어), `ConveyorStatus.msg`, `ControlConveyor.action`.

| flowchart | 이 패키지 |
|---|---|
| LE16 `ControlConveyor.action` `UNLOAD_FULL → LOAD_EMPTY` | `ExchangeController.send_goal(Op, crate_id, command_id, timeout_sec)`. 수락은 완료가 아니고, 끝나면 `result`(success, error_code, final_status) |
| "상위 조정기는 UNLOAD_FULL 의 센서 완료 후 LOAD_EMPTY 요청" | `TransferCoordinator` (찬 상자 수신 + 로봇 측 부재를 본 뒤 요청) |
| `ConveyorStatus.msg` 필드, `transfer_phase` 6종 | `ConveyorStatus`, `Phase` (`IDLE / UNLOADING / FULL_RECEIVED / LOADING_EMPTY / EMPTY_LOCKED / FAULT`) |
| 5.5.4 찬 상자 배출 (OUT / IN, 잠금 해제) | `UNLOCK → OUT_TO_PIVOT → PIVOT_TO_A → OUT_TO_A` |
| 5.5.4 찬 상자 수신 확인 (정지 / 정지, 로봇 측 부재 + 스테이션 수신 + ID) | `VERIFY_FULL` → `FULL_RECEIVED` |
| 5.5.4 빈 상자 수령 (IN / OUT, 예약된 빈 상자 ID, 앞 단계 완료) | `PIVOT_TO_B → IN_TO_PIVOT → PIVOT_TO_STEM → IN_TO_ROBOT → SEATING` |
| LE20 / 5.5.4 고정·종료 (빈 상자 존재, 잠금, 벨트 정지) | `VERIFY_LOCK` → `EMPTY_LOCKED` |
| LE9 빈 상자 없으면 찬 상자를 먼저 배출하지 않음 | `EMPTY_CRATE_NONE` 으로 Goal 거절, 찬 상자는 잠긴 채 |
| LE17~LE19 잼 복구 최대 1회, 역회전 최대 1초, 기본 비활성 | `RECOVER_ONCE` (`recover_enabled=False`, `recover_reverse_s=1.0`). 역회전 뒤 멈춘 단계부터 이어서 끝낸다 |
| `CONVEYOR_JAM`, `CRATE_LOCK_FAILED`: 양측 벨트 정지, 부분 인계 보존 | 단계 시간 초과·수신 확인 실패 / 정위치 오차·잠금 확인 실패 → `FAULT`, 벨트·피벗 정지, 잠금 상태 유지 |
| "명령 0 만으로 정지를 대체하지 않음" | `stopped` = 명령 0 이 0.15 초 지났고 상자 속도도 0.01 m/s 미만 |
| 같은 `command_id` 의 끝낸 명령은 재실행하지 않음 | 저장된 결과를 그대로 돌려준다 |

피벗 때문에 더한 인터록: 피벗은 벨트가 멈추고 상자가 피벗 가운데(±30 mm)에 섰거나 피벗이 비었을 때만 돈다. 피벗이 도는 동안 모든 벨트 정지.

`REFILL`(가지 B 의 다음 빈 상자를 공급 위치로 당김)은 `EMPTY_LOCKED` 결과를 낸 뒤 스테이션이 혼자 한다. 인계 경계 밖이라 로봇은 기다리지 않고 떠나도 된다.

### flowchart 에 없어서 팀 확인이 필요한 것

1. `GOAL_REJECTED`: 상자 ID 불일치, 순서 위반(수신 확인 전 `LOAD_EMPTY`), 실행 중 새 Goal, 복구 불가에 쓴 오류 코드. flowchart 오류 표에 없다.
2. 찬 상자 놓을 자리가 없을 때 `WAIT_STATION` 을 썼다. flowchart 에서는 스테이션 예약(`station_manager.py`)이 먼저 걸러 주는 상황이다.
3. `ConveyorStatus` 에 피벗 각도·정위치 신호가 없다. 지금은 `step(..., pivot_yaw_deg)` 로 따로 받는다. 메시지에 넣을지, 스테이션 내부 신호로 둘지 정해야 한다.
4. flowchart 는 로봇 측 / 스테이션 측 벨트 2개를 가정한다. 여기서는 스테이션 측이 줄기·피벗·가지 벨트 5개로 나뉘지만 `ControlConveyor` 서버 안에서만 다룬다.

## 남은 문제: 로봇 위 상자를 정확한 위치에 두기

지금 형태에 들어 있는 것 (기계적 기준):
- **X**: 덱 벨트가 상자를 스토퍼(빨간 벽)에 밀어붙인다 → `crate_rest_x` 로 위치 지정.
- **Y·yaw**: 덱 가이드(폭 0.37 m, 상자와 한쪽 20 mm 여유) + 입구 깔때기.
- **확인**: `SEATING` 에서 오차가 ±5 mm, ±1° 를 넘으면 잠그지 않고 `CRATE_LOCK_FAILED`.

아직 정해야 하는 것:
1. 가이드 여유 20 mm 가 그대로 Y 오차가 될 수 있다. 줄이려면 (a) 가이드 폭을 좁히거나 (b) 한쪽으로 밀어붙이는 측면 푸셔를 넣거나 (c) 카메라로 잰 상자 자세(`strawberry_crate` 의 crate_pose)를 높이맵 좌표 보정에 쓴다.
2. 스토퍼 위치(`crate_rest_x`)는 암 도달 거리(약 0.71 m)에 맞춰 로봇 앞쪽으로 옮겨야 할 수 있다. 값만 바꾸면 되고 테스트에 -0.31 경우가 들어 있다.
3. 로봇 도킹 오차(MiR ±3 mm, ±0.5°)는 깔때기 입구 여유만 계산한다 (`dock_entry_margin`, 가장 나쁜 경우 6 mm 남음). 장면의 로봇은 정확히 도킹한 상태다.
4. 덱 벨트·가이드는 도킹 자세에 고정돼 있고 MiR250 차체의 자식이 아니다. 주행 장면에 쓰려면 `base_link` 아래로 옮겨야 한다.

## Isaac Sim 에서 확인한 것과 안 한 것

⚠ 아래는 예전 상자(600 × 400 × 100) 때의 결과다. 525 × 330 × 80 상자로 바꾼 뒤에는 Isaac Sim 에서 다시 돌리지 않았다 (numpy 단독 테스트만 통과).

확인함 (Isaac Sim 5.1, headless, `--mode surface`):
- 상자가 피벗과 같이 돈다: 피벗 −30.0° 일 때 상자 yaw −30.1°, 중심 이탈 4 mm.
- 교환 2회 연속 완료 (31.2 초, 28.6 초). 가지 A 에 선 상자 yaw −30.0° / −29.9°.
- 로봇 위 빈 상자: 스토퍼에 닿을 때 x +3 mm, y 0 mm, yaw −0.1° → 0.3 초 밀어붙인 뒤 정위치 판정(±5 mm, ±1°) 통과, 잠금.

확인 안 함:
- **화면에 보이는 모습**(재질, 가로줄 흐름, 턴테이블 받침)은 headless 로만 돌려서 눈으로 보지 않았다. GUI 로 한 번 열어 봐야 한다.
- 찬 상자 무게(6.5 kg)는 들어 있지만 딸기가 든 상태(내용물 흔들림)는 넣지 않았다.
- 잠금 관절을 걸 때 PhysX 가 "disjointed body transforms" 경고를 낸다. 상자가 정위치에서 수 mm 떨어진 채 잠그기 때문이고, 상자가 그만큼 끌려가 붙는다.
- 고정 데드플레이트(초승달 판)는 시각용이다. 틈이 가장 넓은 곳도 7 cm 라 상자는 판 없이 건넌다. 각도를 25° 로 줄이면 피벗 벨트 끝 ~ 가지 벨트 사이가 18 cm 로 늘어나므로 그때는 충돌체로 바꾸는 것이 좋다.
