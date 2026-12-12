# strawberry_y_conveyor — Y자 상자 교환대

통로 끝에 고정된 Y자 컨베이어. 적재 로봇이 줄기 끝에 도킹하면 **찬 상자를 받아 가지 A 에 쌓고, 가지 B 의 빈 상자를 로봇에 올려 준다.**
듀얼 컨베이어(상단 모듈 URDF 를 구하지 못함) 대신 쓰는 구조이며, 벨트는 URDF 없이 박스·메시 + 표면 속도로 만든다.

![위에서 본 배치와 교환 1회 경로](docs_img/y_station_topview.png)

- 분기점에 **움직이는 칸막이가 없다.** 분기 패드(`pad`)의 표면 속도 방향만 바꾼다.
- 상자(600 × 400 × 100)는 교환대 안에서 **돌지 않는다.** 가지 위에서도 같은 방향으로 비스듬히 이동한다 (그래서 가지 폭이 0.69 m).
- 기본 크기: 깊이 4.07 m × 폭 3.24 m, 벨트 높이 0.50 m, 찬 상자 자리 2, 빈 상자 자리 3, 교환 1회 약 26~29 초 (0.25 m/s).
- ROS 통신은 아직 없다 (2차). `ExchangeController.step(상자 자세) → 벨트 속도·잠금` 이 그대로 노드 로직이 된다.

## 실행

```bash
cd ws/src/djshs2017/strawberry_y_conveyor

# 1) 단독 검증 (numpy 만. pxr 가 있으면 USD 테스트까지)
python3 test_y_station.py

# 2) USD 생성 (usd-core 또는 Isaac Sim python)
python3 y_station_usd.py --out out/y_station.usd            # --dock X Y Z --dock-yaw DEG --angle 30 --n-empty 3

# 3) Isaac Sim 에서 교환 구동
~/isaacsim/python.sh isaac_y_station_demo.py --mode surface   # 표면 속도(물리)
~/isaacsim/python.sh isaac_y_station_demo.py --mode scripted  # 상자를 직접 옮김 (흐름 확인용)
```

## 파일

| 파일 | 역할 | 검증 |
|---|---|---|
| `y_station_layout.py` | 치수·벨트·벽·대기 위치 (`YStationConfig` 만 바꾸면 전체가 따라 바뀜) | ✅ 테스트 |
| `y_station_sim.py` | 교환 상태머신 `ExchangeController` + Isaac 없이 돌려 보는 `BeltFieldSim` | ✅ 테스트 |
| `y_station_usd.py` | USD 생성 (교환대, 로봇 자리표시자, 상자, 잠금 관절) + `_info.json` | ✅ usd-core 로 생성·구조 확인 |
| `isaac_y_station_demo.py` | Isaac Sim 구동 스크립트 | ⚠️ 문법 검사만. **Isaac Sim 에서 미실행** |
| `test_y_station.py` | 위 검증 8개 | 8/8 통과 |

## 교환 순서

| 상태 | 도는 벨트 | 끝나는 조건 |
|---|---|---|
| `OUT_STEM` | 덱·줄기·패드 +X | 찬 상자 중심이 분기점 J 통과 |
| `OUT_BRANCH` | 패드·`a_out` = 가지 A 방향 | 가지 A 의 빈자리 도착 |
| `IN_BRANCH` | `b_feed`·패드 = B 에서 J 쪽 | 빈 상자 중심이 J 도착 |
| `IN_STEM` | 패드·줄기·덱 -X | 로봇 위 정위치 근처 |
| `SEATING` | 덱 -X (0.3 초 더 밀기) | 위치·yaw 오차 확인 → 통과하면 잠금 |
| `RESEAT` | 덱·줄기 +X 로 10 cm 뺌 | 다시 `IN_STEM` (최대 2회, 넘으면 `ERROR: SEAT`) |
| `LOCKED` → `REFILL` | `b_store`·`b_feed` | 다음 빈 상자가 공급 대기 위치 도착 → `DONE` |

오류: `A_FULL`(찬 상자 자리 없음), `B_EMPTY`(빈 상자 없음), `SEAT`, `TIMEOUT`.

## 남은 문제: 로봇 위 상자를 정확한 위치에 두기

지금 형태에 들어 있는 것 (기계적 기준):
- **X**: 덱 벨트가 상자를 스토퍼(빨간 벽)에 밀어붙인다 → `crate_rest_x` 로 위치 지정.
- **Y·yaw**: 덱 가이드(폭 0.44 m, 상자와 한쪽 20 mm 여유) + 입구 깔때기.
- **확인**: `SEATING` 에서 오차가 ±5 mm, ±1° 를 넘으면 뺐다가 다시 넣는다. 통과하면 잠금 관절로 고정.

아직 정해야 하는 것:
1. 가이드 여유 20 mm 가 그대로 Y 오차가 될 수 있다. 줄이려면 (a) 가이드 폭을 좁히거나 (b) 한쪽으로 밀어붙이는 측면 푸셔를 넣거나 (c) 카메라로 잰 상자 자세(`strawberry_crate` 의 crate_pose)를 높이맵 좌표 보정에 쓴다.
2. 스토퍼 위치(`crate_rest_x`)는 암 도달 거리(약 0.71 m)에 맞춰 로봇 앞쪽으로 옮겨야 할 수 있다. 값만 바꾸면 되고 테스트에 -0.31 경우가 들어 있다.
3. 로봇 도킹 오차(MiR ±3 mm, ±0.5°)는 아직 반영하지 않았다. 자리표시자 로봇은 정확히 도킹한 상태다.

## Isaac Sim 첫 실행 점검

- 표면 속도 속성 이름(`physxSurfaceVelocity:*`)이 설치된 버전과 맞는지. 안 움직이면 `--mode scripted` 로 형상부터 확인.
- 분기 패드는 삼각형 메시 충돌체(키네마틱)다. 상자가 패드 경계에서 걸리면 패드와 가지 벨트 높이 차를 확인.
- 패드에서 방향을 바꿀 때 상자가 도는지. 돌면 벽 마찰(현재 0.1)과 가지 여유(`side_margin`)를 조정.
- 상자가 스토퍼에 닿은 뒤 오차가 ±5 mm 안에 들어오는지 (데모가 mm 단위로 출력).
