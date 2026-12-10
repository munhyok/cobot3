# 로봇 A (MiR250 + OliRobot Dual Tote Conveyor) — 플로우 11·12단계 설계

> 대상: 기능 플로우 **11단계(적재 공간으로 이동) · 12단계(수확 상자 적재 → 컨베이어 이송)**
> 참고 영상: `MiR250_OliRobot_strawberry_concept.mp4` (34 s, 화면에 "CONCEPT ONLY / 제조사 CAD 아님 / 실제 동작·제어·이송 성능 미검증" 표기)
> 코드: `robot_a_conveyor.py` · 검증: `test_robot_a_conveyor.py`

---

## 1. 결론: **가능하다 (조건 4가지)**

| 조건 | 이유 | 권장 |
|---|---|---|
| ① 통로 안 **일렬(tandem) 대형** | 통로 1.0 m(베드 높이) / 1.25 m(베드 아래)에 폭 0.5~0.6 m 로봇 2대를 나란히 세울 수 없음 | 로봇 A 가 수확 로봇 **바로 뒤**를 따라다님 |
| ② 레인을 **종방향 2줄 좌우 배치** | 두 레인 상자까지의 거리가 같아야 암이 어느 쪽이든 채울 수 있음 | 상자는 로봇 앞/뒤 끝으로 배출 → MiR 정면 도킹과 맞음 |
| ③ **레인 폭 여유 확보** | 580 mm 모듈에 280 mm 상자 2줄이면 한쪽 여유 5 mm → 도킹 오차에서 **이송 성공 88%** | 레인 310 mm(모듈 620 mm) 또는 상자 260 mm + 스테이션 입구 깔때기 → **100%** |
| ④ 스테이션 벨트 **양방향** | 1:1 교환을 하면 사이클마다 채우는 레인이 A↔B 로 바뀜 | 두 벨트 모두 양방향 + 양쪽에 빈 상자 재고 (또는 도킹 방향을 바꿔 레인 맞추기) |

---

## 2. 영상 분석

| 시점 | 장면 | 내용 |
|---|---|---|
| 0~2 s | 01 구조 확인 | MiR250 위에 **평행 레인 2개(A·B), 각각 독립 구동** |
| 4~8 s | 02 스테이션 접근 | 빈 상자 1개(B 레인)를 싣고 도킹 위치로 이동 |
| 10 s | 03 도킹 | 정지 → 높이 정렬 → 연결판 전개 |
| 12~16 s | 04 A 레인 | 스테이션 → 로봇: **수확 상자 수령** |
| 18~22 s | 05 B 레인 | 로봇 → 스테이션: **빈 상자 공급** (A 레인은 정지 유지) |
| 24~30 s | 06~07 | 교환 완료 → 도킹 해제 → 수거 구역으로 이동 |

**원하시는 시나리오는 영상과 방향만 반대입니다.** 영상에서는 스테이션이 딸기를 채우고 로봇이 가득 찬 상자를 가져갑니다. 원하시는 흐름은 로봇 A 위에서 암이 채우고, 가득 찬 상자를 스테이션에 넘긴 뒤 빈 상자를 받는 것입니다. 레인이 독립 양방향이면 같은 장치로 됩니다.

---

## 3. 실제 제품 사양 확인

| 항목 | 값 | 출처 |
|---|---|---|
| MiR250 차체 | 800 × 580 × 300 mm, 가반하중 250 kg | MiR 공식 사양서 |
| 도킹 정밀도 | VL 마커 ±3 mm (X, Y), ±0.5° | MiR 공식 사양서 |
| OliRobot Dual Tote Conveyor | MiR Go 등록 제품. MiR100/250 호환, 토트·박스용, **폭은 용도에 맞게 선택** | MiR Go 제품 페이지 |
| 듀얼 컨베이어 치수·높이·속도 | **공개 자료 없음** → 견적 문의 필요 | — |
| Isaac Sim MiR250 에셋 | **공식 에셋 없음** → 직접 모델링 | Isaac Sim 에셋 목록 |

→ 시뮬레이션에서는 모듈 높이 200 mm, 상자 400 × 260 × 100 mm, 벨트 0.25 m/s 를 **개념값**으로 두었습니다. 견적을 받으면 `RobotAConfig` 만 바꾸면 됩니다.

---

## 4. 수치 검증 (`test_robot_a_conveyor.py`)

팀 하우스 기본값(`djshs2017_strawberry-sim` 브랜치 `FarmConfig`)을 썼습니다. 이랑 폭 1.3 m, 베드 폭 0.3 m(베드 높이 통로 1.0 m, 베드 아래 기둥 사이 1.25 m), 가장 낮은 딸기 끝 약 0.735 m 입니다.

| 항목 | 결과 | 판정 |
|---|---|---|
| 암 → 상자 안 최대 거리 (플랜지 기준) | A·B 레인 모두 **0.67 m** (UR5e 0.85 m 대비 여유 0.18 m, M0609 0.90 m 대비 0.23 m) | ✅ |
| 로봇 A 높이 (상자 윗면) | **0.60 m** < 가장 낮은 딸기 0.735 m | ✅ 매달린 딸기와 부딪히지 않음 (여유 0.13 m) |
| 통로 좌우 여유 (베드 아래 기둥 사이 1.25 m) | 한쪽 **0.32 m** | ✅ 베드 아래 높이라 제자리 회전도 가능 |
| VL 마커 오차에서 이송 성공률 (5000회 샘플) | 레인 310 mm, 상자 260/280 mm + 깔때기 15 mm: **100%** · 레인 290 mm, 상자 280 mm, 깔때기 없음: **88.2%** | ⚠️ ③ 조건 |
| 교환 순서 / 상태 전이 | A 가득 → A 배출 + B 수령 → 다음 사이클엔 B 배출 + A 수령 | ✅ |

### 남는 한계 (설계로 보완)
- **로봇 A 가 수거하러 간 동안 수확 로봇은 대기합니다.** 보완책은 두 가지입니다.
  - **2상자 모드:** A 가 차면 B 를 채우고, 둘 다 찼을 때 교환하러 갑니다. 왕복 횟수가 절반이 됩니다.
  - **로봇 A 2대 교대 운용**(MiR Fleet): 대기 시간이 사실상 0 이 됩니다. 시뮬레이션에서는 인스턴스만 하나 더 만들면 됩니다.
- **상자 속 딸기 흔들림:** 실제로는 주행과 컨베이어 가감속을 제한해야 합니다. 시뮬레이션에서는 딸기를 놓아 안착한 뒤 상자에 고정합니다(아래 5-6).
- 온실 습도, 바닥 상태, 스캐너 안전 필드는 실제 도입 단계에서 MiR 와 확인할 항목입니다. 시뮬레이션 범위 밖입니다.

---

## 5. Isaac Sim 적용 방법

### 5-1. 씬 구조 (`robot_a_conveyor.py` 가 생성)
```
/World/RobotA
  Chassis      키네마틱 강체: MiR250 차체 + 모듈 프레임 + 레인 가이드 + Dock(앞끝 기준점)
  Lane_A       키네마틱 강체 + 표면 속도 (롤러 윗면)     ┐ 차체와 형제 prim
  Lane_B       〃                                        ┘ (중첩 강체 금지)
  Crate_A      동적 강체 상자
  Lock_A       FixedJoint Chassis↔Crate_A  ← 주행 중 고정(실제 스토퍼 역할), 이송 직전에 해제
/World/Station
  Belt_A, Belt_B   레인과 같은 높이·간격의 벨트 (키네마틱 + 표면 속도)
  Guide_*, EndStop 가이드·끝 멈춤판
  EmptyCrate_*     빈 상자 재고
```
```bash
python robot_a_conveyor.py --out out/robot_a_station.usd   # usd-core 또는 Isaac python.sh
```
스테이션 앞에 도킹된 상태의 테스트 씬이 생성됩니다(A = 가득 찬 상자, B = 비어 있음).

### 5-2. 주행: 2단계로
| 단계 | 방법 | 장점 / 단점 |
|---|---|---|
| **Phase 1 (권장 시작)** | 차체·레인을 키네마틱으로 두고 경로를 따라 매 스텝 자세 지정 (`move_robot_a`) | 항상 안정적, 도킹 자세를 정확히 재현 / 바퀴 물리 없음 |
| Phase 2 | 바퀴 2개 + 캐스터로 차동구동 articulation → Isaac Differential Controller, ROS2 `cmd_vel`/Nav2 | 실제와 같은 주행 / 상단 모듈·상자 하중 튜닝 필요 |

도킹은 Dock 기준점이 스테이션 `dock_pos` 에 오도록 이동시키고, **VL 마커 사양만큼 랜덤 오차**(`docking_error_samples`)를 줍니다. 그러면 시뮬레이션 안에서 이송 실패율을 측정할 수 있습니다.

### 5-3. 컨베이어 이송: 2가지 방법
| 방법 | 구현 | 비고 |
|---|---|---|
| **A. 스크립트 이송 (1차 권장)** | 상자를 잠시 키네마틱으로 바꿔 벨트 속도로 레인 → 스테이션 벨트까지 옮기고, 끝나면 다시 동적으로 (`scripted_transfer`) | 항상 동작. 데모·통합에 충분 |
| B. 표면 속도 (물리) | 벨트 강체에 `PhysxSurfaceVelocityAPI` 를 적용하고 로컬 +X/−X 속도를 켜고 끔 (`set_belt`). Isaac 의 **Conveyor Belt Utility**(`create_conveyor_belt`, OmniGraph Conveyor 노드)도 같은 원리 | 사실적. GPU/headless 에서 충돌체가 무시된다는 사용자 보고가 있어 **GUI 에서 먼저 확인** |

두 방법 모두 "레인 X 를 out 으로" 같은 같은 명령 인터페이스로 감싸 두었습니다. A 로 시나리오를 완성한 뒤 B 로 바꾸면 됩니다.

### 5-4. 12단계 교환 시퀀스 (Isaac 루프 안)
```python
rt = IsaacConveyorRuntime(world, stage, method="scripted")
for step in plan_exchange({"A": LaneState.FULL, "B": LaneState.NONE}):
    lane = step["lane"]
    if step["robot_belt"] == "out":                      # 가득 찬 상자 → 스테이션
        rt.lock(f"/World/RobotA/Lock_{lane}", False)
        rt.scripted_transfer(f"/World/RobotA/Crate_{lane}", start_xyz=lane_rest(lane), end_xyz=station_slot(lane))
    else:                                                # 빈 상자 ← 스테이션
        crate = station.pop_empty(lane)
        rt.scripted_transfer(crate, start_xyz=station_front(lane), end_xyz=lane_rest(lane))
        attach_new_lock(chassis, crate, lane)            # 새 상자를 레인에 고정 → 주행 가능
```
`lane_rest`, `station_slot`, `station_front` 는 레인/벨트 좌표에서 계산합니다(`RobotAConfig.lane_y`, `crate_rest_x`).

### 5-5. 11단계 연결 (암 → 로봇 A 위 상자)
1. 로봇 A 가 수확 로봇 뒤에 붙으면(`FOLLOW`) 상자 프레임을 TF 로 게시합니다: `robot_a/crate_{A|B}`.
2. 슬롯 없이 담음: 상자 깊이 촬영 → 높이맵 → 가장 낮은 놓을 곳(`crate_fill_monitor.choose_place`) → TF → 월드 좌표 → `harvest_waypoints(cut_point, approach_dir, place_world)`.
3. 허용 높이(2층) 아래에 놓을 곳이 없으면(`fill_status().full`) `crate_full` 이벤트 → 로봇 A 상태머신 `GO_STATION`.

### 5-6. 상자 속 딸기 처리
놓은 딸기가 0.5 s 안착하면 **FixedJoint(상자↔딸기)** 로 고정합니다(또는 키네마틱으로 바꾸고 이후 상자와 같이 이동). 이렇게 하면 주행이나 이송 중에 딸기 수십 개가 튀는 물리 부담과 떨림이 없어집니다. 이송 중 손상 평가가 필요하면 고정하지 말고, 접촉력을 기록하는 실험 모드로 따로 돌립니다.

### 5-7. ROS2 인터페이스 (Laptop B 상태머신 ↔ Isaac)
| 토픽/서비스 | 방향 | 내용 |
|---|---|---|
| `/robot_a/state` | Isaac → B | FOLLOW / GO_STATION / DOCK / TRANSFER / UNDOCK / RETURN |
| `/robot_a/lanes` | Isaac → B | 레인별 상자 유무, 채운 개수 |
| `/robot_a/goal` (`PoseStamped`) | B → Isaac | 따라갈 위치 / 도킹 목표 |
| `/robot_a/lane_cmd` | B → Isaac | `{lane, dir: in/out/stop}` |
| `/station/belt_cmd` | B → Isaac | `{belt, dir}` |
| `/tf` `robot_a/crate_*` | Isaac → B | 11단계 적재 목표 계산용 |

실제 MiR 는 REST API/Fleet 으로 제어합니다. 시뮬레이션에서는 위 토픽으로 추상화해 두면 나중에 실제 브리지로 바꾸기 쉽습니다.

### 5-8. 일정 (기존 2주 계획의 D11 을 확장)
| 순서 | 작업 | 완료 기준 |
|---|---|---|
| 1 | `robot_a_station.usd` 를 Isaac 에서 열고 스크립트 이송 1:1 교환 | 상자 2개가 엇갈려 이동 |
| 2 | 농장 씬에 로봇 A 배치, 수확 로봇 뒤 따라가기 (Phase 1) | 통로 끝까지 대형 유지 |
| 3 | 11단계: 암이 로봇 A 상자에 높이맵으로 고른 위치에 적재 → 가득 차면 `crate_full` | 상자 1개 완성 |
| 4 | 12단계: 스테이션 이동 → 도킹 오차 주입 → 교환 → 복귀 | 시나리오 1사이클 자동 |
| 5 (여유 있으면) | 표면 속도 이송, 바퀴 주행, 로봇 A 2대 | — |

---

## 6. 검증 상태
| 항목 | 상태 |
|---|---|
| 치수·도달·통로·도킹 오차 계산, 교환 순서, 상태 전이 | ✅ `test_robot_a_conveyor.py` 5/5 통과 |
| USD 생성 (도킹점 일치, 레인=벨트 높이, 표면 속도 속성, 잠금 관절, 중첩 강체 없음) | ✅ usd-core 로 확인 |
| `IsaacConveyorRuntime` (주행, 이송, 잠금) | ⚠️ **Isaac Sim 안에서 미실행.** 처음 돌릴 때 표면 속도 속성 이름(`physxSurfaceVelocity:*`)과 런타임 `jointEnabled`/`kinematicEnabled` 변경 반영 여부를 먼저 확인 |
| 듀얼 컨베이어 실제 치수 | ❓ OliRobot 견적 필요 (현재 개념값) |

### 참고 자료
- [MiR250 사양서](https://www.hartfiel.com/wp-content/uploads/2024/04/MiR250-Specs.pdf)
- [OliRobot Dual Tote Conveyor (MiR Go)](https://www.mobile-industrial-robots.com/products/mir-go/olirobot-dual-tote-conveyor)
- [Isaac Sim Conveyor Belt Utility](https://docs.isaacsim.omniverse.nvidia.com/latest/assets/asset_utilities/ext_isaacsim_asset_gen_conveyor.html)
- [Isaac Lab: Controlling conveyors](https://isaac-sim.github.io/IsaacLab/main/source/how-to/conveyors.html)
- [표면 속도 충돌체 무시 이슈 (NVIDIA 포럼)](https://forums.developer.nvidia.com/t/isaac-lab-collision-fails-on-conveyor-surface-velocity-in-interactivescenecfg-teleoperation-task/359980)
