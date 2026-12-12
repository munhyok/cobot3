# 적재 로봇 A(전방)·B(후방) — MiR250 + 단일 레인 컨베이어 — 플로우 11·12단계 설계

> 대상: 기능 플로우 **11단계(적재 공간으로 이동) · 12단계(수확 상자 적재 → 컨베이어 이송)**
> 기준: 팀 설계 이미지 — 통로 안에 **전방 적재 로봇 A · 수확 로봇 H(Nova Carter + 암) · 후방 적재 로봇 B**, 통로 양 끝이 모두 출구
> 참고 영상: `MiR250_OliRobot_strawberry_concept.mp4` (34 s, "CONCEPT ONLY / 제조사 CAD 아님 / 실제 동작·제어·이송 성능 미검증" 표기)
> 코드: `robot_a_conveyor.py`, `crate_fill_monitor.py` · 검증: `test_robot_a_conveyor.py`, `test_crate_fill_monitor.py`

---

## 1. 결론: **가능하다 (조건 4가지)**

```
진행 방향 →
[로봇 B: 후방 적재] —10 cm— [수확 로봇 H (암은 가운데)] —10 cm— [로봇 A: 전방 적재]
 ← B 는 뒤쪽 통로 끝으로 나감                                     A 는 앞쪽 통로 끝으로 나감 →
```

| 조건 | 이유 | 권장 |
|---|---|---|
| ① **상자를 로봇마다 1개, 가로로** | 암이 Nova Carter(725 mm) 가운데에 있어서, 상자 400 mm 를 진행 방향으로 실으면 먼 쪽이 **0.88 m** → M0609 한계(0.9 × 0.90 = 0.81 m) 초과 | 긴 변 400 mm 를 로봇 좌우로, 수확 로봇 쪽 끝에 → **0.67~0.76 m** ✅ |
| ② **번갈아 채우기** | 상자 하나 채우는 데 약 21 min, 교환은 최악(우회)에도 약 5 min | 한 로봇이 교환하러 간 동안 암은 다른 로봇 상자를 채움 → **수확 로봇 대기 0** |
| ③ **전방 로봇 A 의 복귀 경로** | A 는 안쪽(앞) 끝으로 나가는데, 측벽 여유 0.4 m 는 MiR 폭 0.58 m 보다 좁아 벽 옆으로 돌아올 수 없음 | 옆 빈 통로로 우회(교환 약 4~5 min, 대기 없음 확인) 또는 안쪽 끝에 스테이션 하나 더(이때 안쪽 끝 여유 2 m → 3 m 권장) |
| ④ **단일 레인 교환 순서** | 레인이 하나라서 "가득 찬 상자 내보내기"와 "빈 상자 받기"를 같은 레인으로 순서대로 해야 함 | 스테이션: 양방향 벨트 1줄 + 교환 위치 옆 밀기 장치(수거 쪽 / 빈 상자 공급 쪽) |

- **전방/후방은 진행 방향 기준**입니다. 지그재그로 다음 통로에 들어가도 앞서 가던 로봇이 계속 A 입니다. 바뀌는 건 월드 방향(±X)과 "어느 로봇이 출입구 쪽으로 나가는가"입니다.
- 이전 설계(로봇 A 1대가 뒤에서 따라감 + 듀얼 레인)는 폐기했습니다. 듀얼 레인은 이 대형에서 먼 슬롯 0.82~0.90 m 로 도달 한계에 걸립니다.

---

## 2. 영상 분석

| 시점 | 장면 | 내용 |
|---|---|---|
| 0~2 s | 01 구조 확인 | MiR250 위에 **평행 레인 2개(A·B), 각각 독립 구동** |
| 4~8 s | 02 스테이션 접근 | 빈 상자 1개를 싣고 도킹 위치로 이동 |
| 10 s | 03 도킹 | 정지 → 높이 정렬 → 연결판 전개 |
| 12~22 s | 04~05 | 한 레인은 수확 상자 수령, 다른 레인은 빈 상자 공급 |
| 24~30 s | 06~07 | 교환 완료 → 도킹 해제 → 수거 구역으로 이동 |

영상은 듀얼 레인이지만, 우리 설계는 **레인 1개**입니다. 상자를 가로로 실으면 상자 폭 400 mm + 가이드로 레인이 MiR 폭(580 mm)을 거의 다 쓰기 때문입니다. 영상의 "두 레인 동시 교환"은 스테이션 쪽 옆 밀기 장치로 대신합니다(4-4).

---

## 3. 실제 제품 사양 확인

| 항목 | 값 | 출처 |
|---|---|---|
| MiR250 차체 | 800 × 580 × 300 mm, 가반하중 250 kg | MiR 공식 사양서 |
| 도킹 정밀도 | VL 마커 ±3 mm (X, Y), ±0.5° | MiR 공식 사양서 |
| OliRobot Dual Tote Conveyor | MiR Go 등록 제품. MiR100/250 호환, **폭은 용도에 맞게 선택** | MiR Go 제품 페이지 |
| 컨베이어 모듈 치수·높이·속도 | **공개 자료 없음** → 견적 필요. 우리는 단일 레인(폭 440 mm) 구성을 문의 | — |
| Nova Carter | 725 × 500 × 556 mm, 가반하중 50 kg | NVIDIA Isaac 문서 |
| Isaac Sim MiR250 에셋 | **공식 에셋 없음** → DFKI `mir_robot` 의 MiR250 URDF(BSD-3)를 USD 로 변환 (`mir250_asset.py`) | Isaac Sim 에셋 목록, [DFKI-NI/mir_robot](https://github.com/DFKI-NI/mir_robot) |
| MiR250 URDF 치수 | 구동 바퀴 반지름 0.100 m, 간격 0.403 m, 차체 97 kg, 메시 800 × 580 mm·윗면 0.300 m | `third_party/mir_description` (`noetic` 브랜치에만 있음) |

→ 시뮬레이션에서는 모듈 높이 200 mm, 레인 폭 440 mm, 상자 400 × 260 × 100 mm(가로), 벨트 0.25 m/s 를 **개념값**으로 두었습니다. 견적을 받으면 `RobotAConfig` 만 바꾸면 됩니다.

> 실물 참고: Nova Carter 가반하중 50 kg 에 M0609 본체만 약 27 kg 입니다. 컨트롤러·전원까지 실으면 한계에 가깝습니다. 시뮬레이션에는 문제없지만 발표 때 질문이 나올 수 있습니다.

---

## 4. 수치 검증 (`test_robot_a_conveyor.py`, 9/9 통과)

팀 하우스 기본값(`djshs2017_strawberry-sim` 브랜치 `FarmConfig`): 이랑 폭 1.3 m, 베드 폭 0.3 m(베드 높이 통로 1.0 m, 베드 아래 기둥 사이 1.25 m), 가장 낮은 딸기 끝 약 0.735 m. 베드 길이는 30 m 로 가정했습니다.

### 4-1. 도달 거리 (암 → 상자 안 놓을 곳, 플랜지 기준, 1·2층 모두)
| 암 베이스 높이 | 로봇 간격 | A·B 최대 거리 | M0609 (한계 0.81 m) | UR5e (한계 0.77 m) |
|---|---|---|---|---|
| 0.56 m (Nova Carter 윗면) | 0.05 m | 0.71 m | ✅ | ✅ |
| 0.56 m | **0.10 m (기본)** | **0.76 m** | ✅ | ✅ (여유 적음) |
| 0.75 m (리프트) | 0.05 m | 0.67 m | ✅ | ✅ |
| 0.75 m | 0.10 m | 0.72 m | ✅ | ✅ |
| 비교: 상자 세로 적재 | 0.10 m | 0.88 m | ❌ | ❌ |

- 암이 가운데라서 A·B 거리가 같습니다(대칭).
- **로봇 간격 10 cm 를 넘기지 않게** 대형을 유지해야 합니다. 간격 5 cm 가 줄 때마다 약 5 cm 여유가 생깁니다.

### 4-2. 통로·높이·도킹
| 항목 | 결과 | 판정 |
|---|---|---|
| 적재 로봇 높이 (상자 윗면) | **0.60 m** < 가장 낮은 딸기 0.735 m | ✅ 여유 0.13 m |
| 통로 좌우 여유 (기둥 사이 1.25 m) | 한쪽 **0.34 m**, 제자리 회전 가능 | ✅ |
| 모듈 폭 | 580 mm = MiR 폭 (밖으로 안 튀어나옴) | ✅ |
| VL 마커 오차에서 이송 성공 (5000회) | 레인 440 mm + 깔때기 15 mm: **100%** · 레인 405 mm, 깔때기 없음: **36%** | ✅ 레인 여유 20 mm + 깔때기 필수 |

### 4-3. 교환 시간과 수확 로봇 대기
교환 1회 = 나간 쪽 통로 끝까지 왕복 + 도킹 25 s + 교환 4단계 20 s, 주행 0.5 m/s.

| 경우 (통로 5 m 지점) | 시간 |
|---|---|
| B → 출입구 스테이션 (나간 쪽에 스테이션 있음) | 1.3 min |
| A → 안쪽 끝 스테이션 (2번째 스테이션이 있을 때) | 2.6 min |
| A → 옆 통로로 우회해 출입구 스테이션 | 4.8 min |

상자 하나 채우는 시간은 약 86개 × 14 s ≈ **20 min** 입니다. 최악의 우회도 그 안에 끝나므로, 통로 1개(600개 가정)를 시뮬레이션하면 **교환 6회, 수확 로봇 대기 0 s** 입니다(스테이션 1곳·2곳 모두). 상자가 20개마다 찬다고 하면 대기가 생기는 것도 확인했습니다(모델 검증용).

### 4-4. 교환 순서 (`plan_exchange`)
1. 로봇 레인 out + 스테이션 벨트 in → 가득 찬 상자가 스테이션 교환 위치로
2. 옆 밀기(collect) → 수거 컨베이어로, 벨트 비움
3. 옆 공급(supply) → 빈 상자 재고에서 1개를 벨트로
4. 스테이션 벨트 out + 로봇 레인 in → 빈 상자가 로봇으로 (스토퍼까지)

대안: 도킹점 2곳(내려놓는 곳 / 받는 곳). 벨트가 단방향이어도 되지만 재도킹 20~30 s 가 더 듭니다.

### 4-5. 채울 상자 선택 (`choose_active`)
- 지금 채우던 상자가 아직 쓸 수 있으면 계속 채웁니다.
- 아니면 채우던 중인 다른 상자를, 그것도 없으면 빈 상자를 고릅니다. 둘 다 비었으면 A 를 먼저 고릅니다.
- 쓸 상자가 없으면(둘 다 교환 중이거나 가득 참) 수확 로봇은 대기합니다.
- 결과적으로 A·B 가 번갈아 교환하러 나가므로, 한쪽만 계속 우회하는 일이 없습니다.

### 남는 한계
- **전방 로봇의 우회**에는 옆 통로가 비어 있어야 합니다. 수확 로봇이 1대라서 지금 수확하는 통로 외에는 비어 있지만, 다른 작업자나 운반차가 있으면 경로 예약이 필요합니다.
- **상자 속 딸기 흔들림:** 실제로는 주행과 컨베이어 가감속을 제한해야 합니다. 시뮬레이션에서는 놓은 딸기가 안착하면 상자에 고정합니다(5-6).
- 온실 습도, 바닥 상태, 스캐너 안전 필드는 실제 도입 단계에서 MiR 와 확인할 항목입니다. 시뮬레이션 범위 밖입니다.

---

## 5. Isaac Sim 적용 방법

### 5-1. 씬 구조 (`robot_a_conveyor.py` 가 생성)
```
/World/RobotA, /World/RobotB (같은 구조, Role 만 다름)
  Chassis   키네마틱 강체: MiR250 차체 + 모듈 프레임 + 레인 가이드 2장 + 스토퍼(수확 로봇 쪽 끝)
            + Dock_Front / Dock_Rear 기준점
  Lane      키네마틱 강체 + 표면 속도 (단일 레인 롤러면)   ← 차체와 형제 prim (중첩 강체 금지)
  Crate     동적 강체 상자, 가로, 수확 로봇 쪽 끝에 대기
  Lock      FixedJoint Chassis↔Crate  ← 주행 중 고정(실제 스토퍼 역할), 이송 직전에 해제
/World/Station
  Belt               레인과 같은 높이의 양방향 벨트 (키네마틱 + 표면 속도)
  Guide_*, EndStop   입구 가이드·끝 멈춤판
  Pusher             옆 밀기 장치 (시각용, 동작은 스크립트)
  EmptyCrate_*       공급 영역에 쌓인 빈 상자
```
```bash
python3 robot_a_conveyor.py --out out/robot_a_station.usd   # usd-core 또는 Isaac python.sh
```
데모 씬에는 두 장면이 들어 있습니다.
- 로봇 A 가 가득 찬 상자를 싣고 스테이션에 도킹한 상태
- 통로 대형: 로봇 B(채우는 중) + 수확 로봇 자리표시. A 는 교환하러 나간 상태

**MiR 모드** (`build_robot_a(..., mir_usd=경로)`, `python3 robot_a_conveyor.py --mir`): 상자 차체 대신 MiR250 articulation 을 씁니다.
```
/World/RobotA
  MiR       MiR250 articulation reference (base_link + 구동 바퀴 2 + 캐스터 4, 자기 충돌 끔)
  Chassis   동적 강체(모듈 20 kg): 모듈 프레임 + 가이드 + 스토퍼 + Dock 기준점   ← MiR 상자는 없음
  Mount     FixedJoint MiR/base_link ↔ Chassis (excludeFromArticulation)
  Lane      키네마틱 강체: 매 스텝 IsaacConveyorRuntime.sync_lane() 으로 Chassis 자세를 따라감
  Crate, Lock  상자 차체 모드와 같음 (Lock 도 excludeFromArticulation: 런타임에 끄고 켜기 때문)
```
- 모듈·레인은 MiR 와 충돌 필터(FilteredPairs)로 묶었습니다. 레이저 덮개 메시가 차체 윗면보다 7 mm 높기 때문입니다.
- 레인을 키네마틱으로 둔 이유: 표면 속도(`set_belt`)가 동적 강체에서 되는지 확인되지 않았습니다. 주행 중에는 상자가 Lock 으로 고정되어 레인이 한 스텝(약 7 mm) 늦게 따라가도 상관없고, 이송은 도킹해 멈춘 상태에서 합니다.

### 5-2. 주행: 2단계로
| 단계 | 방법 | 장점 / 단점 |
|---|---|---|
| **Phase 1 (권장 시작)** | 차체·레인을 키네마틱으로 두고 경로를 따라 매 스텝 자세 지정 (`move_robot_a`) | 항상 안정적, 대형·도킹 자세를 정확히 재현 / 바퀴 물리 없음 |
| Phase 2 (**구현: `formation_drive.py`**) | MiR250 URDF articulation(바퀴 2개 + 캐스터 4개) → Isaac Differential Controller. 나중에 ROS2 `cmd_vel`/Nav2 | 실제와 같은 주행 / 상단 모듈·상자 하중 튜닝 필요 |

**대형 주행 (`nav_utils.FormationCoordinator`)**: 세 로봇이 같은 경로를 **진행 거리 오프셋**으로 나눠 달립니다.
- 리더(H)는 경로를 따라가다가 앞 로봇(A)과 너무 가깝거나 뒤 로봇(B)이 처지면 감속합니다. A·B 는 각자 경로를 따라가되 속도만 목표 진행 거리(`s_H ± offset`)에 맞춥니다(최고 속도 = 리더 × 1.5).
- 통로 안 간격은 10 cm, **회전 구간(작업 공간)에서는 0.5 m 더** 벌립니다. 90° 모서리를 앞뒤로 돌 때 차체가 겹치지 않으려면 두 로봇 진행 거리 차이가 약 1.30 m 보다 커야 하기 때문입니다(간격을 그대로 두면 겹치는 것을 `test_turn_gap_is_needed` 가 확인).
- 단순 차동구동 모델 검증(`test_mir250.py`): 통로 1개·지그재그 5개 모두 **충돌 0, 통로 안 간격 오차 최대 1.1 cm**(완료 기준 ±2 cm).
- 출발은 가장 뒤 로봇(B)이 출입구 쪽 대기점에, 끝은 가장 앞 로봇(A)이 경로 끝에 섭니다.

- **대형 유지:** A 와 B 는 항상 진행 방향을 보고 섭니다. 위치는 `Formation.robot_center_x(role)` = 수확 로봇 중심 ± (0.3625 + 간격 + 0.40) m 입니다.
- **도킹:** 스테이션에는 정면(`Dock_Front`)으로 댑니다. B 는 통로에서 후진해 나온 뒤 돌아서 도킹합니다. **VL 마커 사양만큼 랜덤 오차**(`docking_error_samples`)를 주면 시뮬레이션 안에서 이송 실패율을 측정할 수 있습니다.

### 5-3. 컨베이어 이송: 2가지 방법
| 방법 | 구현 | 비고 |
|---|---|---|
| **A. 스크립트 이송 (1차 권장)** | 상자를 잠시 키네마틱으로 바꿔 벨트 속도로 옮기고, 끝나면 다시 동적으로 (`scripted_transfer`). 옆 밀기·공급도 같은 함수 | 항상 동작. 데모·통합에 충분 |
| B. 표면 속도 (물리) | 벨트 강체에 `PhysxSurfaceVelocityAPI` 를 적용하고 로컬 ±X 속도를 켜고 끔 (`set_belt`). Isaac **Conveyor Belt Utility** 도 같은 원리 | 사실적. GPU/headless 에서 충돌체가 무시된다는 보고가 있어 **GUI 에서 먼저 확인** |

### 5-4. 12단계 교환 시퀀스 (Isaac 루프 안)
```python
rt = IsaacConveyorRuntime(world, stage, method="scripted")
st = info["station"]
for step in plan_exchange(CrateState.FULL):
    if step["robot_belt"] == "out":                        # 1. 가득 찬 상자 → 스테이션 교환 위치
        rt.lock(f"{robot}/Lock", False)
        rt.scripted_transfer(f"{robot}/Crate", crate_world(robot), st["swap_pos"])
    elif step["side"] == "collect":                        # 2. 옆으로 밀어 수거
        rt.scripted_transfer(f"{robot}/Crate", st["swap_pos"], st["collect_pos"])
    elif step["side"] == "supply":                         # 3. 빈 상자 공급 (스택 맨 위)
        empty = st["empties"].pop()
        rt.scripted_transfer(empty, stack_top(empty), st["swap_pos"])
    else:                                                  # 4. 빈 상자 → 로봇, 스토퍼 위치에 고정
        rt.scripted_transfer(empty, st["swap_pos"], rest_world(robot))
        attach_new_lock(robot, empty)
```

### 5-5. 11단계 연결 (암 → 적재 로봇 위 상자)
1. A·B 가 대형 위치에 있으면(`FOLLOW`) 상자 프레임을 TF 로 게시합니다: `robot_a/crate`, `robot_b/crate`. 축은 상자 긴 변 = X 입니다(로봇 기준 90° 회전).
2. `choose_active`로 채울 상자를 고릅니다.
3. 슬롯 없이 담습니다: 상자 깊이 촬영 → 높이맵 → 가장 낮은 놓을 곳(`crate_fill_monitor.choose_place`) → TF → 월드 좌표 → `harvest_waypoints(cut_point, approach_dir, place_world)`.
4. 허용 높이(2층) 아래에 놓을 곳이 없으면(`fill_status().full`) 그 로봇에 `crate_full` → `GO_STATION`. 다음 딸기부터는 다른 로봇 상자에 담습니다.

### 5-6. 상자 속 딸기 처리
놓은 딸기가 0.5 s 안착하면 **FixedJoint(상자↔딸기)** 로 고정합니다(또는 키네마틱으로 바꾸고 이후 상자와 같이 이동). 이렇게 하면 주행이나 이송 중에 딸기 수십 개가 튀는 물리 부담과 떨림이 없어집니다. 이송 중 손상 평가가 필요하면 고정하지 말고, 접촉력을 기록하는 실험 모드로 따로 돌립니다.

### 5-7. ROS2 인터페이스 (Laptop B 상태머신 ↔ Isaac)
| 토픽/서비스 | 방향 | 내용 |
|---|---|---|
| `/robot_{a,b}/state` | Isaac → B | FOLLOW / GO_STATION / DOCK / TRANSFER / UNDOCK / RETURN |
| `/crate_status` | Isaac → B | 로봇별 상자 상태·적재 개수·높이 지표, 지금 채우는 상자(`active`) |
| `/robot_{a,b}/goal` (`PoseStamped`) | B → Isaac | 대형 위치 / 도킹 목표 |
| `/robot_{a,b}/lane_cmd` | B → Isaac | `{dir: in/out/stop}` |
| `/station/belt_cmd` | B → Isaac | `{belt: in/out/stop, side: collect/supply}` |
| `/tf` `robot_{a,b}/crate` | Isaac → B | 11단계 적재 목표 계산용 |

실제 MiR 는 REST API/Fleet 으로 제어합니다. 시뮬레이션에서는 위 토픽으로 추상화해 두면 나중에 실제 브리지로 바꾸기 쉽습니다.

### 5-8. 일정 (기존 2주 계획의 D11 을 확장)
| 순서 | 작업 | 완료 기준 |
|---|---|---|
| 1 | `robot_a_station.usd` 를 Isaac 에서 열고 스크립트 이송으로 4단계 교환 | 가득 찬 상자 수거, 빈 상자 수령 |
| 2 | 농장 씬에 A·H·B 대형 배치, 통로 끝까지 이동 (Phase 1) | 간격 10 cm ± 2 cm 유지 |
| 3 | 11단계: 암이 A·B 상자에 번갈아 적재(높이맵) → 가득 차면 그 로봇만 `crate_full` | 상자 1개 완성, 다른 상자로 전환 |
| 4 | 12단계: B → 출입구 스테이션, A → 우회 경로 또는 안쪽 끝 스테이션 → 교환 → 복귀 | 통로 1개 자동, 수확 로봇 대기 0 |
| 5 (여유 있으면) | 표면 속도 이송, 바퀴 주행, 지그재그 다음 통로 | — |

---

## 6. 검증 상태
| 항목 | 상태 |
|---|---|
| 도달 거리(앞뒤 대칭, 세로 적재 불가), 통로·높이, 도킹 오차, 교환 순서, 상태 전이, 채울 상자 선택, 교환 시간·대기 | ✅ `test_robot_a_conveyor.py` 9/9 통과 |
| USD 생성 (도킹점 일치, 레인=벨트 높이, 상자 가로·수확 로봇 쪽, 대형 간격, 표면 속도 속성, 잠금 관절, 중첩 강체 없음) | ✅ usd-core 로 확인 |
| 높이맵 적재·가득 참 판정 | ✅ `test_crate_fill_monitor.py` 6/6 통과 |
| MiR250 URDF → USD (바퀴 치수, 관절 프레임, 드라이브는 구동 바퀴만, 중첩 강체 없음), MiR 모드 씬 (모듈 위치, Mount/Lock 관절) | ✅ `test_mir250.py` 10/10 통과 (usd-core, URDF 재생성 비교 포함) |
| 대형 주행 제어 (간격, 충돌, 지그재그) | ✅ 단순 차동구동 모델로 확인. `formation_drive.py` 는 가짜 Isaac 모듈로 흐름만 확인 |
| `formation_drive.py` 실제 물리 (바퀴 미끄럼, 캐스터, 모듈·상자 하중, `Mount` 관절 안정성) | ⚠️ **Isaac Sim 안에서 미실행** |
| `IsaacConveyorRuntime` (주행, 이송, 잠금) | ⚠️ **Isaac Sim 안에서 미실행.** 처음 돌릴 때 표면 속도 속성 이름(`physxSurfaceVelocity:*`)과 런타임 `jointEnabled`/`kinematicEnabled` 변경 반영 여부를 먼저 확인 |
| 컨베이어 모듈 실제 치수 | ❓ OliRobot 견적 필요 (현재 개념값) |
| 베드 길이 30 m | ❓ 가정값. 팀 `FarmConfig` 값으로 바꿔 다시 계산 |

### 참고 자료
- [MiR250 사양서](https://www.hartfiel.com/wp-content/uploads/2024/04/MiR250-Specs.pdf)
- [OliRobot Dual Tote Conveyor (MiR Go)](https://www.mobile-industrial-robots.com/products/mir-go/olirobot-dual-tote-conveyor)
- [Nova Carter (NVIDIA Isaac docs)](https://docs.nvidia.com/isaac/doc/novacarter.html)
- [Isaac Sim Conveyor Belt Utility](https://docs.isaacsim.omniverse.nvidia.com/latest/assets/asset_utilities/ext_isaacsim_asset_gen_conveyor.html)
- [Isaac Lab: Controlling conveyors](https://isaac-sim.github.io/IsaacLab/main/source/how-to/conveyors.html)
- [표면 속도 충돌체 무시 이슈 (NVIDIA 포럼)](https://forums.developer.nvidia.com/t/isaac-lab-collision-fails-on-conveyor-surface-velocity-in-interactivescenecfg-teleoperation-task/359980)
