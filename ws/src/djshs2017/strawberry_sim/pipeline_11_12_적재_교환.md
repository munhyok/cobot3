# 파이프라인: 11단계(적재 공간으로 이동) · 12단계(수확 상자 적재 → 상자 교환)

> 담당 범위: 기능 플로우 **11·12단계**와, 상자가 가득 찼을 때 **로봇 A(MiR250 + 듀얼 토트 컨베이어)** 의 교환 사이클
> 관련 문서: [robot_a_conveyor_설계.md](robot_a_conveyor_설계.md) (가능성 검토 · 치수 근거)
> 관련 코드: `robot_a_conveyor.py`(이 브랜치), `harvest_utils.py`·`farm_layout.py`(`djshs2017_strawberry-sim` 브랜치)

---

## 0. 범위와 경계

| 구분 | 내용 |
|---|---|
| **입력 (10단계에서 받음)** | 절단 완료 이벤트 `cut_done(berry_id)`. 이 시점에 그리퍼는 과경을 문 상태이고, 딸기는 그리퍼에 매달려 있음 |
| **11단계** | 후퇴 → 상자 깊이 촬영 → 놓을 위치 계산(높이맵) → 로봇 A 위 상자 위로 이동 |
| **12단계** | 하강 → 놓기 → 적재 확인 → 가득 참 판정(높이맵) → (가득 차면) 로봇 A 교환 사이클 |
| **출력 (다음 사이클로)** | `place_done(berry_id)` → 수확 로봇은 다음 대상(6~10단계)으로. 교환 중이면 `wait_crate` |
| **범위 밖** | 스테이션 컨베이어 이후의 물류 (플로우 12단계 괄호의 "적재 로봇 → 컨베이어 이송") |

### 등장하는 것
| 이름 | 실체 | 비고 |
|---|---|---|
| 수확 로봇 | Nova Carter + Doosan M0609 + RG2 + D455 | 팀 에셋 `m0609_rg2_d455.usd`, 주행은 `nova_carter_drive.py` |
| 로봇 A | MiR250 + 듀얼 토트 컨베이어 (레인 A·B) | `robot_a_conveyor.py` 가 USD 생성 |
| 상자 | 400 × 260 × 100 mm, **슬롯 없이** 2층까지 담음 (시뮬레이션 86~95개) | `crate_fill_monitor.FillConfig` |
| 수거 스테이션 | 벨트 2줄(양방향) + 빈 상자 재고 | 하우스 출입구 쪽 `front_margin` 3 m 구역에 배치 |

---

## 1. 전체 흐름

```mermaid
flowchart TD
    A[10단계: 절단 완료<br/>cut_done] --> B{로봇 A 준비?<br/>FOLLOW + 정지 + 상자 있음}
    B -- 아니오 --> W[대기 wait_crate<br/>딸기를 문 채 안전 자세] --> B
    B -- 예 --> C[11-1 후퇴<br/>접근 반대 방향 12 cm]
    C --> D[11-2 놓을 위치 계산<br/>상자 깊이 촬영 → 높이맵 → 가장 낮은 곳]
    D --> E[11-3 상자 위 이동<br/>자세 전환 · 저속]
    E --> F[12-1 하강 · 놓기<br/>바닥 3 cm 위 release]
    F --> G[12-2 적재 확인<br/>상자 안 + 낙하 높이]
    G -- 실패 --> X[예외 처리<br/>표 7 참고]
    G -- 성공 --> H[12-3 딸기 고정 · 가득 참 판정<br/>place_done]
    H --> I{상자 가득?}
    I -- 아니오 --> N[다음 대상으로<br/>6단계 복귀]
    I -- 예 --> R[12-4 로봇 A 교환 사이클]
    R --> N
```

### 로봇 A 교환 사이클 (12-4)
```mermaid
sequenceDiagram
    participant H as 수확 로봇(암)
    participant A as 로봇 A
    participant S as 수거 스테이션
    H->>A: crate_full(lane)
    Note over H: 다른 레인에 빈 상자 있으면 계속 수확 (2상자 모드)<br/>없으면 wait_crate
    A->>A: GO_STATION (통로 → 출입구 앞 작업 공간)
    A->>S: DOCK (도킹 오차 ±3 mm, ±0.5° 주입)
    S-->>A: docked
    A->>S: 가득 찬 레인 out / 스테이션 벨트 in
    S-->>A: crate_received
    S->>A: 빈 상자 out / 비어 있는 레인 in
    A-->>S: crate_loaded (잠금 관절 ON)
    A->>A: UNDOCK → RETURN
    A->>H: rejoined (수확 로봇 뒤 0.10 m 대형)
    H->>H: 새 상자 레인으로 적재 재개
```

---

## 2. 단계별 상세

각 단계를 `트리거 → 처리 → 출력 → 성공 조건`으로 적었습니다. 속도와 거리는 `harvest_utils.harvest_waypoints()` 기본값입니다.

### 11-0 진입 조건 (핸드셰이크)
- **트리거:** `cut_done(berry_id)`
- **확인할 것:** ① `robot_a/state == FOLLOW` ② 로봇 A 속도 0 ③ 채움 레인 상자가 잠금 상태 ④ 상자가 가득 차지 않음 (직전 `fill_status().full == False`)
- **처리:** 넷 다 참이면 `crate_zone_busy = True`를 세웁니다. 이 플래그가 켜져 있는 동안 로봇 A는 움직이지 않습니다.
- **실패 시:** `wait_crate` 상태로 갑니다. 딸기를 문 채로 베드 쪽 안전 자세에서 기다리고, 시간 제한(예: 300 s)이 넘으면 경고합니다.

### 11-1 후퇴 (retreat)
- **처리:** 절단점에서 접근 반대 방향으로 0.12 m, **0.10 m/s**
- **이유:** 위로 먼저 들면 과실이 잎이나 옆 화방에 걸립니다. 바깥으로 먼저 빼야 합니다.
- **성공 조건:** TCP가 베드 가장자리에서 0.10 m 이상 통로 쪽으로 나옴

### 11-2 놓을 위치 계산 (슬롯 없음, 높이맵) — `crate_fill_monitor.py`
슬롯을 정해 두지 않고, 실제처럼 그냥 상자에 담습니다. 대신 매번 상자 안을 깊이 카메라로 보고 놓을 곳을 고릅니다.

- **처리:**
  1. **상자 확인 자세로 이동:** 손목 D455가 상자 바로 위, **상자 바닥에서 0.61 m 이상** 높이에서 아래를 봅니다. D455는 최소 측정 거리가 약 0.52 m라서, 놓기 직전 자세(상자 위 약 0.3 m)에서는 깊이를 못 잽니다(`inspection_height()`).
  2. **깊이 → 상자 좌표:** `depth_to_points(depth, K, T_crate_from_cam)`. `T_crate_from_cam`은 로봇 A의 `robot_a/crate_{A|B}` TF와 손목 카메라 TF로 만듭니다.
  3. **높이맵:** `from_points()`
     - 상자 안쪽 바닥을 1 cm 격자로 나누고, 각 칸에 딸기 윗면 높이를 기록합니다.
     - 측정되지 않은 칸(가림)은 주변 최댓값으로 보수적으로 채웁니다.
     - 반사로 튄 값은 제거합니다.
  4. **놓을 위치:** `choose_place(hm, cfg, arm_xy, berry_r)`
     - 벽에서 (반지름 + 1 cm) 이상 떨어진 칸 중, 딸기를 올렸을 때 **받쳐지는 높이가 가장 낮은 곳**을 고릅니다.
     - 높이가 같으면 **암에서 먼 쪽**을 먼저 고릅니다.
     - 딸기 윗면이 허용 높이(`h_max` = 2층 = 64 mm)를 넘는 곳은 고르지 않습니다.
- **출력:** `place_point`(상자 좌표 x, y, 받침면 z)를 TF로 월드 좌표로 바꿉니다. 그대로 `harvest_waypoints(cut_point, approach_dir, place_point_world)`의 상자 위치 인자로 넣습니다.
- **같은 촬영 한 번으로 두 가지를 합니다:** 이번 촬영이 **직전 딸기의 "놓은 후" 영상**이자 **이번 딸기의 "놓기 전" 영상**입니다. 그래서 딸기 하나에 촬영은 한 번입니다.
- **시뮬레이션 1차:** 깊이 이미지 대신 GT 딸기 위치로 `from_berries()` 높이맵을 만들어 로직을 먼저 확인합니다. 그다음 Isaac 카메라 `distance_to_image_plane`으로 바꿉니다.
- **`berry_r`:** 인식 단계(7단계)에서 잰 딸기 크기를 넘기면, 큰 딸기는 들어갈 곳만 고릅니다. 모르면 대표값 16 mm를 씁니다.

### 11-3 상자 위로 이동 (transit → above_crate)
- **처리:** `transit_z = max(절단점 z, place z + 0.10)`로 올린 뒤, 상자 위로 수평 이동합니다(**0.15 m/s**). 이동 중 툴 자세를 "수평 접근"에서 "아래를 봄"으로 바꿉니다.
- **도달 거리:** 플랜지 기준 최대 **0.67 m**입니다. M0609(0.90 m), UR5e(0.85 m) 모두 여유가 있습니다. 단, 이 값은 가정한 대형(`Formation`: 암 베이스가 수확 로봇 뒤끝에서 0.15 m, 높이 0.75 m)으로 계산했습니다. Nova Carter 장착 위치가 정해지면 다시 계산해야 합니다(10장 2번).
- **충돌 회피:** 경로상 가장 낮은 점이 상자 벽 윗면(0.60 m)보다 0.10 m 이상 높아야 합니다.

### 12-1 하강 · 놓기 (place → release)
- **처리:** TCP를 `place_point_world + (0, 0, 매달린 길이 0.06 + 0.03)`까지 **0.05 m/s**로 내립니다. 그리퍼를 열고 0.5 s 안착을 기다립니다.
- **이유:** 딸기 끝이 받침면(바닥 또는 아래층 딸기 윗면)에서 약 3 cm 위일 때 놓아야 낙하 충격이 최소가 됩니다. 받침면 높이는 높이맵에서 오므로, 2층째도 같은 규칙으로 놓습니다.

### 12-2 적재 확인
| 확인 항목 | 기준 | 시뮬레이션에서 읽는 값 |
|---|---|---|
| 상자 안에 있는가 | `verify_place(직전 높이맵, 다음 촬영 높이맵, place_xy)` → `in_place` / `rolled`(상자 안 다른 곳, 정상 처리) / `missing`(상자 밖·못 놓음) | 다음 딸기 촬영 높이맵 (1차: Fruit 강체 월드 위치로 교차 확인) |
| 낙하 충격 | 등가 낙하 높이 `v²/2g` < 0.05 m | 놓은 직후 최대 하강 속도 |
| 접촉력 (선택) | < 3 N (보수적 출발값, 실측으로 조정) | Fruit/Body 에 붙인 Contact Sensor |

결과는 `DamageMonitor`에 기록합니다.

### 12-3 딸기 고정 · 가득 참 판정
- **처리:** 적재 개수를 올리고 `/robot_a/crate_status`를 갱신합니다. 딸기는 **FixedJoint(상자↔딸기)** 로 고정합니다. 이후 주행이나 컨베이어 이송 때 딸기가 튀지 않게 하기 위해서입니다. 이때 고정은 놓인 자리 그대로 합니다(정해진 슬롯 위치로 옮기지 않음).
- **출력:** `place_done(berry_id)`, `crate_zone_busy = False`
- **가득 참 판정:** `fill_status(hm, cfg, count)` — 다음 딸기 촬영 때 얻은 높이맵으로 판정합니다. 사유가 하나라도 있으면 `crate_full(lane)`입니다.

  | 사유 | 기준 | 역할 |
  |---|---|---|
  | `no_place_candidate` | 대표 크기 딸기를 허용 높이(2층, 64 mm) 아래에 놓을 곳이 없음 | **주 기준** |
  | `level_high` | 높이 중앙값 ≥ 0.85 × 64 mm | 보조 (높이맵이 고르게 찼을 때) |
  | `max_count` | 적재 개수 ≥ 120 | 안전장치 |
  | `no_place_for_this_berry` | 이번 딸기(실측 반지름)가 들어갈 곳이 없음 (`choose_place`가 None) | 큰 딸기. 이번 딸기는 들고 기다렸다가 교환 후 새 상자에 놓음 |

  - **최고 높이(max)는 쓰지 않습니다.** 딸기 하나가 얹히거나 깊이값이 튀면, 상자가 비어 있어도 가득 참이 되기 때문입니다.
  - **p90도 쓰지 않습니다.** 시뮬레이션해 보면 2층이 1/3쯤 찼을 때(74개) 멈춥니다. 중앙값 기준이면 86~95개까지 채웁니다.
  - **"가득 참"은 지금 들고 있는 딸기를 놓은 뒤에 알립니다.** 다만 `no_place_for_this_berry`는 예외입니다. 이 경우는 놓기 전에 알게 되므로, 딸기를 든 채로 교환이 끝나기를 기다립니다(`WAIT_CRATE`, 시간 제한 있음).

### 12-4 로봇 A 교환 사이클
| 상태 | 처리 | 완료 이벤트 | 실패 처리 |
|---|---|---|---|
| `FOLLOW` | 수확 로봇 뒤 0.10 m 간격을 유지합니다(Phase 1: 수확 로봇 자세 + 오프셋을 그대로 적용) | `crate_full` | — |
| `GO_STATION` | 통로를 따라 출입구 쪽으로 나가 작업 공간의 도킹 접근점까지 갑니다 | `arrived` | 경로 막힘 → 정지 후 재시도 |
| `DOCK` | Dock 기준점을 스테이션 `dock_pos`에 맞춥니다. **VL 마커 오차를 랜덤 주입**합니다 | `docked` | 정렬 오차가 허용치를 넘으면 후진 후 재도킹, 최대 3회 |
| `TRANSFER` | `plan_exchange()` 순서대로 진행합니다. ① 잠금 해제 → 가득 찬 레인 out / 스테이션 벨트 in ② 스테이션 벨트 out → 빈 레인 in → 잠금 ON | `transfer_done` | 시간 제한(이송 거리 ÷ 벨트 속도 × 2) 초과 → `jam`, 역방향 후 1회 재시도 |
| `UNDOCK` | 0.3 m 후진합니다 | `undocked` | — |
| `RETURN` | 수확 로봇의 현재 위치 뒤로 갑니다 | `rejoined` | — |

**레인 교대:** 1:1 교환이므로 빈 상자를 받은 레인이 다음 채움 레인이 됩니다. 두 레인 모두 암이 닿기 때문에 문제가 없습니다.

---

## 3. 상태머신 (두 로봇의 맞물림)

```mermaid
stateDiagram-v2
    direction LR
    state "수확 암 (11·12)" as ARM {
        [*] --> WAIT_CUT
        WAIT_CUT --> CHECK_A: cut_done
        CHECK_A --> WAIT_CRATE: 로봇 A 준비 안 됨
        WAIT_CRATE --> CHECK_A: rejoined
        CHECK_A --> RETREAT: 준비됨 (crate_zone_busy=ON)
        RETREAT --> TRANSIT
        TRANSIT --> PLACE
        PLACE --> VERIFY
        VERIFY --> WAIT_CUT: place_done (busy=OFF)
        VERIFY --> RECOVER: 상자 밖/충격 초과
        RECOVER --> WAIT_CUT
    }
    state "로봇 A" as RA {
        [*] --> FOLLOW
        FOLLOW --> GO_STATION: crate_full && busy=OFF
        GO_STATION --> DOCK: arrived
        DOCK --> TRANSFER: docked
        TRANSFER --> UNDOCK: transfer_done
        UNDOCK --> RETURN: undocked
        RETURN --> FOLLOW: rejoined
    }
```

**규칙 두 가지**
- `crate_zone_busy`가 켜져 있으면 로봇 A는 어떤 상태 전이도 하지 않습니다.
- 수확 로봇이 통로를 주행 중(2단계)이면 로봇 A도 `FOLLOW`로 함께 움직입니다. 이때 암은 상자 구역에 들어가지 않습니다.

---

## 4. 인터페이스

### 4-1. 1차: 한 프로세스 안 (권장 시작)
Isaac standalone 스크립트 하나에서 수확 암과 로봇 A를 같은 루프로 돌립니다. 팀 L6/L7 예제와 같은 구조입니다.

```python
class CrateLoadTask(BaseTask):        # 장면: 로봇 A + 스테이션 + 상자 (robot_a_conveyor.build_*)
    def get_observations(self):        # 로봇 A 상태, 레인별 상자 자세·적재 개수, 높이맵·놓을 위치
        ...

class PlaceController(BaseController): # 11·12단계: harvest_waypoints() 의 retreat 이후 구간을 STEPS 로 실행
    def forward(self, obs):            # L7 의 STEPS 와 같은 방식 (목표 도달 → 다음 단계)
        ...

class RobotAController(BaseController):# 12-4: next_state() 전이 + IsaacConveyorRuntime 으로 주행·이송
    ...
```
이벤트는 파이썬 큐(`events.put(("cut_done", berry_id))`)로 주고받습니다.

### 4-2. 2차: ROS2 분리 (Laptop B 로 판단 로직 이전)
| 이름 | 타입 | 방향 | 내용 |
|---|---|---|---|
| `/harvest/cut_done` | `std_msgs/Int32` | 10단계 → 우리 | 절단 완료 딸기 id |
| `/harvest/place_done` | `std_msgs/Int32` | 우리 → 6단계 | 적재 완료 |
| `/robot_a/state` | `std_msgs/String` | Isaac → B | FOLLOW / GO_STATION / DOCK / TRANSFER / UNDOCK / RETURN |
| `/robot_a/crate_status` | `std_msgs/String`(JSON) | Isaac → B | `{"fill_lane":"A","count":17,"p50_mm":21,"full":false,"reasons":[],"lanes":{"A":"filling","B":"none"}}` |
| `/robot_a/crate_zone_busy` | `std_msgs/Bool` | B → Isaac | 암이 상자 구역 사용 중 |
| `/robot_a/cmd` | `std_msgs/String` | B → Isaac | `go_station` / `follow` |
| `/robot_a/lane_cmd`, `/station/belt_cmd` | `std_msgs/String`(JSON) | B → Isaac | `{"lane":"A","dir":"out"}` |
| TF | `map → robot_a/base_link → robot_a/crate_A`, `crate_B` | Isaac → B | 11-2 깊이 → 상자 좌표 변환 |

처음에는 JSON 문자열로 시작하고, 형식이 굳으면 커스텀 msg 패키지로 바꿉니다.

---

## 5. 파라미터 (한곳에서 관리)

| 항목 | 값 | 위치 |
|---|---|---|
| 상자 | 0.40 × 0.26 × 0.10 m, 슬롯 없음, 허용 높이 64 mm(2층) | `RobotAConfig.crate`, `FillConfig` |
| 상자 확인 자세 | 상자 바닥 위 ≥ 0.61 m (D455 최소 거리 0.52 m + 상자 높이) | `inspection_height()` |
| 높이맵 격자 | 1 cm, 튄 값 기준 15 mm | `FillConfig.cell`, `from_points(spike_thresh)` |
| 레인 윗면 높이 | 0.50 m (MiR 0.30 + 모듈 0.20, 개념값) | `RobotAConfig` |
| 레인 폭 / 모듈 폭 | 0.31 / 0.62 m | `RobotAConfig.module_wid` |
| 대형 간격 | 0.10 m, 암 베이스는 수확 로봇 뒤끝에서 0.15 m | `Formation` |
| 암 속도 | 후퇴 0.10 · 이동 0.15 · 하강 0.05 m/s | `harvest_waypoints()` |
| 벨트 속도 | 0.25 m/s | `RobotAConfig.belt_speed` |
| 도킹 오차 주입 | σ = 1 mm (X, Y), σ = 0.17° (±3 mm, ±0.5° 를 3σ 로) | `docking_error_samples()` |
| 손상 기준 | 낙하 0.05 m, 접촉력 3 N | `DamageMonitor` |
| 스테이션 위치 | 출입구 쪽 `front_margin` 3 m 구역 | `build_station(dock_pos=...)` |

---

## 6. 시간 예산 (추정)

아래는 위 속도값으로 계산한 **추정치**입니다. Isaac에서 실측해 갱신합니다.

| 구간 | 계산 | 시간 |
|---|---|---|
| 11–12 한 개 (후퇴 → 확인 자세 촬영 → 놓기 → 안착 → 복귀 시작) | 0.12/0.10 + ~0.8/0.15 + 촬영·높이맵 ~1 + ~0.4/0.05 + 0.5 + 0.6 | **약 13~15 s** |
| 상자 1개 적재 (우리 구간만) | ~90개 × 14 s | 약 21 min |
| 교환 사이클 (베드 30 m 중간 지점 기준) | 왕복 주행 ~2 × 33 s @0.5 m/s + 도킹 20~30 s + 이송 2 × ~4 s + 여유 | **약 1.5~2.5 min** |

→ 상자 하나당 수확 로봇이 1.5~2.5 min 기다립니다. 줄이는 방법은 두 가지입니다.
- **2상자 모드:** A가 차면 B를 채우고, 둘 다 찼을 때 교환합니다. 대기 횟수가 절반이 됩니다.
- **로봇 A 2대 교대:** 대기가 사실상 없어집니다.

시뮬레이션에서는 1:1 교환으로 시작하고, 나중에 비교 지표로 씁니다.

---

## 7. 예외 처리

| 상황 | 감지 | 대응 |
|---|---|---|
| 로봇 A가 아직 안 옴 | 11-0 조건 거짓 | `wait_crate`: 딸기를 문 채 안전 자세에서 대기 |
| 딸기가 상자 밖으로 떨어짐 | `verify_place` = `missing` | "손실"로 기록 (시뮬레이션에서는 제거). 높이맵은 다시 찍으므로 따로 고칠 것 없음 |
| 딸기가 굴러감 | `verify_place` = `rolled` | 정상 적재로 셈. 다음 촬영 높이맵이 실제 위치를 반영 |
| 깊이 측정 실패 (빈 영상, 상자 TF 오래됨) | 유효 점 < 50 % 또는 TF 나이 > 0.2 s | 확인 자세에서 1회 재촬영 → 또 실패하면 GT/직전 높이맵 + 놓은 딸기로 추정하고 경고 |
| 큰 딸기가 들어갈 곳 없음 | `choose_place(berry_r=실측)` = None | 딸기를 든 채 교환 요청 → 새 상자에 놓음 |
| 낙하 충격 초과 | `DamageMonitor.damaged()` | 손상으로 기록, 등급 낮춤 (흐름은 계속) |
| 도킹 실패 | 정렬 오차 > 허용치 (`transfer_alignment().ok == False`) | 후진 0.3 m 후 재도킹, 3회 실패 시 정지·알림 |
| 이송 걸림 (jam) | 시간 제한 안에 상자가 도착 위치에 오지 않음 | 역방향 1 s → 재시도 1회 → 정지·알림 |
| 스테이션 빈 상자 없음 | 스테이션 재고 0 | 가득 찬 상자만 넘기고 대기 |

---

## 8. 구현 순서 (완료 기준 포함)

| # | 작업 | 사용할 코드 | 완료 기준 |
|---|---|---|---|
| 1 | `robot_a_station.usd`를 Isaac에서 열고 스크립트 이송으로 1:1 교환 | `robot_a_conveyor.py` (`IsaacConveyorRuntime.scripted_transfer`) | 가득 찬 상자 out, 빈 상자 in이 엇갈려 동작 |
| 2 | 하우스 씬 출입구 작업 공간에 스테이션 배치, 통로에 로봇 A 배치 | `build_station`, `build_robot_a` + 팀 `build_scene.py` 결과를 sublayer로 | 스테이션과 로봇 A가 베드·기둥과 겹치지 않음 |
| 3 | 로봇 A `FOLLOW` (Phase 1: 수확 로봇 자세 + 오프셋) | `move_robot_a` + `nova_carter_drive.py` 루프 | 통로 끝까지 0.10 m 간격 유지 |
| 4 | **11단계**: 가짜 `cut_done`(딸기를 그리퍼에 붙여 생성) → 후퇴 → 상자 위 | `harvest_waypoints()` 의 `retreat` 이후 구간 + M0609 IK | 가득 찰 때까지 연속으로 상자 위 도달, 충돌 0 |
| 5 | **12단계**: 놓기 · 확인 · 고정 · 가득 참 판정 (1차 GT 높이맵 `from_berries`) | `crate_fill_monitor`, `DamageMonitor` | 가득 참까지 연속 적재(≥ 80개), 높이 64 mm 이하, 상자 밖 0, 낙하 < 5 cm |
| 5b | 높이맵을 Isaac 깊이 카메라로 교체 (`distance_to_image_plane` → `depth_to_points` → `from_points`) | 손목 D455 + 상자 TF | GT 높이맵과 평균 오차 < 4 mm, 가득 참 판정 일치 |
| 6 | **12-4**: 가득 참 → 교환 사이클 → 복귀 | `next_state`, `plan_exchange`, `docking_error_samples` | 무인으로 1사이클, 도킹 오차 주입 상태에서 이송 성공 |
| 7 | 10단계와 실제 연결 (가짜 `cut_done` → 실제 절단 이벤트) | 팀 10단계 코드 | 절단 → 적재 → 교환이 끊김 없이 동작 |
| 8 (여유) | ROS2 분리, 표면 속도 이송, 2상자 모드 / 로봇 A 2대 비교 | 4-2 인터페이스 | — |

**4번이 핵심입니다.** 10단계가 완성되기 전에도, 딸기를 그리퍼에 붙인 상태로 시작하는 가짜 `cut_done`으로 11·12단계를 먼저 만들 수 있습니다. 앞 단계를 기다리지 않아도 됩니다.

---

## 9. 검증 지표

| 지표 | 목표 (초안) |
|---|---|
| 적재 성공률 (상자 안 + 손상 없음) | ≥ 95 % |
| 평균 적재 시간 (11–12, 1개) | ≤ 12 s |
| 교환 사이클 시간 | ≤ 2.5 min |
| 도킹 오차 주입 시 이송 성공률 | ≥ 99 % (오차 5000회 샘플 계산값 100 %, Isaac 실측으로 확인) |
| 상자 1개 완성까지 수확 로봇 대기 시간 | 측정 후 2상자 모드와 비교 |

---

## 10. 팀과 정할 것

1. **10 → 11 인터페이스:** 절단 직후 그리퍼 상태(과경을 문 채인지)와 `cut_done`에 담을 정보(berry_id, 현재 TCP 자세)
2. **수확 로봇 치수:** Nova Carter 위 M0609 장착 위치와 높이. 이 값으로 `Formation`(암 베이스 ↔ 로봇 A 거리, 높이)을 다시 계산
3. **플로우차트 12단계 문구:** 현재 "적재 로봇 → 컨베이어 이송"으로 되어 있음. 로봇 A가 직접 컨베이어로 넘기는 방식으로 바꿀지
4. **상자 규격·적재 높이:** 400 × 260 / 400 × 280(레인 310 mm 필요) 중 선택. 몇 층까지 쌓을지(기본 2층) 정하기
5. **상자 확인 카메라:** 손목 D455(확인 자세 0.61 m 필요) / 근거리 D405 / 로봇 A에 고정 카메라 중 선택
