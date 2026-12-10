# 파이프라인: 11단계(적재 공간으로 이동) · 12단계(수확 상자 적재 → 상자 교환)

> 담당 범위: 기능 플로우 **11·12단계**와, 상자가 가득 찼을 때 **적재 로봇 A(전방)·B(후방)** (각각 MiR250 + 단일 레인 컨베이어)의 교환 사이클
> 기준: 팀 설계 이미지 — 통로 안 `[B] — [수확 로봇 H] — [A]`, 통로 양 끝이 모두 출구
> 관련 문서: [robot_a_conveyor_설계.md](robot_a_conveyor_설계.md) (가능성 검토 · 치수 근거)
> 관련 코드: `robot_a_conveyor.py`, `crate_fill_monitor.py`(이 브랜치), `harvest_utils.py`·`farm_layout.py`(`djshs2017_strawberry-sim` 브랜치)

---

## 0. 범위와 경계

| 구분 | 내용 |
|---|---|
| **입력 (10단계에서 받음)** | 절단 완료 이벤트 `cut_done(berry_id)`. 이 시점에 그리퍼는 과경을 문 상태이고, 딸기는 그리퍼에 매달려 있음 |
| **11단계** | 후퇴 → 채울 상자 선택(A/B) → 상자 깊이 촬영 → 놓을 위치 계산(높이맵) → 그 상자 위로 이동 |
| **12단계** | 하강 → 놓기 → 적재 확인 → 가득 참 판정(높이맵) → (가득 차면) 그 로봇만 교환 사이클, 암은 다른 상자로 전환 |
| **출력 (다음 사이클로)** | `place_done(berry_id)` → 수확 로봇은 다음 대상(6~10단계)으로. 쓸 상자가 없으면 `wait_crate` |
| **범위 밖** | 스테이션 수거 컨베이어 이후의 물류 (플로우 12단계 괄호의 "적재 로봇 → 컨베이어 이송") |

### 등장하는 것
| 이름 | 실체 | 비고 |
|---|---|---|
| 수확 로봇 H | Nova Carter(725 × 500 × 556 mm) + Doosan M0609 + RG2 + D455, **암은 차체 가운데** | 팀 에셋 `m0609_rg2_d455.usd`, 주행은 `nova_carter_drive.py` |
| 적재 로봇 A (전방) | MiR250 + 단일 레인 컨베이어, H 앞 10 cm, 진행 방향 끝으로 나감 | `build_robot_a(role=Role.FRONT)` |
| 적재 로봇 B (후방) | 같은 구성, H 뒤 10 cm, 진행 반대 방향 끝으로 나감 | `build_robot_a(role=Role.REAR)` |
| 상자 | 400 × 260 × 100 mm, 로봇마다 1개 **가로**(긴 변이 좌우), H 쪽 끝에 대기. 슬롯 없이 2층까지(시뮬레이션 86~95개) | `RobotAConfig.crate`, `crate_fill_monitor.FillConfig` |
| 수거 스테이션 | 양방향 벨트 1줄 + 교환 위치 옆 밀기(수거 / 빈 상자 공급) | 출입구 쪽 `front_margin` 3 m 구역. 선택: 안쪽 끝에 2번째 |

**전방/후방은 진행 방향 기준**입니다. 지그재그로 다음 통로에 들어가도 앞서 가던 로봇이 계속 A 입니다. 통로마다 바뀌는 건 "출입구 쪽으로 나가는 로봇이 A 인지 B 인지"입니다.

---

## 1. 전체 흐름

```mermaid
flowchart TD
    A[10단계: 절단 완료<br/>cut_done] --> C[11-1 후퇴<br/>접근 반대 방향 12 cm]
    C --> B{11-0 채울 상자 있음?<br/>choose_active: A 또는 B<br/>FOLLOW + 정지 + 잠금}
    B -- 없음 --> W[대기 wait_crate<br/>딸기를 문 채 안전 자세<br/>시간 제한 300 s] --> B
    B -- 있음 --> D[11-2 놓을 위치 계산<br/>상자 깊이 촬영 → 높이맵 → 가장 낮은 곳]
    D --> E[11-3 상자 위 이동<br/>A 는 앞쪽, B 는 뒤쪽]
    E --> F[12-1 하강 · 놓기<br/>받침면 3 cm 위 release]
    F --> G[12-2 적재 확인]
    G -- 실패 --> X[예외 처리<br/>7장]
    G -- 성공 --> H[12-3 딸기 고정 · 가득 참 판정<br/>place_done]
    H --> I{이 상자 가득?}
    I -- 아니오 --> N[다음 대상으로<br/>6단계 복귀]
    I -- 예 --> R[12-4 그 로봇만 교환 사이클<br/>암은 다른 로봇 상자로 전환]
    R --> N
```

후퇴(11-1)는 적재 로봇과 상관없으므로 `cut_done` 직후에 먼저 합니다. 기다려야 하더라도 베드에서 빠져나온 자세로 기다립니다.

### 교환 사이클 (12-4) — A 가 가득 찬 경우
```mermaid
sequenceDiagram
    participant H as 수확 로봇(암)
    participant A as 로봇 A (전방)
    participant B as 로봇 B (후방)
    participant S as 수거 스테이션
    H->>A: crate_full
    H->>B: active = B (B 상자에 계속 적재, 대기 없음)
    A->>A: GO_STATION (앞쪽 통로 끝으로 나감 → 스테이션 또는 옆 통로로 우회)
    A->>S: DOCK 정면 (도킹 오차 ±3 mm, ±0.5° 주입)
    S-->>A: docked
    A->>S: ① 레인 out / 벨트 in (가득 찬 상자)
    S->>S: ② 옆 밀기 → 수거 ③ 빈 상자 공급
    S->>A: ④ 벨트 out / 레인 in (빈 상자, 잠금 ON)
    A->>A: UNDOCK → RETURN (같은 끝으로 다시 들어옴)
    A->>H: rejoined (H 앞 0.10 m 대형)
    Note over H: B 가 가득 차면 B 가 나가고 A 로 전환
```

---

## 2. 단계별 상세

각 단계를 `트리거 → 처리 → 출력 → 성공 조건`으로 적었습니다. 속도와 거리는 `harvest_utils.harvest_waypoints()` 기본값입니다.

### 11-1 후퇴 (retreat)
- **트리거:** `cut_done(berry_id)`
- **처리:** 절단점에서 접근 반대 방향으로 0.12 m, **0.10 m/s**
- **이유:** 위로 먼저 들면 과실이 잎이나 옆 화방에 걸립니다. 바깥으로 먼저 빼야 합니다.
- **성공 조건:** TCP가 베드 가장자리에서 0.10 m 이상 통로 쪽으로 나옴

### 11-0 채울 상자 선택 (핸드셰이크)
- **처리:** `choose_active({A: 상태, B: 상태}, 지금 채우던 로봇)` — 대형에 있는 로봇만 넣습니다.
  - 지금 채우던 상자가 아직 쓸 수 있으면 그대로 씁니다.
  - 아니면 채우던 중인 다른 상자를, 그것도 없으면 빈 상자를 고릅니다(둘 다 비었으면 A).
- **확인할 것 (고른 로봇):** ① `state == FOLLOW` ② 속도 0 ③ 상자 잠금 ON ④ 상자가 가득 차지 않음
- **처리:** 모두 참이면 그 로봇에 `crate_zone_busy = True`를 세웁니다. 켜져 있는 동안 그 로봇은 움직이지 않습니다. 이 플래그에는 **만료 시간(lease, 예: 30 s)** 을 둡니다. 암 쪽이 죽어도 로봇이 영원히 묶이지 않게 하기 위해서입니다.
- **실패 시 (`choose_active` = None, 둘 다 교환 중):** `wait_crate` 상태로 갑니다. 딸기를 문 채 안전 자세에서 기다리고, `rejoined` 이벤트로 깨어납니다. 시간 제한(예: 300 s)이 넘으면 경고합니다. 정상 운영에서는 일어나지 않습니다(6장).

### 11-2 놓을 위치 계산 (슬롯 없음, 높이맵) — `crate_fill_monitor.py`
슬롯을 정해 두지 않고, 실제처럼 그냥 상자에 담습니다. 대신 매번 상자 안을 깊이 카메라로 보고 놓을 곳을 고릅니다.

- **처리:**
  1. **상자 확인 자세로 이동:** 손목 D455가 고른 상자 바로 위, **상자 바닥에서 0.61 m 이상** 높이에서 아래를 봅니다. D455는 최소 측정 거리가 약 0.52 m라서, 놓기 직전 자세(상자 위 약 0.3 m)에서는 깊이를 못 잽니다(`inspection_height()`).
  2. **깊이 → 상자 좌표:** `depth_to_points(depth, K, T_crate_from_cam)`. `T_crate_from_cam`은 `robot_a/crate` 또는 `robot_b/crate` TF와 손목 카메라 TF로 만듭니다. 상자 TF 의 X 축은 상자 긴 변(로봇 좌우 방향)입니다.
  3. **높이맵:** `from_points()`
     - 상자 안쪽 바닥을 1 cm 격자로 나누고, 각 칸에 딸기 윗면 높이를 기록합니다.
     - 측정되지 않은 칸(가림)은 주변 최댓값으로 보수적으로 채웁니다.
     - 반사로 튄 값은 제거합니다.
  4. **놓을 위치:** `choose_place(hm, cfg, arm_xy, berry_r)`
     - 벽에서 (반지름 + 1 cm) 이상 떨어진 칸 중, 딸기를 올렸을 때 **받쳐지는 높이가 가장 낮은 곳**을 고릅니다.
     - 높이가 같으면 **암에서 먼 쪽**을 먼저 고릅니다. 가로 적재에서는 상자의 H 반대쪽 긴 벽 쪽입니다.
     - 딸기 윗면이 허용 높이(`h_max` = 2층 = 64 mm)를 넘는 곳은 고르지 않습니다.
- **출력:** `place_point`(상자 좌표 x, y, 받침면 z)를 TF로 월드 좌표로 바꿉니다. 그대로 `harvest_waypoints(cut_point, approach_dir, place_point_world)`의 상자 위치 인자로 넣습니다.
- **같은 촬영 한 번으로 두 가지를 합니다:** 이번 촬영이 **직전 딸기의 "놓은 후" 영상**이자 **이번 딸기의 "놓기 전" 영상**입니다(같은 상자일 때). 상자를 바꾼 직후에는 직전 상자의 확인을 위해 한 번 더 찍습니다.
- **시뮬레이션 1차:** 깊이 이미지 대신 GT 딸기 위치로 `from_berries()` 높이맵을 만들어 로직을 먼저 확인합니다. 그다음 Isaac 카메라 `distance_to_image_plane`으로 바꿉니다.
- **`berry_r`:** 인식 단계(7단계)에서 잰 딸기 크기를 넘기면, 큰 딸기는 들어갈 곳만 고릅니다. 모르면 대표값 16 mm를 씁니다.

### 11-3 상자 위로 이동 (transit → above_crate)
- **처리:** `transit_z = max(절단점 z, place z + 0.10)`로 올린 뒤, 상자 위로 수평 이동합니다(**0.15 m/s**). A 상자는 H 앞쪽, B 상자는 H 뒤쪽이라 암 베이스가 앞뒤로 돌아야 합니다. 이동 중 툴 자세를 "수평 접근"에서 "아래를 봄"으로 바꿉니다.
- **도달 거리:** 플랜지 기준 최대 **0.76 m**(암 베이스 0.56 m, 간격 0.10 m, 2층까지)입니다. M0609 한계 0.81 m(= 0.9 × 0.90) 안이고, A·B 가 대칭입니다. 간격이 5 cm 줄 때마다 약 5 cm 여유가 생기므로 **대형 간격 10 cm 를 넘기지 않아야** 합니다.
- **충돌 회피:** 경로상 가장 낮은 점이 상자 벽 윗면(0.60 m)보다 0.10 m 이상 높아야 합니다. Nova Carter 윗면(0.556 m)도 같은 높이대라, 앞뒤로 돌 때 팔꿈치가 차체 위를 지나는지 확인합니다.

### 12-1 하강 · 놓기 (place → release)
- **처리:** TCP를 `place_point_world + (0, 0, 매달린 길이 0.06 + 0.03)`까지 **0.05 m/s**로 내립니다. 그리퍼를 열고 0.5 s 안착을 기다립니다.
- **이유:** 딸기 끝이 받침면(바닥 또는 아래층 딸기 윗면)에서 약 3 cm 위일 때 놓아야 낙하 충격이 최소가 됩니다. 받침면 높이는 높이맵에서 오므로, 2층째도 같은 규칙으로 놓습니다.

### 12-2 적재 확인
| 확인 항목 | 기준 | 시뮬레이션에서 읽는 값 |
|---|---|---|
| 상자 안에 있는가 | `verify_place(직전 높이맵, 다음 촬영 높이맵, place_xy)` → `in_place` / `rolled`(상자 안 다른 곳, 정상 처리) / `missing`(상자 밖·못 놓음) | 다음 촬영 높이맵 (1차: Fruit 강체 월드 위치로 교차 확인) |
| 낙하 충격 | 등가 낙하 높이 `v²/2g` < 0.05 m | 놓은 직후 최대 하강 속도 |
| 접촉력 (선택) | < 3 N (보수적 출발값, 실측으로 조정) | Fruit/Body 에 붙인 Contact Sensor |

결과는 `DamageMonitor`에 기록합니다.

### 12-3 딸기 고정 · 가득 참 판정
- **처리:** 그 상자의 적재 개수를 올리고 `/crate_status`를 갱신합니다. 딸기는 **FixedJoint(상자↔딸기)** 로 고정합니다. 이후 주행이나 컨베이어 이송 때 딸기가 튀지 않게 하기 위해서입니다. 고정은 놓인 자리 그대로 합니다.
- **출력:** `place_done(berry_id)`, 그 로봇의 `crate_zone_busy = False`
- **가득 참 판정:** `fill_status(hm, cfg, count)` — 그 상자의 최신 높이맵으로 판정합니다. 사유가 하나라도 있으면 그 로봇에 `crate_full`을 보내고, 다음 딸기부터 `choose_active`가 다른 로봇을 고릅니다.

  | 사유 | 기준 | 역할 |
  |---|---|---|
  | `no_place_candidate` | 대표 크기 딸기를 허용 높이(2층, 64 mm) 아래에 놓을 곳이 없음 | **주 기준** |
  | `level_high` | 높이 중앙값 ≥ 0.85 × 64 mm | 보조 (높이맵이 고르게 찼을 때) |
  | `max_count` | 적재 개수 ≥ 120 | 안전장치 |
  | `no_place_for_this_berry` | 이번 딸기(실측 반지름)가 들어갈 곳이 없음 (`choose_place`가 None) | 큰 딸기. 이번 딸기는 **다른 로봇 상자에** 놓음 |

  - **최고 높이(max)는 쓰지 않습니다.** 딸기 하나가 얹히거나 깊이값이 튀면, 상자가 비어 있어도 가득 참이 되기 때문입니다.
  - **p90도 쓰지 않습니다.** 시뮬레이션해 보면 2층이 1/3쯤 찼을 때(74개) 멈춥니다. 중앙값 기준이면 86~95개까지 채웁니다.
  - **"가득 참"은 지금 들고 있는 딸기를 놓은 뒤에 알립니다.** 다만 `no_place_for_this_berry`는 놓기 전에 알게 되므로, 바로 다른 로봇 상자로 갑니다(다른 상자도 못 쓰면 `wait_crate`).

### 12-4 적재 로봇 교환 사이클 (A·B 공통, 가득 찬 로봇만)
| 상태 | 처리 | 완료 이벤트 | 실패 처리 |
|---|---|---|---|
| `FOLLOW` | 대형 위치 유지: A 는 H 중심 + (0.3625 + 0.10 + 0.40) m, B 는 같은 거리 뒤. 진행 방향을 보고 섬 (Phase 1: H 자세 + 오프셋) | `crate_full` (그 로봇의 `crate_zone_busy` = OFF 일 때만) | — |
| `GO_STATION` | **자기 쪽 통로 끝**으로 나갑니다(A: 앞, B: 뒤 — B 는 후진). 그 끝에 스테이션이 없으면 옆 빈 통로로 넘어가 반대쪽 끝 스테이션까지 갑니다 | `arrived` | 경로 막힘 → 정지 후 재시도, 시간 제한 넘으면 알림 |
| `DOCK` | `Dock_Front`를 스테이션 `dock_pos`에 맞춥니다. **VL 마커 오차를 랜덤 주입**합니다 | `docked` | 정렬 오차가 허용치를 넘으면 후진 후 재도킹, 최대 3회 |
| `TRANSFER` | `plan_exchange()` 4단계: ① 잠금 해제 → 레인 out / 벨트 in ② 옆 밀기(수거) ③ 옆 공급(빈 상자) ④ 벨트 out / 레인 in → 잠금 ON | `transfer_done` | 단계마다 시간 제한(이송 거리 ÷ 벨트 속도 × 2) 초과 → `jam`, 역방향 후 1회 재시도 |
| `UNDOCK` | 0.3 m 후진합니다 | `undocked` | — |
| `RETURN` | 나갔던 길을 되짚어 **같은 통로 끝으로** 다시 들어와 대형 위치로 갑니다(그래야 A 는 앞, B 는 뒤 순서가 유지됨) | `rejoined` | — |

교환에 걸리는 시간(약 1~5 min)보다 다른 상자를 채우는 시간(약 20 min)이 훨씬 길어서, 정상 운영에서는 두 로봇이 동시에 교환 중인 일이 없습니다.

---

## 3. 상태머신 (세 로봇의 맞물림)

```mermaid
stateDiagram-v2
    direction LR
    state "수확 암 (11·12)" as ARM {
        [*] --> WAIT_CUT
        WAIT_CUT --> RETREAT: cut_done
        RETREAT --> SELECT
        SELECT --> WAIT_CRATE: choose_active = None
        WAIT_CRATE --> SELECT: rejoined (이벤트)
        WAIT_CRATE --> ALARM: 300 s 초과
        SELECT --> TRANSIT: A 또는 B (busy=ON, lease)
        TRANSIT --> PLACE
        PLACE --> VERIFY
        VERIFY --> WAIT_CUT: place_done (busy=OFF)
        VERIFY --> RECOVER: 상자 밖/충격 초과
        RECOVER --> WAIT_CUT
    }
    state "적재 로봇 A / B (각각)" as RA {
        [*] --> FOLLOW
        FOLLOW --> GO_STATION: crate_full && busy=OFF
        GO_STATION --> DOCK: arrived
        DOCK --> TRANSFER: docked
        TRANSFER --> UNDOCK: transfer_done
        UNDOCK --> RETURN: undocked
        RETURN --> FOLLOW: rejoined
    }
```

**규칙**
- 어떤 로봇의 `crate_zone_busy`가 켜져 있으면 그 로봇은 상태 전이를 하지 않습니다. 다른 로봇은 영향을 받지 않습니다.
- 수확 로봇이 통로를 주행 중(2단계)이면 대형에 있는 로봇(A·B)도 `FOLLOW`로 함께 움직입니다. 이때 암은 상자 구역에 들어가지 않습니다.
- 한 로봇이 교환 중이면 H 는 그 로봇 자리를 비워 둔 채로 전진합니다. 돌아온 로봇은 H 의 **현재** 위치 기준으로 대형에 붙습니다.
- 통로 끝에서 H 가 다음 통로로 넘어갈 때는 A 가 먼저 나가 다음 통로로 들어가고, H, B 순서로 따라갑니다.

---

## 4. 인터페이스

### 4-1. 1차: 한 프로세스 안 (권장 시작)
Isaac standalone 스크립트 하나에서 수확 암과 적재 로봇 A·B 를 같은 루프로 돌립니다. 팀 L6/L7 예제와 같은 구조입니다.

```python
class CrateLoadTask(BaseTask):        # 장면: 적재 로봇 A·B + 스테이션 + 상자 (robot_a_conveyor.build_*)
    def get_observations(self):        # A·B 상태, 상자 자세·적재 개수, active, 높이맵·놓을 위치
        ...

class PlaceController(BaseController): # 11·12단계: harvest_waypoints() 의 retreat 이후 구간을 STEPS 로 실행
    def forward(self, obs):            # L7 의 STEPS 와 같은 방식 (목표 도달 → 다음 단계)
        ...

class LoaderController(BaseController):# 12-4: 로봇마다 하나. next_state() 전이 + IsaacConveyorRuntime 으로 주행·이송
    ...
```
이벤트는 파이썬 큐(`events.put(("cut_done", berry_id))`, `events.put(("crate_full", "A"))`)로 주고받습니다.

### 4-2. 2차: ROS2 분리 (Laptop B 로 판단 로직 이전)
| 이름 | 타입 | 방향 | 내용 |
|---|---|---|---|
| `/harvest/cut_done` | `std_msgs/Int32` | 10단계 → 우리 | 절단 완료 딸기 id |
| `/harvest/place_done` | `std_msgs/Int32` | 우리 → 6단계 | 적재 완료 |
| `/robot_a/state`, `/robot_b/state` | `std_msgs/String` | Isaac → B | FOLLOW / GO_STATION / DOCK / TRANSFER / UNDOCK / RETURN |
| `/crate_status` | `std_msgs/String`(JSON) | Isaac → B | `{"active":"A","A":{"state":"filling","count":17,"p50_mm":21,"full":false,"reasons":[]},"B":{"state":"empty","count":0}}` |
| `/robot_{a,b}/crate_zone_busy` | `std_msgs/Bool` | B → Isaac | 암이 그 상자 구역 사용 중 (lease 30 s) |
| `/robot_{a,b}/cmd` | `std_msgs/String` | B → Isaac | `go_station` / `follow` |
| `/robot_{a,b}/lane_cmd`, `/station/belt_cmd` | `std_msgs/String`(JSON) | B → Isaac | `{"dir":"out"}`, `{"belt":"in","side":"collect"}` |
| TF | `map → robot_{a,b}/base_link → robot_{a,b}/crate` | Isaac → B | 11-2 깊이 → 상자 좌표 변환 (상자 X = 긴 변) |

처음에는 JSON 문자열로 시작하고, 형식이 굳으면 커스텀 msg 패키지로 바꿉니다.

---

## 5. 파라미터 (한곳에서 관리)

| 항목 | 값 | 위치 |
|---|---|---|
| 상자 | 0.40 × 0.26 × 0.10 m, **가로**(로봇 X 0.26, Y 0.40), H 쪽 끝 스토퍼 1 cm, 슬롯 없음, 허용 높이 64 mm(2층) | `RobotAConfig.crate`, `crate_end_margin`, `FillConfig` |
| 상자 확인 자세 | 상자 바닥 위 ≥ 0.61 m (D455 최소 거리 0.52 m + 상자 높이) | `inspection_height()` |
| 높이맵 격자 | 1 cm, 튄 값 기준 15 mm | `FillConfig.cell`, `from_points(spike_thresh)` |
| 레인 윗면 높이 | 0.50 m (MiR 0.30 + 모듈 0.20, 개념값) | `RobotAConfig` |
| 레인 폭 / 모듈 폭 | 0.44 (상자 + 양쪽 20 mm) / 0.58 m (= MiR 폭) | `RobotAConfig.lane_width`, `module_wid` |
| 대형 | H 길이 0.725 m, 암은 가운데, 간격 0.10 m, 암 베이스 높이 0.56 m | `Formation` |
| 암 속도 | 후퇴 0.10 · 이동 0.15 · 하강 0.05 m/s | `harvest_waypoints()` |
| 벨트 속도 | 0.25 m/s | `RobotAConfig.belt_speed` |
| 도킹 오차 주입 | σ = 1 mm (X, Y), σ = 0.17° (±3 mm, ±0.5° 를 3σ 로) | `docking_error_samples()` |
| 손상 기준 | 낙하 0.05 m, 접촉력 3 N | `DamageMonitor` |
| 스테이션 위치 | 출입구 쪽 `front_margin` 3 m 구역 (선택: 안쪽 끝 `back_margin` 을 3 m 로 늘려 2번째) | `build_station(dock_pos=...)` |

---

## 6. 시간 예산 (추정)

아래는 위 속도값으로 계산한 **추정치**입니다(`exchange_trip`, 베드 30 m 가정). Isaac에서 실측해 갱신합니다.

| 구간 | 계산 | 시간 |
|---|---|---|
| 11–12 한 개 (후퇴 → 확인 자세 촬영 → 놓기 → 안착 → 복귀 시작) | 0.12/0.10 + ~0.8/0.15 + 촬영·높이맵 ~1 + ~0.4/0.05 + 0.5 + 0.6 | **약 13~15 s** |
| 상자 1개 적재 (우리 구간만) | ~86개 × 14 s | 약 20 min |
| 교환: 나간 쪽 끝에 스테이션 있음 (통로 5 m 지점에서 B) | 왕복 (5 + 3) × 2 m @0.5 m/s + 도킹 25 s + 교환 20 s | **약 1.3 min** |
| 교환: 안쪽 끝 2번째 스테이션 (5 m 지점에서 A) | 왕복 (25 + 3) × 2 m + 45 s | 약 2.6 min |
| 교환: 옆 통로로 우회 (5 m 지점에서 A) | 왕복 (25 + 3 + 2.6 + 30) × 2 m + 45 s | 약 4.8 min |

→ 가장 오래 걸리는 우회(통로 시작점에서 약 5 min)도 다른 상자를 채우는 20 min 보다 짧습니다. 통로 1개(딸기 600개 가정)를 시뮬레이션하면 **교환 6회, 수확 로봇 대기 0 s** 입니다(`test_no_harvester_wait_with_two_loaders`). 이전 설계(로봇 1대)는 상자마다 1.5~2.5 min 기다렸습니다.

---

## 7. 예외 처리

| 상황 | 감지 | 대응 |
|---|---|---|
| 쓸 상자가 없음 (둘 다 교환 중) | `choose_active` = None | `wait_crate`: 딸기를 문 채 안전 자세에서 대기, `rejoined` 이벤트로 깨어남, 300 s 넘으면 알림 |
| 딸기가 상자 밖으로 떨어짐 | `verify_place` = `missing` | "손실"로 기록 (시뮬레이션에서는 제거). 높이맵은 다시 찍으므로 따로 고칠 것 없음 |
| 딸기가 굴러감 | `verify_place` = `rolled` | 정상 적재로 셈. 다음 촬영 높이맵이 실제 위치를 반영 |
| 깊이 측정 실패 (빈 영상, 상자 TF 오래됨) | 유효 점 < 50 % 또는 TF 나이 > 0.2 s | 확인 자세에서 1회 재촬영 → 또 실패하면 GT/직전 높이맵 + 놓은 딸기로 추정하고 경고 |
| 큰 딸기가 들어갈 곳 없음 | `choose_place(berry_r=실측)` = None | 다른 로봇 상자에 놓음. 그것도 안 되면 `wait_crate` |
| IK 실패 (놓을 위치에 못 감) | IK 해 없음 | 같은 높이맵에서 다음 후보로 최대 3회 → 다른 로봇 상자 → 실패 시 busy 해제 후 알림 |
| 낙하 충격 초과 | `DamageMonitor.damaged()` | 손상으로 기록, 등급 낮춤 (흐름은 계속) |
| 도킹 실패 | 정렬 오차 > 허용치 (`transfer_alignment().ok == False`) | 후진 0.3 m 후 재도킹, 3회 실패 시 정지·알림 |
| 이송 걸림 (jam) | 시간 제한 안에 상자가 다음 위치에 오지 않음 | 역방향 1 s → 재시도 1회 → 정지·알림 |
| 스테이션 빈 상자 없음 | 공급 재고 0 | 가득 찬 상자만 넘기고, 빈 레인으로 대형에 복귀하지 않고 스테이션에서 대기·알림 |
| 우회 통로 막힘 | 경로 계획 실패 | 반대쪽 끝(안쪽) 스테이션이 있으면 그쪽, 없으면 통로 끝에서 대기·알림 |

---

## 8. 구현 순서 (완료 기준 포함)

| # | 작업 | 사용할 코드 | 완료 기준 |
|---|---|---|---|
| 1 | `robot_a_station.usd`를 Isaac에서 열고 스크립트 이송으로 4단계 교환 | `robot_a_conveyor.py` (`IsaacConveyorRuntime.scripted_transfer`) | 가득 찬 상자 수거, 빈 상자가 로봇 스토퍼까지 |
| 2 | 하우스 씬 출입구 작업 공간에 스테이션 배치, 통로에 A·H·B 대형 배치 | `build_station`, `build_robot_a(role=...)` + 팀 `build_scene.py` 결과를 sublayer로 | 베드·기둥과 겹치지 않음 |
| 3 | A·B `FOLLOW` (Phase 1: H 자세 + 앞뒤 오프셋) | `move_robot_a` + `nova_carter_drive.py` 루프 | 통로 끝까지 간격 0.10 ± 0.02 m 유지 |
| 4 | **11단계**: 가짜 `cut_done`(딸기를 그리퍼에 붙여 생성) → 후퇴 → A/B 상자 위 | `harvest_waypoints()` 의 `retreat` 이후 구간 + M0609 IK, `choose_active` | A·B 상자 모두 2층까지 도달, 충돌 0 |
| 5 | **12단계**: 놓기 · 확인 · 고정 · 가득 참 판정 (1차 GT 높이맵 `from_berries`) | `crate_fill_monitor`, `DamageMonitor` | 가득 참까지 연속 적재(≥ 80개) 후 다른 상자로 전환, 높이 64 mm 이하, 상자 밖 0, 낙하 < 5 cm |
| 5b | 높이맵을 Isaac 깊이 카메라로 교체 (`distance_to_image_plane` → `depth_to_points` → `from_points`) | 손목 D455 + 상자 TF | GT 높이맵과 평균 오차 < 4 mm, 가득 참 판정 일치 |
| 6 | **12-4**: B → 출입구 스테이션 교환 → 복귀 | `next_state`, `plan_exchange`, `docking_error_samples` | 무인 1사이클, 도킹 오차 주입 상태에서 이송 성공 |
| 6b | A → 우회 경로(또는 안쪽 끝 스테이션) 교환 → 같은 끝으로 복귀 | 6번 + 옆 통로 경로 | 대형 순서 유지, 수확 로봇 대기 0 |
| 7 | 10단계와 실제 연결 (가짜 `cut_done` → 실제 절단 이벤트) | 팀 10단계 코드 | 절단 → 적재 → 교환이 끊김 없이 동작 |
| 8 (여유) | ROS2 분리, 표면 속도 이송, 지그재그 다음 통로 | 4-2 인터페이스 | — |

**4번이 핵심입니다.** 10단계가 완성되기 전에도, 딸기를 그리퍼에 붙인 상태로 시작하는 가짜 `cut_done`으로 11·12단계를 먼저 만들 수 있습니다. 6번(B, 짧은 경로)을 먼저 하고 6b(A, 우회)는 그다음에 합니다.

---

## 9. 검증 지표

| 지표 | 목표 (초안) |
|---|---|
| 적재 성공률 (상자 안 + 손상 없음) | ≥ 95 % |
| 평균 적재 시간 (11–12, 1개) | ≤ 15 s |
| 교환 사이클 시간 | 나간 쪽 스테이션 ≤ 3 min, 우회 ≤ 6 min |
| 도킹 오차 주입 시 이송 성공률 | ≥ 99 % (오차 5000회 샘플 계산값 100 %, Isaac 실측으로 확인) |
| 통로 1개 수확 중 수확 로봇 대기 시간 | 0 s (계산값), Isaac 실측으로 확인 |

---

## 10. 팀과 정할 것

1. **10 → 11 인터페이스:** 절단 직후 그리퍼 상태(과경을 문 채인지)와 `cut_done`에 담을 정보(berry_id, 현재 TCP 자세, `holding`)
2. **수확 로봇 치수:** Nova Carter 위 M0609 장착 위치(가운데 가정)와 높이(0.56 m 가정). 바뀌면 `Formation`으로 도달 거리 다시 계산
3. **전방 로봇 A 복귀 방법:** 옆 통로 우회(스테이션 1곳) / 안쪽 끝 2번째 스테이션(`back_margin` 2 → 3 m) 중 선택
4. **스테이션 형식:** 도킹점 1곳 + 양방향 벨트 + 옆 밀기(기본) / 도킹점 2곳(내려놓는 곳·받는 곳, 단방향 벨트)
5. **플로우차트 12단계 문구:** 현재 "적재 로봇 → 컨베이어 이송". 적재 로봇이 스테이션 컨베이어로 직접 넘기는 방식으로 바꿀지
6. **상자 규격·적재 높이:** 400 × 260 가로(기본). 몇 층까지 쌓을지(기본 2층)
7. **상자 확인 카메라:** 손목 D455(확인 자세 0.61 m 필요) / 근거리 D405 / 적재 로봇에 고정 카메라 중 선택
8. **베드 길이:** 30 m 가정. 팀 `FarmConfig` 값으로 교환 시간 다시 계산
