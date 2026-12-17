# 딸기 수확 HRL 보상 정책 · 상태 전이 플로우차트

> 기준 코드: `envs/harvest_env.py`, `hrl_harvest/rewards.py`, `hrl_harvest/env_logic.py`, `configs/hrl.yaml`, `scripts/train_oc.py`

---

## 1. 전체 구조 요약 (공통 제약 & 환경 기준)

- **카메라·그리퍼 정렬**: `HARVEST_ROLL_DEG = 0.0`, `TCP_OFFSET = 0.244 m`, `CAM_OFFSET = (-0.0115, 0.0450, 0.0526) m`
  - 리셋 기준 카메라 높이 여유 `cam_above = z_cam - z_tcp ≈ +0.0450 m`
- **작업 거리 · 줄기 고정점**: `BED_FRONT_X = 0.65 m`, `CHAIN_ANCHOR = (0.56, 0.0, 0.45) m` (최대 기울기 `35°` 줄기도 충돌 벽과 겹치지 않도록 벽 앞 `9 cm` 고정)
- **전 구간 하드 제약 (`camera_below_penalty`)**:
  - 모든 모드에서 `cam_above < min_camera_above (0.02 m)`이면 **`-5.0` 벌점**과 함께 **즉시 종료(`terminated = True`)**

---

## 1-1. 보상 점수 책정표 및 관계 · 구조

| 구분 | 스텝 유도 보상 (매 스텝) | 접촉 · 호출 · 실패 벌점 | 성공 보상 (종료 시) |
| :--- | :--- | :--- | :--- |
| **전 모드 공통** | — | 카메라-위 위반(`cam_above < 0.02 m`): **`-5.0`** + 즉시 종료 | — |
| **`observe` (`O0`)** | 미촬영 대기: **`-0.01`** | 위반 촬영(`viol != 0`): **`-3.0`** (종료) | 유효 촬영(`viol == 0`): **`+3.0 - obstacle_err`** |
| **`push` (`O1`)** | `0.7*(0.5*r_dist - 0.5*occ) + 0.3*r_pose` (`[-1.0, 0.0]`) | 목표 접촉(`dist < 2 cm`): **`-0.5 / step`** | 통로 확보(`occ <= 0`): **`+5.0`** |
| **`approach` (`O2`)** | `0.7*r_dist + 0.3*r_pose` (`[-1.0, 0.0]`) | 장애물 접촉(`gap < 2 cm`): **`-0.5 / step`** | `dist<=1 cm` & `yaw<=10°`: **`+5.0`** |
| **`retract` (`O3`)** | `-0.2 - 0.8*clamp(dist_to_safe/0.15)` (`[-1.0, -0.2]`) | 장애물 접촉 **`-0.5 / step`**, 낙하 **`-1.0`** | 안전구역(`x <= 0.50 m`): **`+5.0`** |
| **`oc` (상위)** | 시간 비용 **`-0.005`** | 옵션 전환: `observe` **`-0.05`**, `push` **`-0.05`**, `approach` **`0.0`**<br/>실패 종료(시간초과/위반): **`-1.0`** | 최종 수확 완료(`safe`): **`+5.0`** |

```text
[매 스텝]  연속 거리/진행 유도 [-1.0 ~ 0.0]   ──▶  방향 가이드 (가까워질수록 감점 감소)
                │
                ├─ (-) 접촉/낙하/전환 벌점     ──▶  목표·장애물 충돌 및 불필요한 옵션 호출 억제
                ├─ (-) 카메라-위 위반 (-5.0)   ──▶  전 구간 최우선 하드 제약 (모든 성공 보상 상쇄 + 종료)
                ▼
[종료 스텝] (+) 성공 보너스 (+3.0 또는 +5.0) ──▶  시간 끌기·조기 자살 역설 방지 (빠른 성공이 최대 이득)
```

- **보상 역설(Reward Hacking) 차단 관계**:
  - **`observe`**: 위반 촬영(`-3.0`) < 180스텝 대기(`-1.80`) < 유효 촬영(`+3.0`) 순서라 "1스텝 오촬영 자살"보다 정직하게 거리를 맞춰 찍는 쪽이 항상 유리합니다.
  - **`push` / `approach` / `retract`**: 실패·시간 끌기는 매 스텝 음수가 누적되고, 성공 시 **`+5.0`**을 받아야만 에피소드 총점이 양수로 전환됩니다.
  - **`oc` (상위 선택)**: `approach` 호출 비용(`0.0`) < `observe`/`push` 호출 비용(`-0.05`)이므로, **안 가려진 딸기는 바로 `approach`**하고 **정말 가려졌을 때만 `push`·`observe`를 쓰도록** 계층적 우선순위가 형성됩니다.

---

## 2. 모드별 보상 점수 정책 상세

### 2.1 `observe` (`O0` 인식 — PC 1)
목표: 유효 촬영 조건(`violations == 0`)을 만족하는 위치·자세·속도로 이동한 뒤 촬영 트리거(`act[4] > 0`)를 눌러 장애물 스냅샷 오차를 최소화

- **유효 촬영 조건 (`violations == 0`)**:
  1. 카메라-목표 거리 `0.25 m (d_min) <= dist <= 1.0 m (d_max)`
  2. 목표가 시야각 내 (`angle <= 0.30 rad`)
  3. 카메라 시선(LoS) 비가림 (`los_blocked == False`)
  4. `cam_above >= 0.02 m`
  5. 관절 한계 여유 (`soft_joint_pos_limits` 내 `0.02 rad` 이상)
  6. 정지 촬영 (`ee_speed <= 0.02 m/s`)
- **보상 수식 (`reward_observe`)**:
  - 미촬영 스텝: **`-0.01 / step`** (`observe_step_cost`)
  - 유효 촬영 (`captured & violations == 0`): **`+3.0 - obstacle_err`** (즉시 성공 종료)
  - 위반 촬영 (`captured & violations != 0`): **`-3.0`** (즉시 종료)
  - 카메라-위 위반: 추가 **`-5.0`** (즉시 종료)
- **설계 의도**: 180스텝 대기(`-1.80`)보다 오촬영(`-3.0`)이 더 불리하므로, 1스텝 만에 아무 데서나 찍고 끝내는 Reward Hacking을 방지하고 유효 거리·속도 정렬을 유도합니다.

---

### 2.2 `push` (`O1` 밀어내기 — PC 1 · PC 2)
목표: 목표 딸기(`tgt`)를 건드리지 않고 접근 통로(`pre -> tgt`) 안의 방해 딸기·줄기를 통로 밖(`occupancy <= 0.0`)으로 밀어내기

- **보상 수식 (`reward_push`)**:
  - 거리 유도 `r_dist = -clamp((0.04 - d_obs_to_tgt) / 0.04, 0.0, 1.0)` (`4.0 cm` 이상 밀어내도 추가 감점 없음)
  - 통로 점유 반영 `r_p = 0.5 * r_dist - 0.5 * occupancy` (`occupancy ∈ [0, 1]`)
  - 자세 페널티 `r_pose`: `|yaw_err| <= 10°`이면 `0.0`, 초과 시 `-clamp(|yaw_err| / 90°, 0.0, 1.0)`
  - 기본 스텝 보상: **`0.7 * r_p + 0.3 * r_pose`** (`[-1.0, 0.0]`)
  - 목표 딸기 접촉 벌점: `dist(tcp, tgt) < 0.02 m`일 때 **`-0.5 / step`**
  - **성공 보너스**: `occupancy <= 0.0` 달성 시 **`+5.0`** (성공 종료)
  - 카메라-위 위반: 추가 **`-5.0`** (즉시 종료)

---

### 2.3 `approach` (`O2` 접근 — PC 1)
목표: 주변 장애물과 부딪히지 않고 목표 파지점까지 위치 오차 `<= 1 cm`, 자세 오차 `<= 10°`로 접근

- **보상 수식 (`reward_approach`)**:
  - 거리 유도 `r_dist`: `dist <= 0.01 m`이면 `0.0`, 아니면 `-clamp(dist / 0.15, 0.0, 1.0)`
  - 자세 페널티 `r_pose`: `|yaw_err| <= 10°`이면 `0.0`, 초과 시 `-clamp(|yaw_err| / 90°, 0.0, 1.0)`
  - 기본 스텝 보상: **`0.7 * r_dist + 0.3 * r_pose`** (`[-1.0, 0.0]`)
  - 주변 장애물 접촉 벌점: `min_dist(tcp, obst) < 0.02 m`일 때 **`-0.5 / step`**
  - **성공 보너스**: `dist <= 0.01 m` & `|yaw_err| <= 10°` 동시 달성 시 **`+5.0`** (성공 종료)
  - 카메라-위 위반: 추가 **`-5.0`** (즉시 종료)

---

### 2.4 `retract` (`O3` 회수 — PC 1 · PC 2)
목표: 절단 후 파지한 딸기를 떨어뜨리지 않고 주변 줄기·장애물을 피해 베드 앞 안전구역(`x <= 0.65 - 0.15 = 0.50 m`)까지 안전 탈출

- **보상 수식 (`reward_retract`)**:
  - 진행 유도 `prog = -0.2 - 0.8 * clamp(dist_to_safe / 0.15, 0.0, 1.0)` (`dist_to_safe = max(tgt_x - 0.50, 0.0)`)
  - 주변 줄기·장애물 접촉 벌점: `min_dist(tcp, obst) < 0.02 m`일 때 **`-0.5 / step`**
  - 파지 낙하 벌점 (`dropped == True`): **`-1.0`**
  - **성공 보너스**: 안전구역 진입(`in_safe_zone == True`) 시 **`+5.0`** (성공 종료)
  - 카메라-위 위반: 추가 **`-5.0`** (즉시 종료)

---

### 2.5 `oc` (상위 Option-Critic — `named` · `pure`)
목표: 상황(가림 등급 `grade0`, 스냅샷 신선도)에 맞춰 최소 비용으로 옵션을 전환·선택해 최종 수확(`in_safe_zone`) 완료

- **매 스텝 보상**:
  - 기본 시간 비용: **`-0.005 / step`** (아무것도 안 하고 버티는 시간 끌기 방지)
  - 옵션 전환 호출 비용 (`OPTION_CALL_COST`, `OC_HIGH`에서 옵션 변경 시 1회 차감):
    - `observe`: **`-0.05`**
    - `push`: **`-0.05`**
    - `approach`: **`0.0`**
  - 카메라-위 위반: 추가 **`-5.0`** (즉시 종료)
- **종료 보상 (`reward_high`)**:
  - 수확 성공(`safe == True`): **`+5.0`** (호출·카메라 비용 차감 후)
  - 실패 종료(시간 초과 또는 카메라 위반): **`-1.0`** (호출·카메라 비용 차감 후)
- **VG (Vision-Guided) 스케줄 (`named` 모드)**:
  - 초기에는 규칙 판정(`rule_option`: 기구학 불가 `SKIP` → 관측 오래됨 `OBSERVE` → 가림 중/강 `PUSH` → 그 외 `APPROACH`) 비율을 높게 두고, 학습 성공률(`ema_sr ∈ [0, 1]`)과 iteration에 따라 `vg_ratio`를 점진적으로 낮춰 학습된 상위 정책으로 이양

---

## 3. 전체 보상 · 상태 전이 플로우차트

```mermaid
flowchart TD
    START(["에피소드 리셋<br/>목표·장애물(tilt_quat 보존) 스폰<br/>cam_above = +0.045 m"]) --> CHECK_CAM{"전 구간 하드 제약<br/>cam_above < 0.02 m?"}

    CHECK_CAM -- "예 (위반)" --> PEN_CAM["-5.0 벌점 + 즉시 종료<br/>(terminated = True)"]
    CHECK_CAM -- "아니오 (정상)" --> MODE{"실행 모드 선택"}

    MODE -- "하위 옵션 사전학습<br/>(train_option.py)" --> SUB_OPT{"옵션 종류"}
    SUB_OPT -- "observe (O0)" --> OBS_STEP["미촬영: -0.01/step<br/>위반 촬영: -3.0 (종료)<br/>유효 촬영: +3.0 - err (성공)"]
    SUB_OPT -- "push (O1)" --> PUSH_STEP["통로 점유·거리 연속 보상 [-1, 0]<br/>목표 접촉 -0.5/step<br/>occ <= 0 달성 시 +5.0 (성공)"]
    SUB_OPT -- "approach (O2)" --> APPR_STEP["거리·자세 연속 보상 [-1, 0]<br/>장애물 접촉 -0.5/step<br/>dist<=1cm & yaw<=10deg 시 +5.0 (성공)"]
    SUB_OPT -- "retract (O3)" --> RET_STEP["안전구역 거리 연속 보상 [-1, -0.2]<br/>장애물 접촉 -0.5/step<br/>x <= 0.50m 진입 시 +5.0 (성공)"]

    MODE -- "상위 Option-Critic<br/>(train_oc.py)" --> OC_HIGH["OC_HIGH: 상위 정책 옵션 선택<br/>스텝 -0.005 + 전환비용(obs/push -0.05)"]
    OC_HIGH --> OC_VG{"named 모드 &<br/>VG 비율 해당?"}
    OC_VG -- "예" --> RULE["규칙 옵션(rule_option) 강제"]
    OC_VG -- "아니오" --> POLICY["학습된 상위 정책(π_Ω) 선택"]

    RULE --> EXEC["선택 옵션 실행<br/>(observe / push / approach)"]
    POLICY --> EXEC
    EXEC --> APPR_OK{"접근 성공?<br/>(approach_ok)"}
    APPR_OK -- "아니오" --> OC_HIGH
    APPR_OK -- "예" --> OC_CUT["OC_CUT: 잡기·절단 시퀀스<br/>1.06 rad(0.2s) -> 1.165 rad"]
    OC_CUT --> CUT_RES{"절단 판정<br/>finger >= 1.130 rad?"}
    CUT_RES -- "실패" --> OC_HIGH
    CUT_RES -- "성공 (held=True)" --> OC_RET["OC_RETRACT: 회수 실행<br/>(named=고정 retract actor / pure=상위 계속)"]
    OC_RET --> SAFE_CHK{"안전구역 진입?<br/>(x <= 0.50 m)"}
    SAFE_CHK -- "도달 (성공)" --> OC_WIN["종료 보상 +5.0<br/>ema_sr 갱신"]
    SAFE_CHK -- "시간 초과" --> OC_FAIL["종료 보상 -1.0<br/>ema_sr 갱신"]
```
