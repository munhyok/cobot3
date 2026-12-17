# README_V4.md — 딸기 수확 HRL v4 환경·물리·학습 종합 가이드

> **핵심 목표**: 실제 3D 9대 온실 월드(`final_test_v3.usd`)에서 가림 처리(`observe` 재관측 + `push` 물리 밀기 + `approach` 접근 + `retract` 회수)를 모두 수행하는 **완성형 Option-Critic(`oc` named) HRL 모델**을 학습·평가하고, ROS 전달용 `.npz`로 내보낸다.

---

## 1. 모델 진화 계보 (`v2` → `v3` → `v4`)

| 버전 | 환경 | 정책 구조 | 가림 처리 (`observe`/`push`) | 한계 및 해결 |
|---|---|---|---|---|
| **v2 (경량 OC)** | `HarvestEnv` (단일 베드, `z≈0.35 m`) | Option-Critic (`pi_head`, `beta_head`, `q_head` + 하위 3옵션) | 있음 (경량 환경) | 온실 높이와 11 cm 차이, `train_oc.py`의 `vg` 미적용 버그 |
| **v3 (`v3_isaac`)** | `final_test_v3.usd` 9대 온실 (`z≈0.24 m`) | `approach` 단일 MLP (상위 정책·`push` 제거) | 없음 | `z` 하한 클램프 의존 → `v4` 기준선 seed3 `0.0%` (4절) |
| **v4 (온실 HRL)** | `HarvestV4Env` (9대 온실 + 동적 물리 체인) | **Option-Critic (`oc` named) 전체 복원** | **있음 (실제 물리 밀기 + 재관측)** | `vg` (`extras["rule_option"]`) 정상 적용, 높이·회전·매크로 통합 |

---

## 2. 환경 및 물리 설계 (`envs/harvest_v4_env.py`, `V4_CONTRACT.md`)

### 2.1 온실 씬 구성 (`HarvestV4SceneCfg`)
- **온실 배경**: `world/integration/final_test_v3.usd` (`/World/Greenhouse`), 9대 공유 정적 `AssetBase` (`replicate_physics=False`)
- **9대 로봇 배치 (`num_envs=9`)**: 3통로(`Y = -1.92, -0.02, 1.91`) × 3구역(`X = 0.50, 2.50, 4.50`), `side = ±1` (±90° 회전), `FLOOR_TO_M0609_Z = 0.5543 m`
- **동적 물리 체인 (환경당 5개)**:
  - `TargetChain` 1개 + `Obstacle_0..3` 4개 (`berry_chain_*.usd`, `MultiUsdFileCfg(..., random_choice=True)`)
  - 상단 고정점(`fix_root_link=True`)에 매달린 다관절 줄기 + 과실 바디로, USD 내 스프링 강성·감쇠·충돌체가 살아 있어 **그리퍼로 밀면 휘어지고 놓으면 탄성으로 복원**된다.

### 2.2 왜 845개 전체가 아니라 5개만 물리 체인으로 바꾸는가?
1. **온실 정적 딸기 충돌체 = `0개`**: Phase 1 확인 시험 결과 `mapping.json`에 있는 845개 정적 딸기(`완숙 634 + 미숙 211`)는 모양만 있고 `CollisionAPI`가 없어 물리 방해가 없다. (온실 전체의 `CollisionAPI`는 227개이며, 이름에 berry/stem 이 들어간 7개는 모두 `YStation` 설비다. 잎·줄기 덤불에 충돌체가 없는지는 따로 확인하지 않았다.)
2. **연산량 및 안정성**: 845개 전체를 다관절 물리 체인으로 바꾸면 수천 개의 관절이 매 스텝(`120 Hz`) 계산되어 FPS 폭락·VRAM 초과가 발생한다.
3. **하이브리드 시각화**: 로봇 1대가 작업 반경(`~0.72 m`) 내에서 실제로 만지는 5개 위치만 물리 체인으로 대체하고, 그 5개와 **자리가 겹치는 정적 딸기만 `MakeInvisible()`로 숨겨** 화면 이중 겹침을 방지한다. (단, 온실 배경의 정적 잎·줄기 덤불 충돌은 시뮬레이션하지 않음)
   - 숨김은 화면에만 적용된다 (Phase 1 의 숨김 전 [2]·숨김 후 [3] 체인 처짐 수치가 같음). 한 번 숨긴 딸기는 다시 보이지 않으므로, 학습이 길어지면 목표·주변 딸기가 화면에서 점점 사라진다.

### 2.3 좌표계·관측·행동·안전 매크로
- **좌표 변환**: `_state()`에서 월드 좌표를 로봇 베이스 기준 로컬 프레임(`lx = side·rel_y`, `ly = -side·rel_x`, `lz = rel_z - 0.5543`)으로 변환하고, `_pre_physics_step()`에서 다시 월드로 역변환해 `DifferentialIK`에 전달한다.
- **관측 (`OBS_DIM=40`) / 행동 (`ACT_DIM=5`)**: 기존 `OptionActor(40 → 256³ → 5, ELU)`와 100% 호환(`Δx, Δy, Δz, Δyaw, trigger`).
- **안전·매크로 보강**:
  - `observe_macro = True`: `d_cam < d_min + 0.03` 회피 + `cam_z → tgt_z` 높이 정렬 + `cam → tgt` 조준 `yaw`로 스텝당 부드럽게 수평 자세(`retract_link6_target`) 회전 → `yaw_diff <= 0.15` & `speed <= 0.02 m/s` 만족 시 촬영 (12:30~12:38 `fix2~fix4`)
  - `straight_retract_macro = True`: 절단 후 직선 후퇴 (행동 `[-1, 0, +0.5, 0, 0]` = 1스텝 x −1 cm · z +0.5 cm). 12:16~12:18 수정: 후퇴 중 손목 자세 목표를 **현재 툴 yaw 의 수평 자세**(툴 +Z 수평, 툴 +Y 위)로 고정하고, link_6 위치도 그 수평 자세 기준으로 계산한다 (`horizontal_tool_quat`, `retract_link6_target`, 테스트 `tests/test_v4_retract.py`). 이전에는 현재 자세를 그대로 유지해, 숙여진 손목이 계속 숙여진 채 당겨졌다 (5절 "STEP A · A-2 결과와 진단").
  - **상대 안전 구역**: `grasp_cmd[:, 0] - safe_zone_margin_m(0.15 m)` 기준으로 온실 타겟 범위(`0.42~0.70 m`) 전 구간에서 정상 회수 판정

---

## 3. 가림 배치 및 물리 밀기(`push`) 구현 (`v4_data/target_table.json`)

- **도달 가능 온실 완숙 딸기**: 총 **37개** (`정차 0..8별: 2, 3, 1, 2, 3, 3, 6, 10, 7개`)
- **로컬 Z 분포**: `0.189 ~ 0.289 m` (평균 `0.240 m`) — 경량 `HarvestEnv`(`0.294 ~ 0.416 m`)보다 약 10~12 cm 낮다.
- **실제 온실의 가림 등급 분포 = 사실상 전부 `grade 0`**:
  - `v4_occlusion_stats.py` (미숙 최근접 4개 기준): 37개 모두 `grade 0`
  - 주변 완숙 딸기까지 장애물로 넣어 다시 계산 (최근접 딸기 8개, PC1 확인): `grade 0` 36개 · `grade 1` 1개, 최대 통로 점유율 `0.226` (`grade 2` 기준 `0.3` 미만)
  - 목표와 가장 가까운 딸기 거리: 최소 5.6 cm · 중앙값 7.8 cm (니퍼 통로 반경 2.5 cm)
  - → 9개 정차 위치에서는 `push`·`observe`가 필요한 실제 상황이 없다. `grade 1~3`은 아래의 **인공 배치로만** 학습되며, 통합 시연 월드에서는 상위 정책이 거의 항상 `approach`를 고르게 된다. 가림 처리를 시연하려면 시연용 딸기 배치를 따로 만들어야 한다.
  - 학습 목표가 37개 위치뿐이다 (정차 2번은 1개) → 위치를 외울 위험이 있다.
- **하이브리드 가림 커리큘럼**:
  - `grade 0`일 때: `Obstacle_0..3` 모두 실제 온실 최근접 미숙 딸기 좌표 사용
  - `grade 1~3`일 때: `Obstacle_0` 동적 체인을 접근 통로(`pre → target`, 반경 `2.5 cm`) 안에 배치(`L.obstacle_layout()`)하여 **그리퍼로 물리적으로 밀어 통로를 비워야(`occ <= 0.0`)** 수확할 수 있도록 구성

---

## 4. 사전 검증 및 학습 전 기준선 결과

- **Phase 1~2 (`v4_spike_static_berries.py`, `v4_occlusion_stats.py`)**: 정적 딸기 충돌체 `0개`, 체인 폭발 없음, `target_table.json` 37개 생성
- **Phase 3~4 단위 테스트 (`pytest tests/test_v4_*.py -q`)**: **33개 전부 통과** (12:18 기준, 회수 목표 4개·평가 진단 6개 추가)
  - 전체 `pytest tests/ -q`: 130 통과 · 2 실패. 실패 2개는 v4 이전부터 있던 것이다 (`test_berry_stats.py::test_fruit_stats_from_real_file` = `~/world/...` 경로 없음, `test_env_logic.py::test_approach_success_and_safe_zone` = 기대값 불일치).
- **ROS 전달용 `.npz` (Phase 6)**: `pc1_oc_named_seed0.pt`, `pc1_v3_isaac_seed4.pt` 로 내보내 torch 원본과 비교, 최대 오차 1.2e-5
- **실기동 스모크 (`train_option_v4.py`, `train_oc_v4.py`, `eval_v4.py`)**: 에러·NaN 없음, **`fps ≈ 110~120`**

### 학습 전 기준선 (`eval_v4.py`, 100 에피소드, `--seed 777`)
| 모델 | 전체 수확률 | `cam_below` | `timeout` | 비고 |
|---|---:|---:|---:|---|
| `pc2_v3_isaac_seed3.pt` (`single`) | **0.0%** | 85.0% | 15.0% | 시작 행동 `dz = -1.00` (아래로 최대) → v4 에서 바로 손목이 꺾여 `cam_below` |
| `pc1_v3_isaac_seed4.pt` (`single`) | **11.0%** | 36.0% | 53.0% | 등급0 6.2% (n=16) · 시작 행동 `dz = +0.75` |
| `pc1_approach_seed0.pt` (`single`) | **11.0%** | 35.0% | 54.0% | 등급0 11.1% (n=18) · 시작 행동 `dz = -0.09` |
| `pc1_oc_named_seed0.pt` (`oc`) | **11.0%** | 35.0% | 54.0% | 상위 정책이 `approach` 100% 선택 (`observe`·`push` 0%) → 그 approach actor(`pc1_approach_seed0`)와 결과가 같음 |

- 시작 행동 = 실제 목표 31곳에서 같은 시작 상태(사전 접근점, 목표와 같은 높이)를 만들어 넣은 첫 행동 평균 (PC1 확인).
- **`pc2_v3_isaac_seed3` 실패 원인**: v3 환경은 그리퍼 목표 높이를 `딸기 높이 + 1 cm` 아래로 못 내려가게 막았다 (`harvest_v3_isaac_env.py` 의 `tgt_local[:, 2] = max(..., tgt_z + 0.010)`). seed3 은 이 제한에 기대어 아래로 누르는 행동을 배웠고, 제한이 없는 v4 에서는 그대로 내려가 손목이 꺾인다. (v3 에서 `yaw` 출력이 학습되지 않은 것도 사실이지만, `|dyaw|>0.5` 비율은 세 모델 모두 68~77% 로 비슷해 차이의 원인은 아니다.)
- 등급0 차이(6.2% vs 11.1%)는 1건 대 2건이라 의미 없다.

→ 따라서 `approach` 초기 가중치는 **`pc1_approach_seed0.pt`** 로 정했다. v4 의 부모 클래스(`HarvestEnv`)에서 학습해 `yaw` 사용·높이 제한 없음·성공 판정이 v4 와 같기 때문이다. `pc1_v3_isaac_seed4` 는 seed3 과 같은 v3 규칙(높이 제한, yaw 무시)으로 학습되어 지금 성적이 우연일 수 있다.
- 주의: 경량 환경 93.9% 였던 `pc1_approach_seed0` 도 v4 에서는 11% 다 (딸기 높이 10~12 cm 차이, 시작 자세의 카메라 여유 평균 2.7 cm). STEP A 후에도 등급0 성공률이 크게 오르지 않으면 환경 쪽을 먼저 의심한다.

---

## 5. Phase 5 본 학습 실행 순서 (PC1 · PC2 병렬 분담)

> **주의**: 학습 셸에서는 ROS를 `source` 하지 말 것 (`RL/deps/` 충돌 방지).  
> **이름 규약**: `pc1_v4_*_seed{n}` / `pc2_v4_*_seed{n}`로 자동 분리되어 공유 폴더에서 충돌하지 않는다.

```bash
cd ~/shared/strawberry_hrl/RL
export RL_SHARED_DIR="${RL_SHARED_DIR:-$HOME/shared/strawberry_hrl}"
```

### STEP A — 하위 옵션 병렬 미세조정 (PC1 · PC2 동시 실행, 약 35분)

- **[PC 2] `push` 옵션 미세조정 (`grade 2~3` → `pc2_v4_push_seed0.pt`)**
  ```bash
  TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option_v4.py \
    --option push --pc 2 --seed 0 --n_steps 128 --max_iterations 200 --headless \
    --init-ckpt "$RL_SHARED_DIR/pc2_push_seed0.pt" \
    2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_pc2_push_seed0.log"
  ```

- **[PC 1] `approach` 옵션 미세조정 (`grade 0~1` → `pc1_v4_approach_seed0.pt`)**
  ```bash
  TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_option_v4.py \
    --option approach --pc 1 --seed 0 --n_steps 128 --max_iterations 200 --headless \
    --init-ckpt "$RL_SHARED_DIR/pc1_approach_seed0.pt" \
    2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_pc1_approach_seed0.log"
  ```

### STEP A-2 — 하위 옵션 확인 (STEP B 전, 각 약 5분)
STEP A 결과를 4절 기준선과 같은 조건(`--seed 777 --episodes 100`)으로 평가한다. `single` 은 항상 approach 옵션으로 둔다.
```bash
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/eval_v4.py \
  --policy single --ckpt "$RL_SHARED_DIR/pc1_v4_approach_seed0.pt" --episodes 100 --seed 777 --headless \
  2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_eval_pc1_v4_approach_seed0.log"

# push 는 규칙 선택(rule)으로: 가림 등급 ≥2 이면 push, 아니면 approach
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/eval_v4.py \
  --policy rule --push "$RL_SHARED_DIR/pc2_v4_push_seed0.pt" --approach "$RL_SHARED_DIR/pc1_v4_approach_seed0.pt" \
  --episodes 100 --seed 777 --headless \
  2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_eval_rule_v4_seed0.log"
```
- approach 의 등급0 성공률이 기준선(11.1%)보다 크게 오르지 않으면 STEP B 로 가지 말고 환경·보상부터 확인한다 (STEP B 는 하위 옵션을 고정하고 상위만 학습하므로, 하위 성능이 상한이 된다).
- 결과 모아 보기: `logs/eval_v4/*.json`
- `eval_v4.py` 결과 JSON 의 진단 항목 (12:08·12:18 추가, 환경 파일은 건드리지 않고 평가 스크립트 안에서 `env._get_dones` 를 감싸 리셋 전 값을 읽음):
  - `sources`: 실제로 불러온 가중치 경로 (rule 모드의 기본 파일 대체도 표시)
  - `termination.cam_below_by_phase` / `timeout_by_phase` / `success_by_phase`: 끝난 순간의 단계 (`approach`·`push`·`observe`·`high_none`·`cut`·`retract`)
  - `termination.cam_above_end_on_cam_below_m`, `episode_min_cam_above_m`: 카메라 z − TCP z [m] (NaN/inf 제외)
  - `termination.nonfinite_cam_episodes`: 카메라 높이가 NaN/inf 였던 에피소드 수 (시뮬레이션 불안정 신호)
  - `termination.observe_timeout`: observe 중 시간 초과 에피소드 수, 그중 촬영 시도 0회 수, 끝난 순간 위반 사유
  - `termination.capture_attempts`: 촬영 시도·성공 수와 실패 사유별 수 (`too_close`·`too_far`·`out_of_fov`·`los_blocked`·`camera_below`·`kin_invalid`·`speed`)
  - `termination.retract.cam_below_kinematics` (12:47 추가): 후퇴 중 `cam_below` 종료 순간의 `tcp_x_m`, `tcp_z_m`, `link6_x_m` (`0.12 m` 클램프 도달 수), `joint_limit_margin_rad` (관절 한계 여유), `closest_joint_idx`

### STEP A · A-2 결과와 진단 (2026-12-17)

**STEP A 학습 로그**

| 옵션 | 시작 가중치 | 학습 중 하위목표 성공률 | 결과 |
|---|---|---|---|
| push (PC2) | `pc2_push_seed0` | it=1 부터 90~100% 유지 | `pc2_v4_push_seed0.pt` (best_rew −0.140) |
| approach (PC1) | `pc1_approach_seed0` | 초반 33% 까지 떨어졌다가 it=80 이후 87~100% | `pc1_v4_approach_seed0.pt` (it=120 저장, best_rew −0.104) |

- 저장 파일은 마지막 it 가 아니라 스텝 평균 보상이 가장 높았던 it 의 가중치다 (마지막 it 은 `RL/checkpoints/*_resume.pt`).
- 학습 중 성공률은 옵션 단독 목표(approach = 2.5 cm 이내 + yaw) 기준이고 확률적 행동이다. 아래 평가의 "수확" 은 절단·후퇴까지 포함한 결정론적 결과라 직접 비교할 수 없다.

**STEP A-2 평가 (`--seed 777`, 100 에피소드, 회수 수정 전)**

| | 수확 | cam_below | 시간초과 | 등급0 | 등급1 | 등급2 | 등급3 | 옵션 스텝 비율 |
|---|---|---|---|---|---|---|---|---|
| 기준선 `pc1_approach_seed0` (single) | 11% | 35% | 54% | 11.1% (n18) | 7.4% | 13.8% | 11.5% | approach 100% |
| `pc1_v4_approach_seed0` (single) | **21%** | **71%** | 8% | 23.8% (n21) | 18.8% | 19.2% | 23.8% | approach 100% |
| rule (v4 push + v4 approach, observe 기본) | 21% | 42% | 38% | 31.8% (n22) | 41.4% | 4.3% | 3.8% | observe 58%, push 15%, approach 27% |

**종료 단계 진단 (같은 두 평가)**

| | v4 approach (single) | rule |
|---|---|---|
| 성공 (모두 후퇴 끝) | 21 | 21 |
| **cam_below – 후퇴 중** | **66** | **33** |
| cam_below – 접근·push·절단 중 | 5 | 9 (접근 5, push 2, 절단 2) |
| **시간초과 – observe 중** | 0 | **32** |
| 시간초과 – 그 외 | 8 | 6 |
| cam_below 순간 카메라−TCP | 평균 1.5 cm, 최저 −17.8 cm | 평균 1.7 cm, 최저 −3.1 cm |

- approach 단독은 88% 가 접근·절단을 통과해 후퇴 단계에 들어갔지만, 그중 75% 가 **후퇴 중 손목이 꺾여** cam_below 로 끝났다 → 병목은 approach 정책이 아니라 후퇴 고정 동작. `cam_below` 기준 완화가 아니라 후퇴 동작을 고치기로 했다 (2.3절 수정). 후퇴 중 cam_below 가 모두 성공으로 바뀐다는 가정의 상한: single 87%, rule 54%.
- rule 의 두 번째 병목은 **observe 가 끝나지 않는 것** (32 에피소드). push 뒤에는 규칙상 재촬영이 필요한데 촬영이 유효해지지 않는다. 원인은 `capture_attempts` / `observe_timeout` 진단(12:18 추가)으로 확인 예정.
- rule 결과는 12:01·12:03 rule 평가(25%)와 다르다. 그 두 결과에는 사용 가중치가 기록되지 않아 같은 입력이었는지 확인할 수 없다.
- 진단을 넣은 뒤 single 결과가 진단 전과 같았다 (21% / 71% / 8%) → 진단은 결과를 바꾸지 않는다.

**회수·관측 수정 후 재평가 결과 (`--seed 777`, 100 에피소드)**

| 평가 시점 · 로그 | 모드 | 수확 | `cam_below` | 시간초과 | 핵심 개선 내용 |
|---|---|---:|---:|---:|---|
| `fix1` (`rl_v4_eval_fix1_pc1_v4_approach_seed0.log`) | `single` | **59%** | 29% | 12% | 수평 후퇴 적용 (`21% → 59%`) |
| `fix1` (`rl_v4_eval_fix1_rule_v4_seed0.log`) | `rule` | **37%** | 24% | 39% | `out_of_fov=6,198` (`valid=3`), `observe_timeout=25` |
| `fix4` (`rl_v4_eval_fix4_rule_v4_seed0.log`) | `rule` | **41.0%** | 26.0% | 35.0% | **`out_of_fov = 0`**, `valid = 31`, `observe_timeout = 14`, `grade 2=36.0%` · `grade 3=28.6%` (`retract >10스텝` `cam_below=18`) |

- 다음 확인: `eval_v4.py --policy single`로 `retract.cam_below_kinematics`를 확인해 `retract >10스텝` 원인이 `pos_min[0]=0.12` 클램프인지 관절 한계인지 확정 후 STEP B 진행.

### STEP B — `oc` 상위 Option-Critic 학습 (B안: `unripe_cut_penalty=5.0` 적용, PC1 · PC2 동시 실행, 약 65분)
`seed 2/3`에서 `unripe_cut_penalty=2.0`일 때 `it=50` 부근 `opt_frac=[0.0, 0.0, 1.0]` (`approach` 쏠림 + `unripe_cut≈21%`)이 확인되어, `--unripe_cut_penalty 5.0`으로 상향하고 두 PC 환경 버전을 통일해 새 시드(`--seed 4` vs `--seed 5`)로 학습한다.

- **[PC 2] `oc` 본 학습 (`--seed 4` → `pc2_v4_oc_seed4.pt`)**
  ```bash
  md5sum envs/harvest_v4_env.py scripts/train_oc_v4.py
  TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc_v4.py \
    --pc 2 --seed 4 --n_steps 256 --max_iterations 200 --headless \
    --unripe_cut_penalty 5.0 \
    --push "$RL_SHARED_DIR/pc2_v4_push_seed0.pt" \
    --approach "$RL_SHARED_DIR/pc1_v4_approach_seed0.pt" \
    2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_pc2_oc_seed4.log"
  ```

- **[PC 1] `oc` 시드 분산 학습 (`--seed 5` → `pc1_v4_oc_seed5.pt`)**
  ```bash
  md5sum envs/harvest_v4_env.py scripts/train_oc_v4.py
  TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/train_oc_v4.py \
    --pc 1 --seed 5 --n_steps 256 --max_iterations 200 --headless \
    --unripe_cut_penalty 5.0 \
    --push "$RL_SHARED_DIR/pc2_v4_push_seed0.pt" \
    --approach "$RL_SHARED_DIR/pc1_v4_approach_seed0.pt" \
    2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_pc1_oc_seed5.log"
  ```

### STEP C — 결정론적 평가 및 기준선 비교 (`eval_v4.py`, 약 5분)
```bash
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/eval_v4.py \
  --policy oc --ckpt "$RL_SHARED_DIR/pc2_v4_oc_seed4.pt" --episodes 100 --headless \
  2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_eval_pc2_oc_seed4.log"

TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/eval_v4.py \
  --policy oc --ckpt "$RL_SHARED_DIR/pc1_v4_oc_seed5.pt" --episodes 100 --headless \
  2>&1 | tee "$RL_SHARED_DIR/logs_txt/rl_v4_eval_pc1_oc_seed5.log"
```

### STEP D — GUI 시연 (`play_v4.py`, 선택)
```bash
TERM=xterm ~/IsaacLab/isaaclab.sh -p scripts/play_v4.py \
  --policy oc --ckpt "$RL_SHARED_DIR/pc2_v4_oc_seed7.pt" --episodes 20 --seed 777
```

### STEP E — ROS 전달용 `.npz` 내보내기 (`tools/export_policy_npz.py`, Phase 6)
```bash
~/isaacsim/python.sh tools/export_policy_npz.py \
  --ckpt "$RL_SHARED_DIR/pc2_v4_oc_seed7.pt" \
  --out "$RL_SHARED_DIR/pc2_v4_oc_seed7.npz"
```
자세한 `.npz` 형식과 ROS 관측/행동 매핑은 [V4_NPZ_FORMAT.md](V4_NPZ_FORMAT.md)를 참고한다.

---

### 최종 학습 및 평가 결과 (2026-12-17, `env md5: fb3753e3`)

1. **환경 핵심 수정 완료 (`envs/harvest_v4_env.py`)**
   - `_attach_fruit` 절단 후 충돌 잠금 해제: `TargetChain`을 로봇 위 공중(`+3.0 m`)에 주차하고 논리 목표 위치 `s["tgt"]`는 `grip`(TCP)을 추적하도록 수정.
   - `joint_3`(팔꿈치 `150°`) 한계 회피: 후퇴 중 `_retract_anchor.z`를 스텝당 `+0.006 m`씩 `0.42 m` 상한까지 상승.
   - 결과: `retract` 성공률 **98.7%** (`152/154`, `retract cam_below = 0건`, `tcp_dx_m mean = -0.151 m`).
2. **Phase B/C 옵션 미세조정 및 게이트 (`200ep`, `--seed 777`)**
   - `pc1_v4_approach_seed1.pt` (`--start_spread 0.15`): 단독(`single`) 수확률 **`76.0%`** (`g0 88.9% / g1 82.4% / g2 69.1% / g3 65.3%`).
   - `rule --skip_observe` (`pc2_v4_push_seed1.pt` + `pc1_v4_approach_seed1.pt`): **`64.5%`** (종료 거리 편차 `dist_to_pre mean 13.8 cm` 및 스프링 복원으로 `approach timeout` 4배 증가).
3. **Phase D 최종 OC (`--step_cost 0.02 --unripe_cut_penalty 5.0 --skip_observe_vg`, `hold_options=True`, `200ep`, `--seed 777`)**
   - `pc2_v4_oc_seed7.pt` (PC2) · `pc1_v4_oc_seed8.pt` (PC1) 모두 **동일 최고치 `76.0%` (`152/200`)** 수렴 (`approach` 100%, `cam_below 10.0%`, `timeout 3.5%`, `unripe_cut 21건`, `nonfinite 0건`).
   - 최종 ROS 배포용 내보내기 완료: `$RL_SHARED_DIR/pc2_v4_oc_seed7.npz` (`kind=oc`, `obs=40`, `act=5`).

---

## 6. 알려진 문제 (2026-12-17 12:20 기준, 학습을 막지는 않음)

| 항목 | 내용 | 영향 |
|---|---|---|
| `Episode/success` 로그 | `HarvestV4Env._get_dones` 가 부모 `_get_dones` 를 먼저 부르므로, 부모의 옛 안전구역(`BED_FRONT_X=0.65`) 기준 성공도 `ep_success` 에 쌓인다 | `extras["log"]` 의 값만 부풀 수 있음. 러너·평가는 `harvest_success`(새 기준)를 써서 영향 없음 |
| 주차 체인 위치 | 안 쓰는 장애물 체인은 로봇 뒤 1.5 m 에 주차되는데, 로봇 1·3·4·5·6·8 은 그 위치가 다른 로봇 베이스(MiR250)에서 0.43~0.46 m 다 | 관측·보상에서는 빠짐. MiR250 과 물리 접촉 여부는 미확인 (GUI 로 확인 필요) |
| `retract` 모드 보상 | 부모 `_get_rewards` 의 retract 거리 보상은 아직 `BED_FRONT_X` 기준 | v4 러너는 retract 학습을 제공하지 않으므로 현재 영향 없음 |
| `Physics scenes stepping is not the same` 로그 | 모든 v4 로그에 나옴 | v3 학습 로그에도 똑같이 있어 v4 에서 생긴 문제는 아님 |
| `train_oc.py` (기존) VG 미적용 | `env.get_rule_options()` 를 찾지만 `HarvestEnv` 에 없어 규칙 가이드가 한 번도 적용되지 않았다 | `train_oc_v4.py` 는 `extras["rule_option"]` 을 써서 적용됨 (`--no_vg` 로 예전 동작) |
| 시뮬레이션 NaN | rule 평가(12:13)에서 실패 에피소드 하나의 카메라 높이가 NaN 이었다 (이전 집계 코드는 그 NaN 때문에 `fail_mean: NaN` 을 냈고, 12:18 에 NaN 을 빼고 `nonfinite_cam_episodes` 로 세도록 고침) | 원인 미확인. 재평가 결과의 `nonfinite_cam_episodes` 로 빈도 확인 |
| 이전 rule 평가 재현 불가 | 12:01·12:03 rule 평가 JSON 에는 사용 가중치가 없다 | 12:08 이후 평가부터 `sources` 로 기록됨 |
| 스모크 잔여 파일 | `checkpoints/pc2_v4_*_seed99_resume.pt`, `logs/eval_v4/oc_pc2_v4_oc_seed99_*.json` | 지워도 됨 |
