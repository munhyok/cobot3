# 딸기 수확 HRL v4 — RL 설계 · 작업 내역 · 트러블슈팅 종합 정리

> **작성 기준일**: 2026-12-17  
> **최종 선정 모델**: `pc2_v4_oc_seed7.pt` → ROS 배포용 `pc2_v4_oc_seed7.npz`  
> **확정 환경 버전**: `envs/harvest_v4_env.py` (`md5: fb3753e3f2c4b0c15af836be04200a0a`, `pytest tests/test_v4_*.py` 37 passed)

---

## 1. 최종 결과 요약

| 항목 | 최종 수치 (`eval_v4.py`, `--episodes 200`, `--seed 777`) |
|---|---|
| **최종 모델** | `pc2_v4_oc_seed7.pt` (PC1 `pc1_v4_oc_seed8.pt`도 **동일 수치 재현**) |
| **전체 수확률** | **76.0%** (`152 / 200`) |
| **등급별 수확률** | **등급 0**: `88.9%` (`40/45`) · **등급 1**: `82.4%` (`42/51`) · **등급 2**: `69.1%` (`38/55`) · **등급 3**: `65.3%` (`32/49`) |
| **회수(`retract`) 성공률** | **98.7%** (`152 / 154`, `retract cam_below = 0건`, 평균 후퇴 `tcp_dx_m = -0.151 m`) |
| **실패 내역 (48건)** | `unripe_cut` 21건 (`g1:5, g2:7, g3:9`) · `cam_below` 20건 (`10.0%`, `approach 18, cut 2`) · `timeout` 7건 (`3.5%`, `approach 5, retract 2`) |
| **ROS 배포 파일** | `ros_ws/src/RL/RL_integration/pc2_v4_oc_seed7.npz` (`2.3 MB`, `numpy`만 필요) |

> **발표 시 해석 포인트**: 최종 OC 정책은 `approach` 100% 선택(`opt_frac=[0.0, 0.0, 1.0]`)으로 수렴했다. 이는 "가림 처리를 학습했다"기보다 **"Option-Critic이 현재 물리·보상 조건에서 모든 옵션을 비교한 결과 `approach_seed1`이 가장 높은 기대 보상을 낸다고 학습했다"**는 결과다.

---

## 2. RL 환경 및 시스템 설계 (`HarvestV4Env`)

### 2.1 시뮬레이션 씬 구성 (`final_test_v3.usd`, 9대 온실 병렬)
- **정적 딸기 + 동적 물리 체인 하이브리드**:
  - 온실 내 기존 정적 딸기(총 845개 중 도달 가능 숙과 37개 추출 → `v4_data/target_table.json`)는 충돌체(CollisionAPI)가 `0`개임을 검증함.
  - 리셋 시 선택된 목표 딸기와 겹치는 정적 딸기 메시만 `MakeInvisible()`로 숨기고, 그 자리에 **물리 체인 5개(`TargetChain` 1개 + `Obstacle_0..3` 4개, `berry_chain_*.usd`, 스프링·댐핑·충돌체 보유)**만 배치해 물리 계산 속도와 안정성을 확보함.
- **가림 등급 (`grade 0~3`) 정의**:
  - 사전 접근점(`pre`, 목표 앞 `10 cm`) → 목표 딸기(`grasp`) 직선 통로(반지름 `2.5 cm`, 지름 `5.0 cm`)에 미숙 딸기(반지름 `1.5 cm`)가 차지하는 점유율(`occupancy`)로 분류:
    - **등급 0** (`0%`): 통로 밖 (`d0 ≥ 4.0 cm`)
    - **등급 1** (`0~30%`): 통로 가장자리 걸침 (`d0 ≈ 2.5~4.0 cm`)
    - **등급 2** (`30~60%`): 통로 절반 가까이 가로막음 (`d0 ≈ 1.0~2.5 cm`)
    - **등급 3** (`>60%`, 최대 `80%`): 통로 정면 한가운데를 막음 (`d0 ≈ 0~1.0 cm`)

### 2.2 관측 · 행동 · 계층 제어 구조
- **관측 (`40차원`, 로봇 베이스 로컬 프레임 `[m]`)**:
  - `0:12`: `joint_1..6` 위치(6) + 속도(6)
  - `12:18`: TCP 위치(`link_6 + 툴 +Z × 0.244 m`), `(sin, cos) yaw`, 그리퍼 각도
  - `18:21`: `target - TCP`
  - `21:37`: 미숙 딸기 4슬롯 × `(목표 기준 x, y, z, valid)`
  - `37:40`: `snap_age [s]`, `(cam_z - tcp_z) - 0.02`, `holding (0/1)`
- **행동 (`5차원`, `30 Hz` = `1/30 s`)**:
  - `[dx, dy, dz, dyaw, trigger]` (`clip [-1, 1]`, `pos_scale = 0.01 m`, `yaw_scale = 0.05 rad`) → DLS IK로 `joint_1..6` 제어.
- **Option-Critic (HRL) 구조**:
  - 상위 정책 `pi_omega`가 옵션(`0: observe`, `1: push`, `2: approach`) 중 하나를 선택하고, `hold_options=True`(`beta_head` bias `-20.0` 고정)로 결정 시점까지 유지.
  - 목표 도달 시 `CutScript`로 니퍼 절단 → `straight_retract_macro`로 수평 자세 수축 후퇴(`-0.15 m` 안전구역 이탈 시 수확 성공).
- **주요 보상·벌점 설정**:
  - 성공 `+5.0`, 실패/타임아웃 `-1.0`, `cam_below` 벌점 `-5.0`, 비종료 스텝 비용 `oc_step_cost = -0.02`, 미숙 동반 절단 `unripe_cut_penalty = -5.0` (통로 점유율 `≥ 0.05`에서 절단 시작 시 즉시 종료).

---

## 3. 오늘 진행한 작업 타임라인 및 트러블슈팅

| 단계 | 발견된 문제 (증상) | 근본 원인 | 해결 조치 | 결과 변화 |
|---|---|---|---|---|
| **1. 기준선 점검** | `pc2_v3_isaac_seed3.pt` 수확률 `0.0%` (`cam_below 85%`) | `v3` 환경이 Z 하한(`tgt_z + 1 cm`)을 강제해 정책이 아래로만 누르는 행동을 학습함 | 부모 `HarvestEnv` 규칙과 동일한 `pc1_approach_seed0.pt`로 초기 가중치 교체 | 기준선 `11.0%` 확보 |
| **2. `observe_macro` 수정** | `rule` 평가 시 `observe`가 스텝 50%를 쓰고 `observe_timeout=25` 발생 | `out_of_fov = 6,198 / 6,201`: `observe_macro`가 카메라를 목표 방향으로 돌리지 않았음 | `cam → tgt` 방향 `yaw` 조준 + 수평 자세 + Z 높이 정렬 + 정렬 후 촬영(`snap_a`) | **`out_of_fov = 0`**, `valid = 31` 달성 |
| **3. `retract` 손목 꺾임 해결** (`Phase A-2`) | 후퇴 중 `cam_below` 다수 발생 및 `-X` 후퇴 정지 (`tcp_x ≈ 0.61~0.65 m`) | `HarvestEnv._apply_action`이 매 물리 서브스텝(`decimation=4`)마다 **고정 루트(`fix_root_link=True`, 무한 질량)** `TargetChain`을 닫힌 니퍼 안에 텔레포트해 물리적으로 걸림 | `_attach_fruit`에서 `TargetChain`을 **로봇 위 공중(`+3.0 m`)**에 주차(옆 로봇 MiR250 간섭 회피)하고 `_state()`에서 `held=True` 시 `tgt=grip` 논리 추적 | `retract cam_below` **0~1건**으로 소멸 (`single 48.0%`) |
| **4. `retract` 정지(timeout) 해결** (`Phase A-3`) | `retract timeout`이 27~34건(13.5~17%) 발생 | 30초 진단 결과 8건 중 6건이 **`joint_3`(팔꿈치) `150.0°` 하드 리미트**에 걸려 더 이상 뒤로 접히지 못함 | 후퇴 중 `_retract_anchor.z`를 스텝당 `+0.006 m`씩 **`0.42 m` 상한까지 상승**시켜 팔꿈치 한계 회피 | `retract` 성공률 **98.5%**, `retract timeout` `27→2건`, `single 66.0%` |
| **5. OC 시드 쏠림(붕괴) 해결** | `seed 2, 4, 5, 6`이 전부 `push` 시간끌기(0%) 또는 `approach` 극단으로 쏠림 | ① `step_cost = -0.005`일 때 300스텝 버티기(`-0.58`)가 `approach`(`-0.47 ~ -0.90`)와 비슷함<br>② 초기 `beta = 0.5`가 2스텝마다 옵션을 강제 종료해 20스텝 `push` 완료 확률이 `0.5^20` 수준 | `oc_step_cost = 0.02` (버티기 가치 `-1.95`로 하락) + `hold_options=True` (`beta_head` bias `-20.0` 고정) + `--skip_observe_vg` | `seed 7`, `seed 8` 모두 붕괴 없이 안정 수렴 |
| **6. `approach` 확장 & Phase C 검증** | `push` 종료 시 `dist_to_pre` 평균 `14.8 cm` (`p90 24.1 cm`)에서 `approach`가 `timeout` 폭증 (`37건`) | 기존 `approach_seed0`이 `±2 cm` 정면 출발만 학습함 | `approach_seed1`을 **`--start_spread 0.15`**(`±15 cm`)로 재학습 (`pc1_v4_approach_seed1.pt`) | `single` 수확률 **`66.0% → 76.0%`** (g0 `88.9%`, g1 `82.4%`, g2+3 `67.3%`) |
| **7. Phase D 최종 OC & `.npz` 배포** | — | `rule --skip_observe`는 `push cam_below(6)` + `approach timeout(20)` + 스프링 복원 때문에 `64.5%`에 머묾 | `push_seed1 + approach_seed1` 조합으로 OC 학습 (`seed 7`, `seed 8`) → `.npz` 내보내기 | `seed 7`, `seed 8` 모두 **`76.0%`** 달성, `.npz` 단독 추론 검증 완료 |

---

## 4. ROS 연동 폴더 및 파일 구성 (`ros_ws/src/RL/RL_integration/`)

ROS2 워크스페이스에서 Isaac Sim · PyTorch 없이 **`numpy`만으로 추론 실행**할 수 있도록 최소 파일만 분리 구성했다.

```text
ros_ws/src/RL/RL_integration/
├── pc2_v4_oc_seed7.npz      # 최종 OC 정책 가중치 (2.3 MB, kind=oc, obs=40, act=5)
├── npz_policy.py            # numpy 기반 추론 로더 (NpzPolicy)
├── V4_NPZ_FORMAT.md         # 40차원 관측/5차원 행동/매크로 규격서
├── README_V4.md             # v4 전체 가이드 및 학습/평가 이력
└── RL_V4_WORK_SUMMARY.md    # 본 정리 문서
```

### ROS 노드 적용 핵심 요약 (`30 Hz` 제어)
1. `NpzPolicy(".../pc2_v4_oc_seed7.npz")` 로드 (`python3` + `numpy` 단독 실행 검증 완료).
2. 매 제어 주기(`1/30 s`)마다 40차원 로컬 프레임 관측 벡터 `obs` 생성 → `opt = policy.choose_option(obs)` → `act = np.clip(policy.action(obs, opt), -1, 1)`.
3. `[dx, dy, dz] × 0.01 m`, `dyaw × 0.05 rad`를 현재 TCP에 더해 IK 실행.
4. 목표 근접 시 그리퍼 닫기(절단) 후 **수평 자세 유지 + `-X` 후퇴(Z는 `0.42 m` 상한까지 상승)** 시퀀스 실행.

---

## 5. 향후 추가 개선 여지 (80%+ 달성 시 참고)
- 현재 실패 48건의 핵심은 **`unripe_cut`(21건)**과 **`approach cam_below`(18건)**이다.
- 추후 시간을 들여 80% 이상을 노린다면:
  1. `mode="approach"` 학습에도 `unripe_cut` 벌점을 반영하고 `start_spread`를 `0.05~0.08 m`로 조절해 미세조정.
  2. `push` 종료 시 스프링 복원 전에 `pre` 정면으로 복귀한 뒤 끝나도록 `push` 보상/종료 조건을 재설계.
