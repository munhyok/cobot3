# 딸기 수확 HRL (Option-Critic · Isaac Lab · 2PC) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `ros_ws/src/RL/` 에 플로우차트(`docs/flowchart/RL/strawberry_hrl_flowchart.md`)대로 동작하는 딸기 수확 HRL 학습·평가 프레임워크를 만든다. 어느 옵션이든 어느 PC 에서나 `--option` 인자로 학습할 수 있게 한다.

**Architecture:** 순수 torch/numpy 코어(설정·기하·보상·VG·PPOC·체크포인트 이름)는 Isaac Lab 없이 테스트한다(Part A). Isaac Lab 쪽(씬·환경·학습/평가 스크립트)은 코어를 import 해서 쓰며, Isaac Lab 설치 후 사용자가 스모크 명령으로 확인한다(Part B). 옵션 사전학습은 RSL-RL PPO, 상위 학습은 직접 구현한 PPOC 러너로 한다.

**Tech Stack:** Isaac Sim 5.1.0, Isaac Lab 2.3 계열, RSL-RL, torch 2.15 (Isaac Sim 내장), numpy, PyYAML, pytest

**Spec:** `docs/superpowers/specs/2026-12-15-strawberry-hrl-option-critic-design.md` (플로우차트: `docs/flowchart/RL/strawberry_hrl_flowchart.md`)

## Global Constraints

- 모든 코드는 `ros_ws/src/RL/` 아래. `RL/COLCON_IGNORE` 유지, `package.xml`·`setup.py` 만들지 않는다.
- 원본 패키지(`strawberry_harvest`, `scan_grasp`, `strawberry_msgs`, `strawberry_zone_harvest_v2` 등)는 수정하지 않는다. 필요한 코드는 `RL/deps/` 복사본을 쓴다.
- 학습 셸에서는 ROS 를 source 하지 않는다. `deps/` 와 `RL/` 을 `sys.path` 앞에 둔다.
- git commit·push 하지 않는다 (cobot3 규칙). 각 Task 끝은 "변경 파일 목록 확인" 으로 대신한다.
- 학습·설치·긴 명령은 사용자가 실행하고 출력은 `logs/` 에 `tee` 한다. 구현자는 짧은 테스트만 직접 실행한다.
- 수치(제안값): `d_min 0.45 m`, `d_max 1.0 m`, `min_camera_above 0.02 m`, 촬영 EE 속도 한계 `0.02 m/s`, ROI 반경 `0.05 m`, 접근 성공 `≤ 0.01 m` · 자세 `±10°`, 사전 접근 `0.10 m`, 니퍼 접근 개방 `0.90 rad`, 예비 파지 `1.06 rad`(0.2 s), 절단 `1.165 rad`, 절단 판정 `finger_joint ≥ 1.130 rad`, 가림 등급 경계 `0 % / 30 % / 60 %`, 통로 반지름 = 니퍼 반폭 + `0.01 m`.
- 상위 선택지는 `observe`(O0)·`push`(O1)·`approach`(O2). `retract`(O3)는 절단 성공 시 자동. 순수 OC 비교 모드의 옵션 수는 `2` 또는 `4`.
- 평가 시드 `1000~1099`, 평가 맵 `world/integration/final_test_c40.usd ~ final_test_c90.usd` (6개).
- 체크포인트·실행 이름은 `pc{1|2}_{option}_seed{n}` 형식, 기존 이름 덮어쓰기 금지.

## Review Focus

1. 두 PC 가 같은 옵션·같은 시드로 학습해 공유 폴더에 같은 이름을 쓰는 경우 → 덮어쓰지 않고 오류 (Task 2 테스트 `test_export_refuses_overwrite`).
2. 목표 주변에 장애물이 하나도 없는 장면 → 가림 등급 `none`, 규칙은 `approach` (Task 3 `test_grade_none_when_no_obstacles`, Task 5 `test_rule_no_occlusion_goes_approach`).
3. 기구학적으로 닿지 않는 목표 → 밀어내기가 아니라 `SKIP` (Task 5 `test_rule_kinematic_fail_skips`).
4. 카메라–목표 거리가 정확히 `d_min` / `d_max` 경계 → 경계값은 허용 (Task 3 `test_observe_distance_boundaries_inclusive`).
5. named 모드 상위 학습에서 옵션 체크포인트 일부가 없음 → 어떤 옵션이 없는지 이름을 담은 오류 (Task 6 `test_named_mode_missing_option_ckpt_raises`).

---

## File Structure

```
ros_ws/src/RL/
├── COLCON_IGNORE, deps/                 (기존)
├── conftest.py                          # sys.path 에 RL/, RL/deps 추가
├── configs/hrl.yaml                     # Global Constraints 수치 단일 출처
├── hrl_harvest/
│   ├── __init__.py
│   ├── config.py        # Option enum, HrlConfig 로딩
│   ├── naming.py        # 실행 이름·체크포인트 경로·덮어쓰기 방지
│   ├── geometry.py      # 가림 등급, 카메라-위, O0 금지 조건 (torch 배치)
│   ├── rewards.py       # 옵션별·상위 보상 (torch 배치)
│   ├── vg.py            # VG 스케줄(VGPA 식 3) + 규칙 옵션 판정
│   ├── ppoc.py          # Option-Critic 네트워크 + PPOC 손실
│   └── berry_stats.py   # 품종 실측 분포 → 랜덤화 범위
├── tests/test_*.py
├── envs/                # Part B (Isaac Lab)
│   ├── __init__.py      # gym 등록
│   ├── scene_cfg.py
│   ├── berry_chain.py   # 합성 탄성 체인 USD 생성 (pxr)
│   ├── harvest_env.py   # DirectRLEnv, mode = observe|push|approach|retract|oc
│   └── baseline_v2.py   # v2 규칙 방식 재현 정책
├── scripts/
│   ├── train_option.py  # RSL-RL PPO, --option --pc --seed
│   ├── train_oc.py      # PPOC 상위 학습, --mode named|pure
│   ├── evaluate.py      # 시드 1000~1099 × 맵 6개, v2 비교
│   └── extract_layouts.py  # final_test_c*.usd → 딸기 배치 json (pxr)
└── README.md            # 설치·실행 명령 (사용자 실행용)
```

---

# Part A — Isaac Lab 없이 테스트하는 코어

테스트 실행 명령(모든 Task 공통): `cd ~/Desktop/cobot3/ros_ws/src/RL && ~/isaacsim/python.sh -m pytest tests -q`

### Task 1: 설정·옵션 정의

**Files:**
- Create: `ros_ws/src/RL/conftest.py`, `configs/hrl.yaml`, `hrl_harvest/__init__.py`, `hrl_harvest/config.py`
- Test: `tests/test_config.py`

**Interfaces:**
- Produces:
  - `class Option(str, Enum)`: `OBSERVE="observe"`, `PUSH="push"`, `APPROACH="approach"`, `RETRACT="retract"`; `SELECTABLE = (OBSERVE, PUSH, APPROACH)`
  - `@dataclass(frozen=True) HrlConfig` 필드: `d_min, d_max, min_camera_above, capture_max_speed, roi_radius, approach_tol, approach_yaw_tol_deg, pre_approach_dist, nipper_open_rad, pregrasp_rad, pregrasp_hold_s, cut_rad, cut_threshold_rad, grade_bounds (0.0, 0.30, 0.60), corridor_margin, nipper_half_width, obs_obstacles_k (4), action_dim (5), obs_dim (40)`
  - `load_config(path: str | None = None) -> HrlConfig` (기본 `configs/hrl.yaml`)

- [ ] **Step 0 (사용자 실행, 1회):** Isaac Sim 파이썬에 pytest 설치. `~/isaacsim/python.sh -m pip install pytest 2>&1 | tee ~/Desktop/cobot3/logs/rl_pip_pytest.log`
- [ ] **Step 1: 실패 테스트 작성** — `test_defaults_match_spec`: `load_config()` 의 `d_min == 0.45`, `d_max == 1.0`, `min_camera_above == 0.02`, `cut_threshold_rad == 1.130`, `grade_bounds == (0.0, 0.30, 0.60)`; `test_selectable_excludes_retract`: `Option.RETRACT not in SELECTABLE` 이고 `len(SELECTABLE) == 3`; `test_option_from_string`: `Option("push") is Option.PUSH`, `Option("bogus")` 는 `ValueError`.
- [ ] **Step 2:** 테스트 실행 → FAIL (모듈 없음)
- [ ] **Step 3:** `conftest.py` 는 `RL/` 과 `RL/deps` 를 `sys.path` 맨 앞에 넣는다. `hrl.yaml` 에 Global Constraints 수치를 그대로 적고 `nipper_half_width` 는 `0.015 (제안값, 그리퍼 USD 실측 필요)` 주석과 함께 둔다. `load_config` 는 `yaml.safe_load` → `HrlConfig(**d)` (튜플 필드 변환).
- [ ] **Step 4:** 테스트 실행 → PASS
- [ ] **Step 5:** 변경 파일 목록 확인 (`git status --short ros_ws/src/RL`), 커밋하지 않음

### Task 2: 실행 이름·체크포인트 (어느 PC 든 어느 옵션이든)

**Files:**
- Create: `hrl_harvest/naming.py`
- Test: `tests/test_naming.py`

**Interfaces:**
- Consumes: `Option` (Task 1)
- Produces:
  - `run_name(pc: int, option: Option | str, seed: int) -> str` → `"pc1_approach_seed0"`; `pc` 는 1 또는 2 만, 아니면 `ValueError`. `option` 에 `"oc_named"`, `"oc_pure2"`, `"oc_pure4"` 도 허용.
  - `export_checkpoint(src: Path, shared_dir: Path, name: str) -> Path` → `shared_dir/f"{name}.pt"` 로 복사, 이미 있으면 `FileExistsError`.
  - `find_option_checkpoints(shared_dir: Path, options: Iterable[Option]) -> dict[Option, Path]` → 옵션마다 `*_{option}_seed*.pt` 중 수정 시각이 최신인 파일, 없는 옵션은 dict 에서 빠짐.

- [ ] **Step 1: 실패 테스트 작성** — `test_run_name_format` (`run_name(2, "observe", 3) == "pc2_observe_seed3"`), `test_any_pc_any_option` (pc 1·2 × 4개 옵션 모두 성공), `test_invalid_pc_raises` (`pc=3`), `test_export_refuses_overwrite` (같은 이름 두 번째 export 에 `FileExistsError`, 원본 내용 유지), `test_find_latest_per_option` (`tmp_path` 에 `pc1_push_seed0.pt`, `pc2_push_seed1.pt`(더 최신 mtime) → `push` 는 후자, 없는 `observe` 는 키 없음).
- [ ] **Step 2:** FAIL 확인
- [ ] **Step 3:** 구현
- [ ] **Step 4:** PASS 확인
- [ ] **Step 5:** 변경 파일 목록 확인, 커밋하지 않음

### Task 3: 기하 — 가림 등급, 카메라-위, O0 금지 조건

**Files:**
- Create: `hrl_harvest/geometry.py`
- Test: `tests/test_geometry.py`

**Interfaces:**
- Consumes: `HrlConfig`
- Produces (모두 배치 torch, 첫 차원 = 환경 수 N):
  - `corridor_occupancy(start: T[N,3], goal: T[N,3], obstacles: T[N,K,3], obstacle_radius: T[N,K], valid: T[N,K] bool, corridor_radius: float) -> T[N]` — 통로(선분 start→goal, 반지름 r) 단면 중 장애물 구가 덮는 비율 0~1. 근사: 장애물마다 선분까지 거리 d 와 반지름 ρ 로 겹침 폭 `clamp((r + ρ − d) / (2r), 0, 1)` 를 구하고 장애물들 합을 1 로 자른다. 선분 양 끝 밖으로 투영되는 장애물은 제외.
  - `occlusion_grade(occupancy: T[N], bounds=(0.0,0.30,0.60)) -> T[N] long` — 0 none(`== 0`), 1 light(`< 0.30`), 2 medium(`≤ 0.60`), 3 heavy(`> 0.60`).
  - `camera_above_gripper(cam_pos: T[N,3], grip_pos: T[N,3]) -> T[N]` — `cam_z − grip_z`.
  - `observe_violations(cam_pos, cam_forward: T[N,3] (단위벡터), target: T[N,3], ee_speed: T[N], cam_above: T[N], los_blocked: T[N] bool, kin_invalid: T[N] bool, half_fov_rad: float, cfg) -> T[N] int` — 비트마스크: `1` 가까움(`dist < d_min`), `2` 멂(`dist > d_max`), `4` FOV 밖, `8` 시선 막힘, `16` 카메라 아래(`cam_above < min_camera_above`), `32` 기구학 불가, `64` 속도 초과(`ee_speed > capture_max_speed`). 0 이면 촬영 유효.

- [ ] **Step 1: 실패 테스트 작성**
  - `test_grade_none_when_no_obstacles`: `valid` 가 모두 False → occupancy 0, grade 0
  - `test_obstacle_on_axis_full_block`: 장애물 반지름 ≥ 통로 반지름, 축 위 → occupancy 1.0, grade 3
  - `test_obstacle_behind_goal_ignored`: goal 너머 투영 장애물 → 0
  - `test_grade_boundaries`: occupancy `[0, 0.1, 0.30, 0.60, 0.61]` → `[0, 1, 2, 2, 3]`
  - `test_observe_distance_boundaries_inclusive`: 거리 정확히 0.45, 1.0 → 비트 0; 0.449 → 비트 1; 1.001 → 비트 2
  - `test_observe_each_violation_bit`: 조건 하나씩만 깨뜨린 입력 7개 → 각각 해당 비트만 켜짐
  - `test_batch_shapes`: N=5, K=4 입력에서 출력 shape `(5,)`
- [ ] **Step 2:** FAIL 확인
- [ ] **Step 3:** 구현 (거리는 `torch.linalg.norm`, FOV 는 `acos(dot(forward, dir)) > half_fov_rad`)
- [ ] **Step 4:** PASS 확인
- [ ] **Step 5:** 변경 파일 목록 확인, 커밋하지 않음

### Task 4: 보상

**Files:**
- Create: `hrl_harvest/rewards.py`
- Test: `tests/test_rewards.py`

**Interfaces:**
- Consumes: `HrlConfig`, `observe_violations` 비트마스크 (Task 3)
- Produces (배치 torch, 반환 `T[N]`):
  - `reward_approach(grip_pos, target, yaw_err_rad, neighbor_contact: T[N] bool, cfg, w_contact=0.5) -> T` — `0.7*r_dist + 0.3*r_pose − w_contact*contact`, `r_dist = 0 if dist ≤ approach_tol else −1`, `r_pose = 0 if |yaw_err| ≤ 10° else −1`
  - `reward_push(obstacle_target_dist: T[N], yaw_err_rad, target_contact: T[N] bool, cfg, w_contact=0.5) -> T` — `r_p = 0 if 0.04 ≤ d ≤ 0.045 else −1` (VGPA 식 8) → `0.7*r_p + 0.3*r_pose − w_contact*target_contact`
  - `reward_retract(in_safe_zone: T[N] bool, dropped: T[N] bool, stem_contact: T[N] bool, w_drop=1.0, w_contact=0.5) -> T`
  - `reward_observe(captured: T[N] bool, violations: T[N] int, step_cost: float, obstacle_err: T[N]) -> T` — 촬영 안 한 스텝 `−step_cost`; 촬영 시 `violations == 0` 이면 `0 − obstacle_err` 아니면 `−1`
  - `camera_below_penalty(cam_above: T[N], cfg, penalty=5.0) -> tuple[T, T]` — (벌점, 종료 bool)
  - `reward_high(success: T[N] bool) -> T` — 성공 0 / 실패 −1 (VGPA 식 7)
  - 상위 옵션 호출 벌점 상수: `OPTION_CALL_COST = {"observe": 0.05, "push": 0.05, "approach": 0.0}` (제안값)

- [ ] **Step 1: 실패 테스트 작성** — `test_approach_success_zero` (dist 0.01, yaw 0 → 0.0), `test_approach_far_is_minus_07`, `test_push_window` (0.04·0.045 → 0 쪽, 0.039·0.046 → −0.7 쪽), `test_observe_valid_capture_zero`, `test_observe_violation_capture_minus_one`, `test_observe_step_cost`, `test_camera_below_terminates` (cam_above 0.019 → 종료 True, 0.02 → False), `test_push_more_costly_than_approach` (`OPTION_CALL_COST["push"] > OPTION_CALL_COST["approach"]`)
- [ ] **Step 2:** FAIL 확인
- [ ] **Step 3:** 구현
- [ ] **Step 4:** PASS 확인
- [ ] **Step 5:** 변경 파일 목록 확인, 커밋하지 않음

### Task 5: VG 스케줄과 규칙 옵션 판정

**Files:**
- Create: `hrl_harvest/vg.py`
- Test: `tests/test_vg.py`

**Interfaces:**
- Consumes: `Option`
- Produces:
  - `vg_episode_count(epoch: int, sr_ema: float, m2: int, a_max=0.9, a_min=0.1, k=0.1, tau0=50, lam=2.0) -> int` — VGPA 식 (3): `floor((a_max − (a_max − a_min) / (1 + exp(−k (epoch − tau0)))) * exp(−lam * sr_ema) * m2)`
  - `class SuccessEma(alpha=0.1)`: `update(rate: float) -> float`
  - `SKIP = "skip"`; `rule_option(kin_ok: T[N] bool, grade: T[N] long, obs_stale: T[N] bool) -> list[Option | str]` — 순서: `kin_ok` False → `SKIP`; `obs_stale` → `OBSERVE`; `grade ≥ 2`(중·강) → `PUSH`; 그 외 → `APPROACH`
  - 수치는 모두 제안값, `hrl.yaml` 의 `vg:` 절에서 덮어쓸 수 있게 `HrlConfig` 에 `vg_*` 필드 추가

- [ ] **Step 1: 실패 테스트 작성** — `test_vg_decreases_with_epoch`, `test_vg_decreases_with_success`, `test_vg_bounds` (값이 `[0, m2]` 범위), `test_rule_kinematic_fail_skips` (kin_ok False, grade 3 → SKIP), `test_rule_stale_goes_observe`, `test_rule_heavy_goes_push`, `test_rule_no_occlusion_goes_approach` (grade 0 → APPROACH), `test_rule_light_goes_approach` (grade 1 → APPROACH)
- [ ] **Step 2:** FAIL 확인
- [ ] **Step 3:** 구현
- [ ] **Step 4:** PASS 확인
- [ ] **Step 5:** 변경 파일 목록 확인, 커밋하지 않음

### Task 6: PPOC (Option-Critic) 네트워크와 손실

**Files:**
- Create: `hrl_harvest/ppoc.py`
- Test: `tests/test_ppoc.py`

**Interfaces:**
- Consumes: `Option`, `SELECTABLE`, `find_option_checkpoints` (Task 2)
- Produces:
  - `class OptionCritic(nn.Module)`: `__init__(obs_dim: int, act_dim: int, num_options: int, hidden=(256,256), option_actors: list[nn.Module] | None = None, freeze_options: bool = True)`
    - 헤드: `pi_omega(obs) -> logits [N, num_options]`, `beta(obs) -> prob [N, num_options]` (sigmoid), `q_omega(obs) -> [N, num_options]`, `act(obs, option: T[N] long) -> (mean [N,act_dim], log_std [act_dim])`
    - `option_actors` 를 주면 그 모듈들을 옵션 정책으로 쓰고 `freeze_options=True` 면 `requires_grad=False`; 안 주면(순수 모드) 옵션 정책을 내부에서 만든다.
  - `step(obs, prev_option: T[N] long, is_first: T[N] bool, forced_option: T[N] long | None) -> dict` — 키 `option, terminated, action, logp_action, logp_option, value`. `forced_option` 이 −1 이 아닌 환경은 VG 규칙 옵션을 쓴다.
  - `ppoc_loss(batch: dict, clip=0.2, xi=0.01, ent_omega=0.01, ent_action=0.0) -> dict[str, T]` — 키 `total, pi_omega, beta, critic, action`.
  - `load_named_option_actors(shared_dir: Path, obs_dim, act_dim) -> list[nn.Module]` — `SELECTABLE` 순서로 RSL-RL 체크포인트의 actor 가중치를 읽는다. 빠진 옵션이 있으면 `FileNotFoundError(f"missing option checkpoints: {names}")`.
- 손실 정의 (서명만으로 정해지지 않으므로 명시):
  - critic: `(q_omega(s)[o] − G)^2`, G = GAE(λ=0.95, γ=0.99) 리턴
  - pi_omega: 옵션을 새로 고른 스텝에서만, 어드밴티지 `A_Ω = Q(s,o) − V(s)`, `V(s) = Σ softmax(pi_omega) · Q` 로 PPO clip
  - beta: `β(s', o) · (Q(s', o) − V(s') + xi)` 최소화 (xi = 숙고 비용)
  - action: 옵션 정책이 학습 대상일 때만 PPO clip, 어드밴티지 `G − Q(s,o)`

- [ ] **Step 1: 실패 테스트 작성**
  - `test_shapes`: N=8, obs 40, act 5, K=3 → 각 헤드 shape
  - `test_frozen_options_get_no_grad`: `option_actors` 주고 `freeze_options=True` → `ppoc_loss(...)["total"].backward()` 후 옵션 actor 파라미터 grad 가 None, `pi_omega`·`beta` 파라미터 grad 는 None 아님
  - `test_pure_mode_trains_options`: `option_actors=None`, K=2·4 모두 옵션 actor grad 존재
  - `test_forced_option_respected`: `forced_option=[1, −1, …]` → 0번 환경 option == 1
  - `test_keep_option_until_termination`: beta 를 0 으로 고정(편향 −1e4) → 이전 옵션 유지
  - `test_named_mode_missing_option_ckpt_raises`: 빈 폴더 → `FileNotFoundError`, 메시지에 `observe`, `push`, `approach` 포함
- [ ] **Step 2:** FAIL 확인
- [ ] **Step 3:** 구현
- [ ] **Step 4:** PASS 확인
- [ ] **Step 5:** 변경 파일 목록 확인, 커밋하지 않음

### Task 7: 품종 실측 분포 → 랜덤화 범위

**Files:**
- Create: `hrl_harvest/berry_stats.py`, `envs/berry_chain.py` 의 측정 함수는 Task 8 에서
- Test: `tests/test_berry_stats.py`

**Interfaces:**
- Produces:
  - `fruit_stats(berries_json: Path) -> dict` — `world/strawberries_final_c/berries.json` 의 `berries[*].length`, `mean_radius` 에서 `{"length": (p5, p95), "radius": (p5, p95)}` (m)
  - `write_stats(stats: dict, out: Path)` → `configs/berry_stats.yaml`
  - 줄기 길이·기울기·강성은 USD 를 읽어야 하므로 Task 8 의 `envs/berry_chain.py::measure_stem_stats` (pxr) 가 같은 yaml 에 추가한다.

- [ ] **Step 1: 실패 테스트 작성** — `test_fruit_stats_from_real_file`: 실제 `berries.json`(105개)에서 `length` 범위가 `0.02 < p5 < p95 < 0.07`, `radius` 범위 `0.008 < p5 < p95 < 0.03`; `test_write_roundtrip` (tmp_path)
- [ ] **Step 2:** FAIL 확인
- [ ] **Step 3:** 구현 (`numpy.percentile`)
- [ ] **Step 4:** PASS 확인, 그리고 `configs/berry_stats.yaml` 생성
- [ ] **Step 5:** 변경 파일 목록 확인, 커밋하지 않음

---

# Part B — Isaac Lab (설치 후 사용자 확인)

Part B 의 스모크 확인은 Isaac Lab 이 있어야 하므로 **사용자가 실행**하고 로그를 `logs/` 에 남긴다. 구현자는 Part A 테스트가 계속 통과하는지와 `python -m py_compile` 만 직접 확인한다.

### Task 8: 설치 안내 + 씬 (로봇 고정 베이스, 합성 탄성 체인)

**Files:**
- Create: `ros_ws/src/RL/README.md`, `envs/__init__.py`, `envs/scene_cfg.py`, `envs/berry_chain.py`

**Interfaces:**
- Consumes: `HrlConfig`, `configs/berry_stats.yaml`
- Produces:
  - `README.md`: 두 PC 공통 설치 순서 (Isaac Sim 5.1.0 에 맞는 Isaac Lab 2.3 계열 clone → `./isaaclab.sh --install rsl_rl` → `pytest` 설치), 실행 명령 예시 (Task 9~11), "학습 셸에서 ROS source 금지", 공유 폴더 경로 `RL_SHARED_DIR` 환경변수.
  - `build_berry_chain_usd(out_dir: Path, n_variants: int, stats: dict, seed: int) -> list[Path]` — 줄기 = 캡슐 링크 4개 + revolute 스프링 조인트(강성·감쇠 랜덤), 끝에 타원체 과실(고정 조인트). 결과는 `RL/assets/berry_chain_{i:03d}.usd` (생성물, 월드 폴더 아님).
  - `measure_stem_stats(stage_path: Path) -> dict` — `final_test.usd` 의 `Truss_*/Fruit_*/Stalk` 에서 줄기 길이·기울기 p5/p95 → `berry_stats.yaml` 에 `stem_length`, `stem_tilt_deg` 추가.
  - `HarvestSceneCfg(InteractiveSceneCfg)`: 로봇 `isaac_ws/isaacpjt/M0609/robot/m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd` 고정 베이스(`ARM_JOINTS = joint_1..6`, `finger_joint`), 목표 체인 1개 + 장애물 체인 `obs_obstacles_k`(4)개, 베드 판(박스) 1개. MiR250·아웃리거 없음.

- [ ] **Step 1 (사용자 실행):** README 의 설치 명령을 PC1·PC2 에서 실행, 로그 `logs/rl_isaaclab_install_pc{1,2}.log`
- [ ] **Step 2 (사용자 실행):** `~/isaacsim/python.sh envs/berry_chain.py --measure world/integration/final_test.usd --build 32 2>&1 | tee logs/rl_berry_chain.log` → `berry_stats.yaml` 에 줄기 항목 추가, `assets/berry_chain_000~031.usd` 생성 확인
- [ ] **Step 3:** 구현자 확인: `python -m py_compile envs/*.py`, Part A 테스트 PASS 유지
- [ ] **Step 4:** 변경 파일 목록 확인, 커밋하지 않음

### Task 9: 환경 (옵션별 모드 + OC 모드)

**Files:**
- Create: `envs/harvest_env.py`; Modify: `envs/__init__.py` (gym 등록)

**Interfaces:**
- Consumes: Task 3 기하, Task 4 보상, Task 5 `rule_option`, Task 8 씬
- Produces:
  - `HarvestEnvCfg(DirectRLEnvCfg)`: `mode: str` (`observe|push|approach|retract|oc`), `num_envs` 기본 256, `episode_length_s`, `grade_curriculum: tuple[int,...]` (사용할 가림 등급), `start_spread_m` (시작 위치 범위, 커리큘럼으로 넓힘), `cut_simplified=True`
  - 행동 `[N, 5]` = `(Δx, Δy, Δz, Δyaw, trigger)`, EE 증분은 Isaac Lab `DifferentialIKController` 로 관절 목표 변환. `trigger > 0` 은 `observe` 모드의 촬영, 다른 모드에서는 무시.
  - 관측 `[N, 40]` = 관절각 6 · 관절속도 6 · EE 위치 3 · EE yaw sin/cos 2 · 그리퍼 1 · 목표 상대위치 3 · 장애물 스냅샷 4×(상대위치 3 + 유효 1) 16 · 스냅샷 나이 1 · 카메라-위 여유 1 · 파지 중 1. 장애물 스냅샷은 `observe` 성공 촬영 때만 갱신(다른 모드에서는 에피소드 시작 때 1회), 정답 위치 + 가우시안 노이즈(σ 0.005 m, 제안값) + 누락 확률(0.1, 제안값).
  - 절단(`cut_simplified`): `approach` 성공 → 그리퍼 1.06 rad 0.2 s → 1.165 rad 스크립트, `finger_joint ≥ 1.130` 이면 과실을 그리퍼에 붙여 매 스텝 `write_root_pose_to_sim` (조인트 제거 대신).
  - `oc` 모드: 환경이 `retract` 자동 실행과 절단 스크립트를 처리하고, 상위 결정이 필요한 스텝에 `extras["decision_needed"]` 를 켠다. 성공 = 과실이 안전 구역(베드 가장자리에서 0.15 m 밖, 제안값)에 파지 상태로 도달.
  - 시선 막힘은 `isaaclab.utils` 레이캐스트 대신 장애물 구와 선분 교차로 계산 (Task 3 와 같은 근사).
  - gym id: `Strawberry-HRL-Observe-v0`, `-Push-v0`, `-Approach-v0`, `-Retract-v0`, `-OC-v0`

- [ ] **Step 1 (사용자 실행):** 무작위 행동 스모크: `~/IsaacLab/isaaclab.sh -p scripts/train_option.py --option approach --pc 1 --seed 0 --num_envs 16 --max_iterations 1 --headless 2>&1 | tee logs/rl_smoke_env.log` → 오류 없이 1 iteration, 로그에 보상·에피소드 길이 출력
- [ ] **Step 2 (사용자 실행):** 같은 명령을 `--option observe|push|retract` 로 반복 (로그 `logs/rl_smoke_env_{option}.log`)
- [ ] **Step 3:** 구현자 확인: `py_compile`, Part A PASS 유지
- [ ] **Step 4:** 변경 파일 목록 확인, 커밋하지 않음

### Task 10: 학습 스크립트 (옵션 사전학습, 상위 학습)

**Files:**
- Create: `scripts/train_option.py`, `scripts/train_oc.py`

**Interfaces:**
- Consumes: `run_name`, `export_checkpoint` (Task 2), `OptionCritic`, `load_named_option_actors`, `ppoc_loss` (Task 6), `vg_episode_count`, `SuccessEma`, `rule_option` (Task 5), gym id (Task 9)
- Produces:
  - `train_option.py --option {observe,push,approach,retract} --pc {1,2} --seed N [--num_envs 256] [--max_iterations] [Hydra 오버라이드...]` — RSL-RL `OnPolicyRunner`, 로그 디렉터리 이름 `run_name(pc, option, seed)`, 끝나면 `export_checkpoint(..., $RL_SHARED_DIR)`. 어느 PC·어느 옵션 조합도 허용.
  - `train_oc.py --mode {named,pure} [--num_options {2,4}] --pc --seed [--xi 0.01] [--vg_lam 2.0]` — named: `load_named_option_actors($RL_SHARED_DIR)` + 고정, K=3, VG 사용. pure: K=`--num_options`, 옵션 정책 내부 생성·학습, VG 미사용(역할이 없으므로). 실행 이름 `run_name(pc, "oc_named"|"oc_pure{K}", seed)`. 텐서보드에 옵션별 사용 비율·평균 지속 스텝·VG 비율 기록.

- [ ] **Step 1 (사용자 실행):** `train_option.py --option push --pc 2 --seed 0 --max_iterations 5 --num_envs 64` → `$RL_SHARED_DIR/pc2_push_seed0.pt` 생성, 같은 명령 재실행 시 `FileExistsError`
- [ ] **Step 2 (사용자 실행):** 네 옵션 체크포인트가 있는 상태에서 `train_oc.py --mode named --pc 1 --seed 0 --max_iterations 5`, 그리고 `--mode pure --num_options 2` → 둘 다 완료, 텐서보드에 옵션 사용 비율 표시
- [ ] **Step 3:** 구현자 확인: `py_compile`, Part A PASS 유지
- [ ] **Step 4:** 변경 파일 목록 확인, 커밋하지 않음

### Task 11: 평가 (가) — Isaac Lab 안, v2 재현과 비교

**Files:**
- Create: `scripts/extract_layouts.py`, `envs/baseline_v2.py`, `scripts/evaluate.py`

**Interfaces:**
- Consumes: Task 9 `-OC-v0` 환경, Task 3 `occlusion_grade`
- Produces:
  - `extract_layouts.py` (pxr): `final_test_c{40..90}.usd` → `configs/layouts/c{40..90}.json` (팔이 닿는 목표 딸기와 주변 장애물 위치·크기, `m0609_base` 기준, 구역 정지 위치는 `deps/config/zones_v2.yaml`)
  - `class V2Baseline`: 사전 접근(0.10 m) → 니퍼 0.90 rad → 직선 접근 → 절단 스크립트 → 직선 후퇴 0.08 m, 재관측·밀어내기 없음 (v2 `strawberry_motion_node` 순서)
  - `two_proportion_pvalue(s1: int, n1: int, s2: int, n2: int) -> float` (정규근사, 외부 의존성 없음) — Part A 처럼 `tests/test_eval_stats.py` 로 테스트: `(50,100,50,100)` → 1.0 근처, `(90,100,60,100)` → `< 0.05`
  - `evaluate.py --policy {ckpt.pt|v2} --maps c40..c90 --seeds 1000-1099` → `logs/rl_eval_{name}.json`: 맵별·가림 등급별 성공률, 가림 없음 장면 밀어내기 사용률, O0 호출 수, 충돌률, 낙하율, 평균 시간, v2 대비 p 값

- [ ] **Step 1: 실패 테스트 작성** — `test_eval_stats.py` 두 케이스
- [ ] **Step 2:** FAIL 확인 → `two_proportion_pvalue` 를 `hrl_harvest/eval_stats.py` 에 구현 → PASS
- [ ] **Step 3 (사용자 실행):** `extract_layouts.py` → json 6개; `evaluate.py --policy v2 --seeds 1000-1009` 짧은 스모크
- [ ] **Step 4:** 구현자 확인: `py_compile`, Part A PASS 유지
- [ ] **Step 5:** 변경 파일 목록 확인, 커밋하지 않음

---

## 이 계획에 없는 것 (다음 계획)

- 평가 (나): v2 ROS 스택 연동, `/vision/observe_target_region` 서비스와 srv, 추론 노드 — (가) 통과 후 별도 계획
- PAES 적용 여부
- `d_min`·`d_max`·니퍼 반폭·ROI 반경의 실측 확정
