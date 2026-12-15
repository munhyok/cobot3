# PC2 강화학습 구현·학습 명세서 (`O1 밀어내기` · `O3 회수` · `PPOC`)

> **상위 설계서**: [2026-12-15-strawberry-hrl-option-critic-design.md](file:///home/rokey/cobot3-taewon/docs/superpowers/specs/2026-12-15-strawberry-hrl-option-critic-design.md)  
> **플로우차트**: [strawberry_hrl_flowchart.md](file:///home/rokey/cobot3-taewon/docs/flowchart/RL/strawberry_hrl_flowchart.md)  
> **담당**: PC 2 (`O1 밀어내기` 사전학습 → `O3 회수` 사전학습 → `.pt` 공유 → 상위 PPOC 변형 & 순수 OC 비교)

---

## 1. 플랫폼 · 환경 · 도구 설정
* **플랫폼**: Isaac Lab `v2.3.2` (Isaac Sim `5.1.0`), `DirectRLEnv` GPU 텐서 병렬 (`num_envs = 256 ~ 512`, `env_spacing = 2.5 m`)
* **로봇**: 고정 베이스 `M0609` (`z = 0.5543 m`) + 커스텀 그리퍼 (`m0609_rg2_cutter_d455_sponge_prismatic_nipper.usd`)
* **IK 컨트롤러**: Isaac Lab `DifferentialIKController` (GPU 일괄 Jacobian IK, Pitch·Roll 수평 고정 + `Δyaw`)
* **물리 씬 (합성 탄성 체인)**:
  * 베드 프레임 AABB + 목표 딸기 1개 + 장애물 딸기·줄기 `0 ~ 3개` (탄성 조인트 + 질량/강성/감쇠 적용)
  * `O1`: 목표 앞 ROI(반경 `0.05 m`) 가림(약/중/강) 랜덤 배치
  * `O3`: 절단 직후 상태(딸기 파지 유지, `finger_joint = 1.15 rad`)에서 시작해 베드 밖 안전 구역 탈출

---

## 2. 상태 공간 (State Space — `36차원` GPU Tensor, `m0609_base` 기준)
| 인덱스 | 항목 | 차원 | 정규화 / 설명 |
| :---: | :--- | :---: | :--- |
| `0 ~ 5` | 관절 각도 `q` | 6 | `q_rad / π` (`[-1, 1]`) |
| `6 ~ 11` | 관절 속도 `dq` | 6 | `clip(dq_rad_s / 3.0, -1, 1)` |
| `12 ~ 14` | 목표 상대 위치 `rel_goal` | 3 | `O1`: `target_pos - tcp_pos` / `O3`: `safe_retract_pos - tcp_pos` (m) |
| `15 ~ 16` | Yaw 오차 `yaw_err` | 2 | `[sin(ψ_err), cos(ψ_err)]` |
| `17 ~ 28` | 최근접 장애물 3개 | 12 | 가까운 3개 × `(rel_x, rel_y, rel_z, d_surf)` (m) |
| `29 ~ 32` | 직전 행동 `prev_action` | 4 | `(Δx, Δy, Δz, Δyaw)` (`[-1, 1]`) |
| `33` | 파지 여부 `is_holding` | 1 | `0.0` (`O1`) / `1.0` (`O3`) |
| `34` | 카메라 높이 여유 `cam_z_clear` | 1 | `clip((z_cam - z_gripper) / 0.10, -1, 1)` (전 구간 `>= 0.02 m` 감시) |
| `35` | ROI 가림 / 안전구역 플래그 | 1 | `O1`: ROI 내 가림 비율 `[0, 1]` / `O3`: `in_safe_zone` (`0/1`) |

---

## 3. 행동 공간 · 제약
* **행동 (`4차원`, `[-1, 1]`)**: `(Δx, Δy, Δz)` 최대 `5 mm/step`, `Δyaw` 최대 `2 deg/step`
* **에피소드 최대 스텝**: `120 steps`
* **전 구간 하드 제약**:
  1. `z_cam - z_gripper >= 0.02 m` (`min_camera_above_m`): 위반 시 큰 벌점(`-10.0`) + 즉시 종료
  2. 작업공간 클리핑: `z ∈ [0.05, 0.55] m`, `r_xy ∈ [0.32, 0.78] m`, 베드 내부 침투 차단

---

## 4. 보상 점수 (Sparse + Shaping)

### 4.1 `O1` 밀어내기 (Obstacle Separation)
* **목표**: 목표 딸기를 치지 않고 방해 딸기·줄기를 목표 기준 **`4.0 ~ 4.5 cm` 이상** 밖으로 밀어내어 ROI를 비우며 자세 `±10°` 유지
* **보상 구성**:
  * 장애물 이격 거리 증가 Shaping: `+10.0 * clip(Δd_obs_to_target, -0.02, 0.02)`
  * 자세 정렬: `-0.05 * min(|ψ_err| / 90°, 1.0)`
  * **성공 보상 (`+10.0`)**: ROI 내 장애물 이격 `>= 0.042 m` & 자세 `|ψ_err| <= 10°` 달성 시 종료
  * **벌점**: 목표 딸기 접촉/밀림(`-1.0/step`), 과도한 속도/충격(`r_gentle`), 카메라-위 위반(`-10.0`, 종료), IK 실패(`-5.0`, 종료), 시간(`-0.02/step`)

### 4.2 `O3` 회수 (Safe Retract)
* **목표**: 절단 후 파지한 딸기를 유지한 채 주변 줄기·장애물·베드와 충돌 없이 베드 밖 안전 구역(`y <= bed_min_y - 0.15 m`, `z >= 0.20 m`)까지 탈출
* **보상 구성**:
  * 안전 구역 탈출 Shaping: `+20.0 * clip(y_prev - y_curr, -0.02, 0.02)`
  * **성공 보상 (`+10.0`)**: 안전 구역 도달 & 파지 유지 시 종료
  * **벌점**: 파지 딸기/그리퍼의 주변 줄기·장애물 접촉(`-1.5/step`), 베드 충돌(`-10.0`, 종료), 카메라-위 위반(`-10.0`, 종료), IK 실패(`-5.0`, 종료), 시간(`-0.02/step`)

---

## 5. 정책 · 가치 함수 (GPU PPO)
* **네트워크**: Shared or Split Actor-Critic MLP `[256, 256, 128]`, `ELU`, 정규화 통계(`obs_mean`, `obs_var`)를 `.pt` 체크포인트에 함께 저장
* **학습 하이퍼파라미터**: `γ = 0.99`, `GAE λ = 0.95`, `clip_range = 0.2`, `n_steps = 64`, `n_epochs = 5`, `minibatch_size = 2048`, `lr = 3e-4`, `entropy_coef = 0.005`
* **로그/체크포인트 규칙**: `ros_ws/src/RL/logs/pc2_{task}_s{seed}/`, 최종 `.pt` 저장 후 PC 1과 교환
