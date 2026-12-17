# V4_NPZ_FORMAT.md — ROS 전달용 정책 파일 형식 (Phase 6)

만드는 도구: `tools/export_policy_npz.py`  ·  읽는 코드: `hrl_harvest/npz_policy.py` (numpy 만 필요, ROS 패키지로 복사해서 사용)

```bash
cd ~/shared/strawberry_hrl/RL
~/isaacsim/python.sh tools/export_policy_npz.py --ckpt ../pc2_v4_oc_seed0.pt          # → RL/exports/pc2_v4_oc_seed0.npz
~/isaacsim/python.sh tools/export_policy_npz.py --ckpt ../pc1_v3_isaac_seed4.pt       # 단일 정책도 가능
```
같은 이름의 `.npz` 가 있으면 덮어쓰지 않고 오류.

## 1. 파일 내용

| 키 | 내용 |
|---|---|
| `meta_json` | 아래 2절 JSON 문자열 |
| `pi.{j}.weight/bias` | 상위 옵션 선택 head π_Ω (OC 만) |
| `beta.{j}.weight/bias` | 옵션 종료 head β (OC 만, sigmoid 전 값) |
| `option{i}.{j}.weight/bias` | 하위 옵션 i 의 actor (OC 만). i: 0=observe, 1=push, 2=approach |
| `actor.{j}.weight/bias` | 단일 정책 actor (single 만) |

`j` 는 Linear 층 순서 (0부터). 모든 층 사이에 ELU, 마지막 층 뒤에는 활성함수 없음. `y = x @ W.T + b`.
Q head(`q_head`)는 추론에 쓰지 않아 넣지 않는다.

## 2. meta_json

```json
{
  "format_version": 1,
  "kind": "oc",                         // "oc" | "single"
  "num_options": 3,
  "option_names": ["observe", "push", "approach"],
  "obs_dim": 40, "act_dim": 5, "activation": "elu",
  "layers": {"pi": 3, "beta": 3, "option0": 4, "option1": 4, "option2": 4},
  "log_std": {"option0": [..5..], ...},  // 참고용 (결정론적 추론에는 안 씀)
  "action": {"order": ["dx","dy","dz","dyaw","trigger"], "clip": [-1, 1],
             "pos_scale_m": 0.01, "yaw_scale_rad": 0.05},
  "source": "pc2_v4_oc_seed0.pt", "source_iteration": 300, "source_ema_sr": 0.73
}
```

`pos_scale_m`, `yaw_scale_rad` 는 내보낼 때 인자로 받은 값이다 (기본값 = `HarvestEnvCfg` 기본값 0.01 / 0.05).
v4 환경 설정에서 바꿨다면 `--action_pos_scale`, `--action_yaw_scale` 로 같은 값을 넣어야 한다.

## 3. 입력: 관측 40차원

`hrl_harvest/env_logic.py` docstring 의 OBS_SLICES 와 같다. 위치는 **로봇 베이스 로컬 프레임**(V4_CONTRACT.md 3절) [m].

| 슬라이스 | 이름 | ROS 쪽 출처 (제안) |
|---|---|---|
| 0:6 | joint_pos | `/joint_states` joint_1..6 [rad] |
| 6:12 | joint_vel | `/joint_states` velocity |
| 12:15 | ee_pos (TCP) | FK(link_6) + 툴 +Z × 0.244 m |
| 15:17 | (sin, cos) yaw | 툴 +Z 축의 수평 yaw |
| 17 | gripper | finger_joint [rad] |
| 18:21 | target − TCP | 비전 파지점 − TCP |
| 21:37 | 미숙 딸기 4슬롯 × (목표 기준 x,y,z, 유효) | 마지막 촬영 스냅샷 기준, 무효 슬롯은 0 |
| 37 | snap_age [s] | 마지막 촬영 뒤 경과 시간 |
| 38 | (카메라 z − TCP z) − min_camera_above | FK |
| 39 | holding | 절단 후 1 |

## 4. 출력과 실행 규칙

- 행동 = `clip(action(obs, option), -1, 1)`. TCP 목표 = 현재 TCP + `[dx,dy,dz] * pos_scale_m`, yaw 는 월드 Z 축으로 `dyaw * yaw_scale_rad`. 이후 IK.
- trigger(`act[4] > 0`): observe 중이면 촬영 요청.
- 옵션 선택(OC): 결정이 필요한 시점(시작, observe 촬영 완료, push 로 통로 비움, 절단 실패)에 `choose_option(obs)` = argmax π_Ω.
- 환경이 하던 고정 동작은 ROS 노드가 따로 구현해야 한다: 절단 스크립트(접근 성공 시), 회수(`straight_retract_macro`), observe 매크로(`observe_macro`). 값은 v4 환경 설정(`HarvestV4OCEnvCfg`)을 따른다.
- 제어 주기: 정책 1스텝 = sim dt(1/120 s) × decimation(4) = 1/30 s (HarvestEnvCfg 기본값).

## 5. 확인 결과 (2026-12-17, PC1)

`pc1_oc_named_seed0.pt`, `pc1_v3_isaac_seed4.pt` 를 내보내 torch 원본과 비교: 최대 오차 1.2e-5.
테스트: `~/isaacsim/python.sh -m pytest tests/test_v4_npz_policy.py -q`
