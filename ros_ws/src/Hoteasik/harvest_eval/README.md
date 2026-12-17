# harvest_eval — 딸기 수확 평가지표 + 접촉 멍 표시

Isaac 정답 기준으로 열매마다 **수확 결과**(미절단 / 절단 / 쥠 / 낙하)와 **접촉 멍**을 재고,
멍을 열매 표면에 갈색으로 보이게 한다. 지표는 ROS 토픽과 파일(CSV·JSON)로 남는다.
v2 수확 흐름(`integration/strawberry_zone_harvest_v2`)과 문혁 코드는 수정하지 않는다.

- 설계: `docs/superpowers/specs/2026-12-14-harvest-damage-eval-design.md`
- 계획: `docs/superpowers/plans/2026-12-14-harvest-damage-eval.md`

## 실행

Isaac (ROS를 source하지 않은 터미널)

```bash
isaac_ros
isaac_python ~/Desktop/cobot3/ros_ws/src/Hoteasik/harvest_eval/run_eval_sim.py --cut-zones aisle0_z1 \
    2>&1 | tee ~/Desktop/cobot3/logs/eval_sim.log
# 추가 옵션: --paint-mode mdl|whole  --no-outcome-markers  --no-eval  --damage-config PATH  --out-dir DIR
# run_cut_sim.py 옵션(--cut-zones, --stem-flexibility, --headless, --no-play ...)도 그대로 받는다
```

ROS

```bash
source /opt/ros/jazzy/setup.bash
python3 ~/Desktop/cobot3/ros_ws/src/Hoteasik/harvest_eval/harvest_eval_node.py 2>&1 | tee ~/Desktop/cobot3/logs/harvest_eval.log
# 수확은 기존 v2 런치 그대로
ros2 launch strawberry_zone_harvest_v2 zone_harvest_v2.launch.py
```

결과: Isaac에서 Stop(또는 종료)하면 `logs/harvest_eval_<시각>.json/.csv`, ROS 노드는 `logs/harvest_eval_ros_<시각>.json/.csv`.
콘솔 요약 예: `익은 딸기 수확 3/12 (25.0%) | 오절단 0 | 낙하 1 | 멍 평균 0.12 최대 0.41 | 이웃 손상 2`

단위 테스트 (Isaac·ROS 없이): `cd harvest_eval && python3 -m pytest tests -v`

## 지표 정의

평가 범위는 `--cut-zones` 구역에서 절단 물리가 붙은 열매만이다 (다른 구역 열매는 분모에 넣지 않는다).

| 상태 | 조건 |
|---|---|
| `uncut` | 절단 안 됨 |
| `cut_dropped` | 절단됨, 절단 순간 높이보다 `drop_z_m`(0.15 m) 이상 아래 |
| `cut_held` | 절단됨, 최근 0.2 s 안에 그리퍼와 접촉했거나 그립 패드 중점에서 `held_radius_m`(5 cm) 안 |
| `cut` | 절단됨, 위 둘 다 아님 |

| 지표                    | 뜻                                               |
| --------------------- | ----------------------------------------------- |
| `ripe_harvest_rate`   | 익은 열매 중 절단 수 / 익은 열매 수 (익은 열매가 없으면 null)        |
| `unripe_cut`          | 덜 익은데 자른 수                                      |
| `dropped`             | `cut_dropped` 수                                 |
| `cut_damage_mean/max` | 절단된 열매의 멍 표시값(0~1) 평균·최대                        |
| `grade_counts`        | 절단된 열매의 멍 등급: none < 0.1 ≤ light < 0.5 ≤ severe |
| `neighbor_damaged`    | 자르지 않았는데 멍이 생긴 열매 수 (이웃 열매 손상)                  |
| `unknown_ripeness`    | `berries.json`에 없는 열매 수 (익음 분모에서 제외)            |

익음 정답: `world/strawberries/berries.json`의 `ripe`, 열매 prim이 참조하는 `berry_NNN.usd` 이름으로 매칭.

## 손상 모델 (`damage_model.py`)

열매 강체에 PhysX 접촉 보고를 붙이고 상대를 셋으로 나눈다: 그리퍼(니퍼 끝·그립 패드) / 다른 열매 / 그 외(베드·바닥·잎).

- 그리퍼 압축 멍: 매 물리 스텝 `ΔD = max(0, F − f_grip_n) · dt · k_grip`, F = |충격량| / dt
- 충격 멍(다른 열매·그 외): 접촉이 처음 생길 때만 `ΔD = max(0, J − j_impact_ns) · k_impact`
  (계속 닿아 있는 접촉은 그리퍼가 아니면 손상에 넣지 않는다 → 가만히 매달린 열매는 0)
- 표시값 `display = min(1, D / d_full)`. 접촉점 주변 정점에 `exp(−(r/σ)²)` 가중치로 칠한다 (σ = 6 mm).

D는 실제 손상량이 아니라 **상대 비교용 지수**다. 값은 `config/damage.yaml`.

## 화면 표시

- 멍: `world/materials/berry_damage.mdl` — 원래 열매 재질(OmniPBR_ClearCoat)에 primvar `damage`로
  tint·무광·clearcoat 약화를 섞는다. 실제 화면에서는 **분홍빛**으로 보인다 (아래 "MDL 확인"). 실행 중 세션 레이어에서 바인딩하므로 월드 파일은 바뀌지 않는다.
- `--paint-mode whole`: 정점별 표시가 안 될 때 대체안. 열매 전체를 손상값만큼 갈색으로.
- 결과 표식(열매 위 1 cm, 반지름 3 mm 구): 초록 = 익음·절단, 빨강 = 익음·미절단, 보라 = 덜 익음·절단, 없음 = 덜 익음·미절단.
  영상 촬영 시 `--no-outcome-markers`.

## MDL 확인

`tools/spike_damage_mdl.py`로 열매 4개를 비교한다 (A 원래 / B 정점 primvar 반쪽 / C constant primvar / D override).

```bash
~/isaacsim/python.sh ~/Desktop/cobot3/ros_ws/src/Hoteasik/harvest_eval/tools/spike_damage_mdl.py \
    2>&1 | tee ~/Desktop/cobot3/logs/spike_damage_mdl.log
```

- 결과 (2026-12-14 13:58, `logs/spike_damage_mdl.log`): MDL 컴파일 오류 없이 열렸고, 멍 부분이 **갈색이 아니라 분홍빛**으로 보였다.
  - 원인 (추정): `bruise_tint`를 텍스처 색에 **곱하는** 방식이라 붉은 과육이 갈색으로 바뀌지 않고 어두운 붉은 쪽으로만 가고,
    같이 올린 roughness(0.85)와 꺼지는 clearcoat 때문에 넓게 퍼진 하이라이트가 얹혀 분홍빛으로 보인다.
  - 결정: 포트폴리오 화면에서 멍 부분이 잘 보여서 **분홍빛을 그대로 쓴다** (사용자 결정).
  - 진짜 갈색이 필요해지면: 곱하기 대신 텍스처 색과 `bruise_tint`를 `lerp`로 섞는 방식으로 MDL을 바꾼다.

## 임계값 보정

- 초기값: `f_grip_n` = 10 N (문헌: 딸기 과육 파지 안전 힘 < 10 N), 나머지는 시작값.
- v2 실행 로그로 보정한 근거: _아직 실행 전_

## 진행 상태 (2026-12-14)

| 항목                                | 상태                                        |
| --------------------------------- | ----------------------------------------- |
| 단위 테스트 (Isaac·ROS 없이)             | 24 passed                                 |
| 멍 재질 확인 (spike)                   | 완료 — 분홍빛으로 표시, 그대로 사용                     |
| 정지 상태 확인 (모든 열매 멍 0)              | 미완 — 첫 실행은 명령 경로 오류로 시작 안 됨 (트러블슈팅 문서 1번) |
| v2 전체 수확 + 지표 파일 + 2회 일치 + FPS 비교 | 미완                                        |
| 임계값 보정                            | 미완 (v2 실행 로그 필요)                          |

트러블슈팅: `docs/troubleshooting/Hoteasik/20261214_1427_hoteasik_수확평가멍표시.md`

## 한계

- 놓친 원인 분류(탐지 못 함 / 경로 없음 / 시도했으나 안 잘림)는 없다 (v3에서 코디네이터 시도 기록과 함께).
- 꼭지 길이·날 상처는 아직 없다.
- 열매 충돌체는 캡슐이라 멍 위치는 접촉점을 메시 정점으로 옮긴 근사다.

## 파일

| 파일                                 | 역할                                                       |
| ---------------------------------- | -------------------------------------------------------- |
| `damage_model.py`                  | 접촉 → 손상 누적, 정점 가중치 (numpy)                               |
| `metrics.py`                       | 결과 판정, 지표, CSV/JSON 저장                                   |
| `fruit_registry.py`                | 열매 id, 익음 정답                                             |
| `damage_material.py`               | 멍 재질 만들기·바인딩, primvar 쓰기 (pxr)                           |
| `damage_probe.py`                  | Isaac 안 측정기: 접촉 구독, 칠하기, 판정, 표식, `/eval/fruit_states` 발행 |
| `run_eval_sim.py`                  | v2 `run_cut_sim.py` 함수 재사용 + 측정기                         |
| `harvest_eval_node.py`             | ROS 평가 노드: `/eval/summary`, 결과 저장                        |
| `tools/spike_damage_mdl.py`        | 멍 재질 확인 실험                                               |
| `config/damage.yaml`               | 임계값·주기·판정 거리                                             |
| `world/materials/berry_damage.mdl` | 멍 재질 (모델링 산출물)                                           |
