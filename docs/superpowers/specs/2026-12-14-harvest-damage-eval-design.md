# 딸기 수확 평가지표 + 접촉 멍 표시 — 설계

작성: 2026-12-14 · 상태: 승인 대기 · 위치: `ros_ws/src/Hoteasik/harvest_eval/`, 모델링 산출물 `world/`

## 1. 목적

수확 정확도를 높이는 v3 작업에 앞서, **"얼마나 정확히, 얼마나 손상 없이 수확했는가"를 Isaac 정답 기준으로 재는 도구**를 만든다.
포트폴리오용이므로 수치(표)와 화면(멍이 열매에 보이는 영상)을 같이 낸다.
이 도구로 v2 기준값을 먼저 재고, v3 개선마다 다시 재서 전/후를 비교한다.

## 2. 범위

이번 범위 (사용자 선택: 1·2번)

1. **수확 결과 판정** — 열매마다 `미절단 / 절단 / 절단 후 낙하`와 익음 여부를 정답으로 판정하고 지표를 낸다.
2. **접촉 멍** — PhysX 접촉 보고로 열매별 손상을 누적하고, 열매 표면에 갈색으로 보이게 한다.
   한 배관에서 세 가지를 같이 잡는다: 그리퍼 압축 멍, 충격 멍(바닥·베드·바구니), 이웃 열매 접촉.

비목표

- 꼭지 길이(3번), 날 상처 분류는 이번에 하지 않는다 (나중에 2번 배관 위에 분류만 추가).
- 놓친 원인 분류(탐지 못 함 / 경로 없음 / 시도했으나 안 잘림)는 코디네이터의 시도 기록이 필요하므로 v3에서 한다.
  이번에는 Isaac 정답만으로 판정한다.
- v2 패키지(`integration/strawberry_zone_harvest_v2`), 문혁 코드(`munhyok/harvest_test/cutting_modes.py`, 모션 노드)는 수정하지 않는다.
- 멍 수치를 실제 과일 손상(mm³ 등)으로 환산하지 않는다. 상대 비교용 지수다.

실패 조건 (돌아가도 실패로 본다)

- 칠해진 멍 위치가 실제 접촉 지점과 눈에 띄게 어긋남 (충돌체 캡슐 → 메시 정점 옮기기 오류).
- 멍 표시 때문에 시뮬 속도가 눈에 띄게 떨어짐 (목표: 측정 켜고 끈 차이 10% 이내).
- 같은 실행을 두 번 돌렸을 때 판정(절단/낙하 수)이 다름 — 판정은 결정적이어야 한다.

## 3. 현재 구조에서 쓰는 것 (확인함)

- 월드 `world/1m_test_v2_zones.usda`: 열매 171개, 모종 40개. 열매 prim `.../Plant/Variant/Truss_k/Fruit_j/Berry`, 인스턴싱 없음 → 열매마다 primvar 덮어쓰기 가능.
- 열매 메시 `Berry/Body`: 정점 약 3,250개, `primvars:st`(UV)·`displayColor` 있음, 재질 `OmniPBR_ClearCoat.mdl`(텍스처, 정점 색 안 씀).
- 익음 정답: `world/strawberries/berries.json` (`ripe`, `ripeness`), 열매 prim이 참조하는 `berry_NNN.usd` 이름으로 매칭 (`domain_gap/capture_sim_gt.py`의 `berry_file` 방식).
- 절단: `PlantVariantCutter`가 열매 `Fruit_j`에 강체 + 캡슐 충돌체(`fruit_collider`, 반지름 14 mm)를 붙이고, 잘린 열매를 `_cut_slots`에 넣는다. 절단 물리는 `--cut-zones` 구역 식물에만 붙는다.
- 그리퍼 충돌체: `/World/M0609/{left,right}_inner_finger/*_nipper_tip`, `/World/M0609/{left,right}_grip_pad/collisions/mesh_0/box`.
- Isaac → ROS: `run_cut_sim.py`가 Isaac 프로세스 안에서 rclpy로 `/sim/state`를 낸다. 같은 방식을 쓴다.

## 4. 접근 방식 (검토한 안)

| 안 | 내용 | 결정 |
|---|---|---|
| A. 정점 primvar 누적 + 커스텀 MDL | 접촉 지점 주변 정점에 손상값을 쌓고, MDL이 기존 텍스처 위에 갈색을 섞는다 | **채택** — 접촉 위치가 그대로 보이고, 메시 해상도(3,250 정점)가 충분하다 |
| B. UV 마스크 텍스처 (게임 HitMask) | 열매마다 동적 텍스처에 손상을 그린다 | 미채택 — 171개 동적 텍스처 관리와 Kit 동적 텍스처 API 부담이 크다 |
| C. 열매 전체 재질 바꾸기 | 손상 등급별로 열매 전체 색을 바꾼다 | **대체안** — A의 MDL이 RTX에서 primvar를 못 읽으면 이것으로 내려간다 |

수확 결과 판정(1번)은 다른 안이 없다: 이미 있는 절단 기록과 정답을 읽기만 한다.

## 5. 설계

### 5.1 폴더 구성 (`ros_ws/src/Hoteasik/harvest_eval/`)

Hoteasik의 다른 폴더(`domain_gap`, `scan_grasp`)처럼 ROS 패키지가 아닌 스크립트 폴더로 둔다.

| 파일 | 역할 | 의존 |
|---|---|---|
| `damage_model.py` | 접촉 → 손상 누적, 정점 가중치, 결과 판정 (순수 로직) | numpy만 |
| `damage_probe.py` | Isaac 안: 접촉 구독, 정점 primvar 쓰기, 결과 판정, ROS 발행 | Isaac(pxr, omni.physx), rclpy(선택) |
| `run_eval_sim.py` | Isaac 실행 스크립트. v2 `run_cut_sim.py`의 함수(`find_cut_plants`, `setup_cutters` 등)를 import 해서 재사용 + probe 부착 | Isaac |
| `harvest_eval_node.py` | ROS 노드: 열매 상태를 받아 지표 계산, 결과 파일 저장 | rclpy |
| `config/damage.yaml` | 임계값, 색, 갱신 주기 | |
| `tests/` | `damage_model`, 지표 계산 단위 테스트 (Isaac 없이) | pytest |
| `README.md` | 실행법, 지표 정의 | |

`world/` (사용자 지정: 모델링 산출물)

| 파일 | 역할 |
|---|---|
| `world/materials/berry_damage.mdl` | 기존 OmniPBR_ClearCoat 파라미터 + `damage` primvar로 갈색 혼합 |
| `world/materials/berry_damage.usda` | 위 MDL을 쓰는 재질 prim (probe가 열매에 바인딩) |

월드 USD 파일 자체는 바꾸지 않는다. probe가 실행 시 세션 레이어에서 재질을 바인딩하고 primvar를 만든다.

### 5.2 손상 모델 (`damage_model.py`)

- 접촉 수집(probe): 절단 물리가 붙은 열매 강체(`Fruit_j`)에 `PhysxContactReportAPI`(threshold 0)를 적용하고,
  `omni.physx`의 `get_physx_simulation_interface().subscribe_contact_report_events`로 헤더(FOUND/PERSIST/LOST)와 접촉점 데이터를 받는다.
  같은 열매 안의 `stem_collider`는 같은 강체라 접촉이 생기지 않는다.
- 입력: 접촉 이벤트 (열매 id, 상대 prim 경로, 접촉점 world, 충격량 벡터, dt, FOUND 여부).
- 힘 F = |impulse| / dt.
- 상대 분류: 그리퍼(위 4개 충돌체 경로 접두사) / 다른 열매 / 그 외(베드·바닥·바구니).
- 압축 멍 (상대 = 그리퍼): `D += max(0, F − F_grip) · dt · k_grip` — 지속 압력에 비례.
- 충격 멍 (상대 = 그 외, 다른 열매): 접촉 시작 이벤트마다 `D += max(0, J − J_impact) · k_impact` — 순간 충격량.
- 이웃 열매 손상: 다른 열매와의 접촉은 양쪽 열매에 충격 멍으로 들어간다. 결과 판정에서 "절단되지 않은 열매의 손상"을 이웃 손상으로 집계한다.
- 열매별 손상 지수 D ≥ 0, 표시값 `d = min(1, D / D_full)`.
- 초기 임계값: 문헌(과육 파지 안전 힘 < 10 N)을 출발점으로 config에 두고, v2 실행 로그로 보정한다 (보정 근거는 README에 기록).

### 5.3 메시에 칠하기

- 충돌체는 캡슐이라 접촉점을 메시로 옮긴다: 열매 로컬 좌표로 바꾼 접촉점에서 Body 정점까지 거리 r, 가중치 `w = exp(−(r/σ)²)`, σ ≈ 6 mm (config).
- 정점별 `damage` 배열(float, vertex interpolation)에 `d_v += w · ΔD` 누적, 1로 자름.
- 정점 좌표는 열매마다 처음 한 번 캐시(로컬 좌표). 열매가 움직여도 로컬 좌표는 같다.
- 쓰기는 값이 바뀐 열매만, `update_hz`(기본 5 Hz)로 `primvars:damage`에 쓴다.
- MDL: `scene::data_lookup_float("damage")`로 읽어 기존 base color와 멍 색(갈색, config 아님 — MDL 파라미터)을 `d`로 섞고, roughness를 올려 광택을 줄인다.
- **가장 위험한 부분**: RTX에서 MDL primvar 조회가 vertex 보간으로 동작하는지. 계획 첫 단계에서 열매 하나로 확인(spike)하고, 안 되면 안 C로 간다.

### 5.4 수확 결과 판정

열매마다 상태 하나:

| 상태 | 조건 |
|---|---|
| `uncut` | `_cut_slots`에 없음 |
| `cut_held` | 절단됨, 그리퍼 접촉 중이거나 그리퍼 근처(5 cm) |
| `cut_dropped` | 절단됨, 절단 시 높이보다 `drop_z_m`(기본 0.15 m) 이상 아래로 떨어짐 |
| `cut` | 절단됨, 위 둘 다 아님 |

익음(`ripe`)과 합쳐 지표:

- 익은 딸기 수확률 = 익은 것 중 절단 수 / 절단 물리 구역의 익은 딸기 수
- 덜 익은 딸기 오절단 수
- 낙하 수 (절단된 것 중 `cut_dropped`)
- 손상: 절단된 열매의 D 평균·최대, 등급별 수(없음 / 경미 / 심함, config 경계), 이웃 손상 열매 수
- 범위: 절단 물리가 붙은 구역(`--cut-zones`)만. 다른 구역 열매는 분모에 넣지 않는다.

### 5.5 Isaac ↔ ROS

- probe가 `/eval/fruit_states` (`std_msgs/String`, JSON, latched)를 바뀔 때 + 1초마다 낸다.
  열매마다 `{id, prim, ripe, ripeness, state, damage, damage_grip, damage_impact, cut_time}`.
  메시지 패키지 수정·재빌드를 피하려고 JSON을 쓴다.
- rclpy가 없으면 발행 없이 Isaac 콘솔·파일 출력만 한다 (`run_cut_sim.py`와 같은 처리).
- `harvest_eval_node`가 받아 지표를 계산해 `/eval/summary`(String, JSON)로 내고,
  Stop 이벤트(`/sim/state` = stopped) 또는 노드 종료 시 `logs/harvest_eval_<시각>.json`과 `.csv`(열매별)로 저장한다.
- `run_eval_sim.py`도 Stop 시 같은 열매별 CSV를 직접 남긴다 (ROS 없이 돌려도 결과가 남게).

### 5.6 화면 표시

- 멍: 열매 표면 갈색 (5.3).
- 결과 표식 (`--outcome-markers`, 기본 켬): 열매 위 1 cm에 작은 렌더 구체(반지름 3 mm).
  초록 = 익음·절단, 빨강 = 익음·미절단, 보라 = 덜 익음·절단, 표식 없음 = 덜 익음·미절단.
  영상 찍을 때 끌 수 있게 옵션으로 둔다.

## 6. 실행 (사용자가 직접 실행)

```bash
# Isaac (ROS 미source 터미널)
isaac_ros
isaac_python ~/Desktop/cobot3/ros_ws/src/Hoteasik/harvest_eval/run_eval_sim.py --cut-zones aisle0_z1 2>&1 | tee ~/Desktop/cobot3/logs/eval_sim.log
# ROS
python3 ~/Desktop/cobot3/ros_ws/src/Hoteasik/harvest_eval/harvest_eval_node.py 2>&1 | tee ~/Desktop/cobot3/logs/harvest_eval.log
# 수확은 기존 v2 런치 그대로
```

## 7. 검증

- 단위 테스트(Isaac 없이): 손상 누적식, 상대 분류, 정점 가중치, 결과 판정, 지표 계산.
- Isaac 확인 (사용자 실행, 로그로 판독):
  1. MDL spike — 열매 하나에 primvar 수동으로 칠해 갈색 보이는지.
  2. 정지 상태 3초 — 모든 열매 D = 0 (중력 꺼진 열매가 가짜 접촉을 만들지 않는지).
  3. 그리퍼로 열매 하나 쥐기 — 쥔 쪽 면만 갈색.
  4. v2 전체 실행 aisle0_z1 — 지표 파일 생성, 두 번 실행 판정 일치, 측정 켜고 끈 실행 시간 비교.

## 8. 참고 자료 (2026-12-14 조사)

- Isaac Sim에는 기본 손상·멍 기능이 없다 (NVIDIA 포럼: 5.0에서 생물 파손 기능 없음). 직접 만든다.
- 접촉 수집 예제 (로컬): `~/isaacsim/extscache/omni.physx.demos-*/omni/physxdemos/scenes/ContactReportDemo.py`
  — `subscribe_contact_report_events` / `subscribe_full_contact_report_events`, 스텝마다 콜백, `contact_data[i].impulse`.
  콜백이 안 오는 경우가 포럼에 보고됨 → 대체로 `get_physx_simulation_interface().get_contact_report()` 폴링.
- MDL primvar 조회 예 (로컬): `omni.replicator.core-*/mdl/project_pbr_material.mdl` (`scene::data_lookup_float3`, 단 constant primvar).
  vertex 보간 primvar가 RTX에서 정점별로 읽히는지는 공식 문서로 확인 못 함 → 계획 첫 단계 spike 유지. primvar는 timeSamples 말고 default 값으로 쓴다 (포럼: timeSamples면 조회 실패 보고).
- 비슷한 선행: OrchardBench(낙과·가지 부러짐을 지표로 둔 수확 벤치마크, Newton 엔진), Find the Fruit(Isaac Sim 과일 fragile joint), DexFruit/FruitSplat(딸기 멍 위치, Isaac 아님), Robotiq TSF-85(Isaac 촉각 히트맵 확장).

## 9. 빌더에게 남긴 것 (내 판단으로 정함, 사용자 확인 필요 시 표시)

- 폴더 이름 `harvest_eval` — 내 판단.
- ROS 패키지가 아닌 스크립트 폴더 — Hoteasik 기존 방식을 따름, 내 판단.
- JSON over `std_msgs/String` — 메시지 재빌드 회피, 내 판단.
- 임계값·σ·갱신 주기 초기값 — 내 판단, v2 실행으로 보정.
- 결과 표식 색 — 내 판단.
- `run_eval_sim.py`가 v2 `run_cut_sim.py` 함수를 import 해서 재사용 (v2 파일 수정 없음) — 내 판단.
  `run_cut_sim.main()`은 한 덩어리라 메인 루프(앱 시작·워밍업·스테이지 열기·타임라인 루프)는 `run_eval_sim.py`에 다시 쓰고,
  그 안에서 cutter step 다음에 probe step을 부른다. 옵션은 `run_cut_sim.py`와 같게 받는다.
- 잎·베드에 닿은 채 매달린 열매: 계속 닿아 있는 접촉(PERSIST)은 그리퍼가 아니면 손상에 넣지 않는다 (충격은 FOUND에서만).
  그래서 가만히 있는 열매는 D = 0이어야 하고, 검증 2번이 이것을 확인한다.
- 커밋은 하지 않는다 (cobot3 규칙). 사용자가 관리한다.
