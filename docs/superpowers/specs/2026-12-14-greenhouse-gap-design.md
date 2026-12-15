# 온실 운용 화면에서 도메인 차이 재측정 — 설계

작성: 2026-12-14 · 상태: 승인됨 (방식 ①) · 앞 단계: `2026-12-14-domain-gap-design.md`

## 1. 목적

`domain_gap` 검증은 검은 스튜디오 월드(`strawberry_view_world.usd`)에서 찍어 누락률 0.70이 나왔다. 실제 수확은 온실 월드
`world/1m_test_v2_zones.usda`(= `1m_test_v2.usd` + 베드 +0.3 m + 그리퍼 교체)에서 하므로, **운용 때 모델이 실제로 보는 화면**에서
다시 재서 "모델을 시뮬용으로 다시 만들어야 하는가"를 정한다. (sim_adapt 3단계 중 1단계. 2단계 딸기 외형 수정, 3단계 시뮬 데이터
미세조정은 이 결과를 보고 정한다.)

## 2. 목표 / 비목표 / 실패 조건

- 목표: 운용 정지 위치 × 관측 자세 그대로 카메라 영상 + 정답을 만들고, `domain_gap/compare.py`로 실사 s2 test와 비교해 판정한다.
- 비목표: 모델 재학습, 딸기·온실 에셋 수정, 키포인트 정답, 로봇(팔·그리퍼) 가림 재현.
- 실패 조건: 카메라 자세가 운용과 다름(운용 코드와 다른 자세 목록·베이스 높이 사용) / 정답 없는 딸기가 화면에 있음 / 실사·시뮬 평가 기준이 다름.

## 3. 접근 방식

| 안 | 결정 |
|---|---|
| ① 운용 자세 그대로 카메라만 캡처 | **채택** — 운용 화면 그대로, domain_gap 코드 재사용 |
| ② 수확 파이프라인을 돌리며 image_saver 저장 | 미채택 — 무겁고 영상·정답 시각 맞추기가 어긋나기 쉬움 |
| ③ 온실 무작위 시점 | 미채택 (3단계 미세조정 데이터에서 사용) |

판정 방식은 앞 단계와 같다 (Δ + 묶음 부트스트랩 95% CI + 여유 0.10, 순열 p 보조).

## 4. 구성 (`ros_ws/src/Hoteasik/sim_adapt/`)

- 장면: `world/1m_test_v2_zones.usda`. 로봇(`/World/M0609`, `/World/NovaCarter`)과 OmniGraph(ROS 그래프)는 해상도를 읽은 뒤 끈다.
- 정지 위치·자세: `strawberry_zone_harvest_v2/config/zones_v2.yaml`을 운용 코드 `zone_config.load_zone_plan`, `scan_poses_rad`로 읽는다
  (16 정지 위치·방향 × 6 자세 = 96 시점). 베이스 = (stop_x, stop_y, `BASE_Z` 0.5543 m, yaw) — 운용 TF(`tf_broadcaster`, `run_cut_sim.py`)와 같다.
- 카메라 자세 = 베이스 · FK(link_6, 자세) · (link_6 → 카메라, 월드 USD에서 읽음). 렌즈 속성 복사, 해상도는 월드의 카메라 그래프에서 읽음.
- 조명: 시점마다 Sun·Sky 세기 ×1.0 / ×0.6 / ×1.4 → 288장.
- 정답: 온실 전체 v2 열매(`…/Variant/…/Berry`)에 `berries.json` ripe 라벨 → Replicator `bounding_box_2d_tight` (앞 단계와 같은 제외 기준).
  보이는 원본 열매가 있으면 멈춘다.
- 이름 `sim_<zone>_<side>_v<n>` → 묶음 = 정지 위치·방향 16개 (`gap_stats.cluster_of` 그대로).
- 비교·보기: `domain_gap/compare.py --sim-data …`, `domain_gap/gap_viewer.py` 그대로.
- 결정: 로봇은 화면에서 뺀다 (운용 자세는 카메라가 그리퍼보다 위라 가림이 작다). 묶음 16개라 CI가 앞 단계보다 넓을 수 있다.
