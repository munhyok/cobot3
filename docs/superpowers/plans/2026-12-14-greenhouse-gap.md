# 온실 운용 화면 도메인 차이 재측정 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task.

**Goal:** 온실 월드의 운용 정지 위치 × 관측 자세 그대로 288장 + 정답을 찍어, 기존 `domain_gap/compare.py`로 실사와 비교한다.

**Architecture:** 순수 모듈 `greenhouse_views.py`가 운용 설정(zones_v2.yaml)으로 시점 목록을 만들고, Isaac 스크립트 `capture_greenhouse.py`가 찍는다. Isaac 공용 함수는 `domain_gap/isaac_capture_utils.py`로 옮겨 두 캡처 스크립트가 같이 쓴다.

**Tech Stack:** Isaac Sim 5.1 + Replicator, numpy, PyYAML, 운용 코드 `strawberry_zone_harvest_v2.zone_config`.

**Spec:** `docs/superpowers/specs/2026-12-14-greenhouse-gap-design.md`

## Global Constraints

- 폴더 `ros_ws/src/Hoteasik/sim_adapt/`. 운용 코드·월드 USD는 수정하지 않는다. 커밋·푸시 금지.
- 긴 실행(전체 캡처·비교)은 사용자가 실행. 구현자는 단위 테스트와 `--limit` 점검만.
- 베이스 높이 `BASE_Z = 0.5543`, 조명 배율 `(1.0, 0.6, 1.4)`, 결과 `$STRAWBERRY_ML_DATA/datasets/sim_greenhouse/`.
- 이름 `sim_<zone_id>_<side>_v<n>`, n = 자세 순번 × 3 + 조명 순번.

## Review Focus

1. 오른쪽(side=right) 시점이 운용처럼 J1 −180° 돌아 반대 베드를 보는지 → Task 1 테스트.
2. yaw 180° 통로에서 left/right가 뒤바뀌지 않는지 — 자세는 운용 코드가 정하므로 베이스 yaw만 맞으면 된다 → Task 1 테스트(베이스 회전).
3. 월드 카메라 그래프가 여러 개(RGB·Depth)일 때 해상도 판단 → 해상도가 모두 같으면 통과, 다르면 RGB 그래프를 고르고 이름을 출력.
4. 온실 전체에 정답 없는 원본 열매가 보이는 경우 → 캡처 중 검사 후 멈춤.

---

### Task 1: 시점 목록 `greenhouse_views.py`

**Files:** Create `sim_adapt/greenhouse_views.py`, Test `sim_adapt/tests/test_greenhouse_views.py`

**Interfaces (Produces):**
- `BASE_Z = 0.5543`, `LIGHT_SCALES = (1.0, 0.6, 1.4)`, `ZONES_YAML` (운용 zones_v2.yaml 경로)
- `View` (dataclass): `stem: str, zone_id: str, side: str, pose_index: int, light: float, joints_rad: list[float], t_world_base: np.ndarray`
- `base_pose(stop_x: float, stop_y: float, yaw_rad: float, base_z: float = BASE_Z) -> np.ndarray` (4×4)
- `build_views(zones_yaml: Path = ZONES_YAML) -> list[View]` — zone 순서 × zone.sides × `scan_poses_rad(arm, side)` × LIGHT_SCALES

- [ ] Step 1: 테스트 — 개수 288, 이름 중복 없음, `cluster_of`로 16묶음, `base_pose(1,2,π/2)`가 x축을 y축으로 돌림·z=BASE_Z, right 자세 J1 = left J1 − π, 첫 시점 light 1.0.
- [ ] Step 2: 실패 확인 → Step 3 구현 → Step 4 통과 (`python tests/test_greenhouse_views.py`, ml .venv)

### Task 2: Isaac 공용 함수 분리 `domain_gap/isaac_capture_utils.py`

**Files:** Create `domain_gap/isaac_capture_utils.py`; Modify `domain_gap/capture_sim_gt.py`(같은 함수 import로 교체)

- 옮길 함수: `usd_world_matrix`, `render_resolution`, `make_camera`, `set_pose`, `lights`, `berry_file`, `bbox_dicts`, `draw_vis`, `fk_link6`(Lula FK → 4×4), `link6_to_camera(stage, link6_path, camera_path)`.
- `label_berries(root_prim, ripe_map) -> int`, `visible_original_fruits(root_prim) -> list[str]`는 루트 prim을 받도록 일반화.
- [ ] 검증: `domain_gap` 캡처 `--limit 1` 재실행 → 앞서와 같은 출력 (열매 10, 정답 수 8/6/8/7/7/6/7/7).

### Task 3: 캡처 `capture_greenhouse.py` + `run_capture.sh`

- 장면 열기 → 해상도 → link6→카메라(`/World/M0609/link_6`, `…/realsense_d455/RSD455/Camera_OmniVision_OV9782_Color`) → 카메라 생성 → 로봇·NovaCarter·OmniGraph 끔 → `/World/Farm` 열매 라벨·원본 열매 검사 → 시점마다 카메라 = `t_world_base @ fk_link6(q) @ t_link6_cam`, 조명 배율 → 저장.
- CLI: `--limit K`(시점 수), `--zones aisle0_z1,…`(선택), `--out`.
- 출력: `images/test`, `labels/test`, `sim_greenhouse.yaml`(train 키 포함), `capture_meta.csv`, `vis/`(조명 1.0 시점만).
- [ ] 점검: `--limit 6` → 6장, vis 확인 (딸기에 박스, 온실 화면).

### Task 4: README + 사용자 실행 안내

- 실행 3단계: 캡처 → `python ../domain_gap/compare.py --sim-data $D/datasets/sim_greenhouse/sim_greenhouse.yaml --out $D/metrics/domain_gap/greenhouse_<날짜>` → `gap_viewer.py`.
- [ ] 전체 테스트(domain_gap + sim_adapt) 통과.
