# 상자 내부 높이 측정 카메라 설계 (문제 1·2·3)

## 0. 문서 정보

- 작성일: 2026-12-11
- 범위: **문제 1** — 상자 내부를 찍는 외부 깊이 카메라로 딸기 높이를 측정하는 구성(장착 위치, 기종, 좌표, 측정 시점). **문제 2** — 깊이 정확도와 처리 방법(8장). **문제 3** — 외곽 제외와 구역 격자·선택(9장)
- 성격: 설계 확정본. **코드는 아직 작성하지 않았다.** 구현은 알고리즘 설명 후 승인을 받아 진행한다.
- 기준 문서: `main` 브랜치 `docs/flowchart/strawberry_robot_flowchart_main_1.md` (v3) 4.4절 11~12단계(민관 파트)
- 표기: `(제안값)` = 검증 전 수치, `⚠ 합의 필요` = 팀 확인 전 항목, `(가정)` = 확인되지 않은 전제

### 0.1 문제 1·2·3의 관계

| 문제 | 내용 | 상태 |
|---|---|---|
| 1 | 외부 카메라 구성 (이 문서) | 확정 |
| 2 | 깊이 정확도와 처리 (바닥 평면 높이, RGB 마스크, 이중 적재 확인) | 확정 (8장) |
| 3 | 외곽 제외와 구역 분할 (9 cm 고정 격자, 구역 선택) | 확정 (9장) |

### 0.3 전체 요약 (문제 1~3)

| 문제 | 핵심 결정 | 주요 수치 | 자세히 |
|---|---|---|---|
| 1. 카메라 구성 | MiR250 **측면(±Y) 가운데 마스트**에 **D435**. 상자 긴 변 테두리 바깥에서 상자 중심 쪽으로 기울임. 좌표는 `<r>/crate_seat`(상자 안쪽 바닥 중심). 팔 ↔ MiR 상대 좌표는 v1에서 **Isaac 정답값**, 실기는 태그 보정을 나중에 끼움. 측정은 **T0(빈 상자) / T1(필요할 때) / T2(적재 후)** 스냅샷 | 마스트 높이 0.5~0.7 m (Isaac 충돌 검사 후 결정), 위치 오차 5 mm | 2~7장 |
| 2. 깊이 정확도 | 보정 모델 없이 **3D 역투영 + T0 바닥 평면까지의 거리**. 5프레임·3×3 중앙값, 5 mm 격자 최댓값, 그림자 보수적 채움, T0 구역 편향 빼기. **RGB 딸기 마스크로 깊이 거르기** (`gt_semantic` → `hsv` → `model`). 적재는 **깊이 변화 + 새 인스턴스**로 이중 확인 | 구역 높이 ±5 mm, 적재 판정 11 mm, 동률 5 mm, 커버리지 60% | 8장 |
| 3. 구역 격자·선택 | 상자 중심 기준 **9 cm 고정 격자**, 구역 **중심점**이 충돌 띠 밖일 때만 생성, 상자 종류별 1회 계산. **최저 높이 구역**에 놓고, 동률이면 카메라에서 먼 줄 → 팔에서 먼 칸. 이웃 더미가 68.5 mm 넘게 높으면 건너뜀 | 충돌 띠 84 / 53 mm, 570 × 370에서 15구역(여유 21 mm), **`h_full` 70 mm(2층)**, 상자 깊이 80 mm 이상 | 9장 |

**아직 정하지 않은 것:** 마스트 높이·측면, 실제 상자 모델과 안쪽 실측 치수, 커터 치수, 팀 합의 항목(7.1: 메시지·오류 코드, `LP16` 순서, `CrateStatus` 의미, 상자 색 등).

### 0.2 v3 문서(4.4)와 달라지는 점

v3 4.4절의 슬롯 모델(`FREE → RESERVED → OCCUPIED`, 슬롯당 딸기 1개)은 설계가 확정되기 전에 작성된 초안이다. 이 문서는 **높이맵 방식**(고정 격자의 구역 중 최고 높이가 가장 낮은 구역의 중앙에 놓음)을 전제로 한다. 슬롯 인터페이스(`ReserveSlot`, `CrateStatus`)의 의미 변경은 6.2에 ⚠로 모았다.

---

## 1. 목표

1. 적재 로봇 A/B의 상자 내부를 깊이 카메라로 찍어 **구역별 최고 높이**를 얻는다.
2. 이 높이로 다음 딸기를 놓을 구역을 고르고(11단계), 놓은 뒤 실제로 상자에 들어갔는지 확인한다(12단계).
3. 측정이 사이클 시간을 늘리지 않게 하고, 믿을 수 없는 측정으로 판단하지 않게 한다.

---

## 2. 확정 결정

### 2.1 결정 목록

| # | 항목 | 결정 | 근거 |
|---|---|---|---|
| C1 | 적재 방식 | 상자별 고정 격자 → 구역별 최고 높이 측정 → 가장 낮은 구역의 **중앙**에 놓음 | 슬롯 장부는 굴러간 딸기를 반영하지 못함 |
| C2 | 구역 격자 | 상자 중심 기준 **9 cm × 9 cm** 고정. 구역 **중심점**이 충돌 띠 밖일 때만 생성. 농장 상자는 모두 같은 크기이므로 **1회 계산** | 그리퍼는 중심점으로만 내려가므로 셀 전체 판정은 공간 낭비 (10 cm 격자, 40×30 상자 예: 셀 전체 1개 vs 중심점 4개). 10 cm는 570 × 370 상자에서 바깥 열 여유가 1.4 mm뿐이라 9 cm로 줄임 (9.1) |
| C3 | 충돌 띠 폭 | RG2 **최대 개방** 평면 크기 147 × 86 mm(반폭 73.6 / 42.8 mm, URDF 계산) + 안전 여유 10 mm(여유 5 + 위치 오차 5) → 벽에서 **84 / 53 mm** | 개방 상태와 무관하게 충돌하지 않는 보수적 기준 |
| C4 | 적재 로봇 | **MiR250** (800 × 580 × 300 mm, 상판 면적 = 차체 면적, 최대 250 kg) | v3 5.5.3 |
| C5 | 상자 방향 | 상자 긴 변을 MiR 길이 방향(X)에 맞춰 적재. 상자 인계도 X 방향 **(가정)** | v3 재도킹 규칙(접근 반대 방향 후퇴)과 일치 |
| C6 | 카메라 위치 | MiR **측면(±Y) 가운데 마스트**. 카메라는 상자 긴 변 테두리 바깥 약 2.5 cm 위에서 상자 중심 쪽으로 기울임. A/B 같은 구조 | 앞뒤 끝은 팔 접근·상자 인계 경로. 테두리 위에 있으면 벽 가림이 사실상 없음 |
| C7 | 카메라 높이 | 상자 바닥 위 **0.5~0.7 m** 중에서 Isaac Sim 충돌 검사 후 결정 (보류) | 측면 배치의 남은 위험은 전완과의 간섭 |
| C8 | 기종 | **Intel RealSense D435** (최소 거리 0.28 m, 깊이 화각 87° × 58°). 손목 카메라는 D455 그대로 | 0.5~0.7 m 전 구간에서 사용 가능. D455는 0.5 m에서 최소 거리(0.52 m) 미달 |
| C9 | 상자 좌표계 | `<r>/crate_seat`: 원점 = 상자 안쪽 바닥면 중심, X = MiR 길이 방향, Y = 왼쪽, Z = 위 | 구역 중심·카메라·태그 위치가 모두 이 좌표계의 상수가 됨 |
| C10 | 팔 ↔ MiR 상대 좌표 | v1은 **Isaac Sim 정답 world 좌표**를 별도 채널로 받아 계산. 보정은 나중에 끼워 넣을 수 있게 제공 노드 하나로 모음 | 시뮬레이션에서는 오차 0. Nav2 TF(태원 파트)는 건드리지 않음 |
| C11 | 측정 시점 | 연속 판단 없이 **T0(기준) / T1(선택 전, 필요할 때만) / T2(적재 후)** 스냅샷 | T2 한 번이 적재 확인과 다음 선택을 함께 맡아 사이클 시간 증가 없음 |
| C12 | 정확도 목표 | 구역 높이 **±5 mm**. 보정 모델(캘리브레이션 표, 거리별 바이어스 보정)은 쓰지 않음 | 적재 확인 기준 11 mm가 가장 엄격한 요구 (8.2) |
| C13 | 높이 계산 | 3D 역투영 → **T0 빈 상자 바닥 평면까지의 거리**. 깊이 차분은 쓰지 않음 | 측면 비스듬한 시선에서 깊이 차분은 최대 +17 mm 오차 (8.3) |
| C14 | 구역 높이 | 5 mm 격자 최댓값 → 그림자 보수적 채움 → 3×3 중앙값 → 구역 최댓값 − T0 구역 편향 | p95는 딸기 1개의 꼭대기를 놓침 |
| C15 | 보강 1~3단 | ① RealSense 설정·필터(실기) ② **RGB 딸기 마스크로 깊이 거르기** ③ **깊이 변화 + 새 인스턴스 위치로 적재 이중 확인** | 깊이만 쓴 point cloud는 바닥 노이즈·경계 튐으로 지저분함 (8.5) |

### 2.2 검토했다가 채택하지 않은 안

| 안 | 채택하지 않은 이유 |
|---|---|
| 손목 카메라로 상자 관찰 | 사이클마다 1~2 s 추가, 매달린 딸기가 시야를 가림, D455 최소 거리 때문에 후방 B 도달 곤란. **카메라 장애 시 대체 수단 후보**로 남김(5.4) |
| 수확 로봇 본체에 카메라 | 도킹할 때마다 상자와의 상대 위치가 바뀜, 상자 밖에서 비스듬히 봐서 벽 가림 발생, 팔 간섭 큼 |
| 팔 반대편 끝(X 끝) 마스트 | 팔 간섭은 작지만 시선이 더 비스듬함(43° vs 33°), 딸기 더미 그림자 55 mm vs 39 mm, A/B 마스트 위치가 서로 반대 |
| 셀 전체가 충돌 띠 밖일 때만 구역 생성 | 같은 안전 수준에서 구역 수만 크게 줄어듦 |
| DB에 저장한 로봇 좌표 + 고정 오프셋으로 팔 목표 계산 | DB 값은 각 로봇의 추정값이라 실제 위치를 보장하지 않음. v3 `LD18`("조회 결과는 제어 명령으로 사용하지 않음")과 충돌 |

---

## 3. 기하와 수치

### 3.1 상자와 구역 (예시: 600 × 400 상자, 안쪽 약 570 × 370 mm, 9 cm 격자)

- 구역: **15개 (X 5 × Y 3)**, 중심 X ∈ {0, ±0.09, ±0.18} m, Y ∈ {0, ±0.09} m (`crate_seat` 기준)
- 바깥 열 여유 21.4 mm, 위·아래 줄 여유 42.2 mm. 안쪽 X가 550 mm보다 작으면 그리퍼를 90° 돌려(개방 방향 Y) 15구역 유지, 안쪽 465.6 × 347.2 mm까지 가능 (9.2)
- 실제 상자 안쪽 치수(바닥·위쪽)를 실측해 다시 계산한다. ⚠ 합의 필요

| 상자 안쪽 크기 | 중심점 기준 구역 수 |
|---|---|
| 40 × 30 cm | 9 |
| 50 × 35 cm | 15 |
| 57 × 37 cm (600 × 400 상자) | 15 |
| 60 × 40 cm | 16 (짝수형 배치, 9.2) |

### 3.2 카메라 높이별 수치 (D435, 테두리 바깥 2.5 cm)

먼 구역 오차는 이론 노이즈 × 3을 실제 환경 값으로 잡았다. 판정 기준은 11 mm(딸기 최소 높이 22 mm의 절반).

| 카메라 높이 | 가장 가까운 거리 (더미 7 cm) | 가장 먼 거리 | 필요 화각 (가로 × 세로) | 먼 구역 오차 |
|---|---|---|---|---|
| 0.5 m | 0.43 m | 0.70 m | 59° × 35° | 약 5.2 mm |
| 0.6 m | 0.53 m | 0.77 m | 51° × 31° | 약 6.4 mm |
| 0.7 m | 0.63 m | 0.85 m | 44° × 27° | 약 7.8 mm |

**컬러 정렬 시 유효 화각 (`camera_model.py` 확인):** 깊이를 컬러 영상에 정렬하면(RGB 마스크용, 8.5 ②) 유효 화각이 깊이 87° × 58°가 아니라 **컬러 약 69° × 42°**로 좁아진다. 카메라를 상자 안쪽 바닥 중심으로 향했을 때:

| 카메라 높이 | 바닥 네 모서리 | 테두리(깊이 0.1 m) 네 모서리 |
|---|---|---|
| 0.5 m | 화면 안 | **네 모서리 모두 화면 밖** — 가까운 쪽(카메라 쪽)은 좌우로, 먼 쪽도 위로 1~14 px 밖 (Isaac 확인, 아래) |
| 0.6 m | 화면 안 | 화면 안 |
| 0.7 m | 화면 안 | 화면 안 |

0.5 m로 정해지면 테두리 점검을 보이는 테두리 변만으로 하거나, 컬러를 깊이에 정렬하는 방향으로 바꾼다 ⚠ (`test_camera_model.py`의 `test_design_*`).

**Isaac 확인 (2026-12-11, `isaac/crate_scene.py --check`):** 렌더 영상 기준 테두리 윗면 모서리 8점(안쪽 4 + 바깥 4)이 화면 안에 드는 수는 0.5 m **0/8**, 0.6 m 8/8(최소 여유 19.4 px), 0.7 m 8/8(47.0 px). 0.5 m에서 바닥 네 모서리는 화면 안이고 T0 바닥·벽 점검(`check_empty_crate`)은 세 높이 모두 통과했다. Isaac RTX는 정사각 픽셀이라 수평 69.4°에 맞추면 세로 화각은 42.8°가 된다 (fx = fy = 612.3 px).

### 3.3 팔 ↔ MiR 위치 오차와 구역 수

`positioning_error_m`(그리퍼 여유에 더하는 위치 오차)에 따른 구역 수 (570 × 370, 9 cm 격자 기준):

| 위치 오차 | 구역 수 | 해당하는 방법 |
|---|---|---|
| ±5 mm | 15 | Isaac 정답값(v1), 태그 보정 |
| ±20 mm | 15 | |
| ±30 mm | 9 | |
| ±50 mm | 8 | AMR 지도 기반 위치 추정만 사용 |

---

## 4. 구조

### 4.1 TF 트리

```text
map  (= house 전체 좌표 = Isaac world 원점)
 ├─ odom ─ base_link (수확 로봇, Nav2 소유) ─ m0609_base ─ … ─ m0609_tcp
 └─ robot_a/odom ─ robot_a/base_link (MiR250, Nav2 소유)
                    ├─ robot_a/crate_seat               고정, URDF (상자 중심 원점)
                    │    └─ crate_<crate_id>            상자 고정 중에만 /tf 10 Hz 발행
                    └─ robot_a/crate_cam_link           고정, 마스트 설치 시 1회 측정
                         └─ robot_a/crate_cam_depth_optical_frame   카메라 드라이버 발행
```

- `crate_<crate_id>`는 v3 문서와 맞추기 위한 별칭이다. `/tf_static`이 아니라 `/tf`로 발행해, 상자가 빠지면 자동으로 만료되게 한다.
- 팔 ↔ 상자 변환은 이 TF 트리의 Nav2 추정값을 쓰지 않고, 4.3의 제공 노드가 정답값 채널로 계산한다.

### 4.2 노드와 파일 (제안)

| 파일 | 실행 위치 | 역할 |
|---|---|---|
| `zone_grid.py` | 라이브러리 | 상자 크기·그리퍼 크기로 고정 격자 생성(C2, C3). 상자 종류별 YAML 저장 |
| `height_map.py` | 라이브러리 | 역투영, 바닥 평면 맞춤, 5 mm 격자, 그림자 채우기, 구역 높이, 적재 판정 (8.4) |
| `crate_segmenter.py` | 라이브러리 | 딸기 마스크·인스턴스 생성. `mask_source` = `gt_semantic` / `hsv` / `model` (8.5) |
| `crate_height_mapper.py` | 로봇별 (A/B 탑재 PC) | 측정 요청 처리, 유효 조건 검사, 위 두 라이브러리 호출, 결과 발행 |
| `depth_noise_injector.py` | Isaac 전용 | Isaac 깊이 영상에 D435 수준 노이즈 주입 (8.6) |
| `crate_pose_provider.py` | 수확 로봇 측 | `m0609_base → <r>/crate_seat` 변환 제공 (`source` 파라미터로 방식 선택) |
| `slot_manager.py` (v3) | 기존 | 슬롯 장부 대신 최신 유효 높이맵으로 구역 선택 (⚠ 6.2) |
| `zone_manager.py` | 수확 로봇 측 (임시) | 위 `slot_manager`의 높이맵판 임시 구현. `/farm/reserve_slot`, `/<r>/crate_status` (9.4 구현 참고) |

**launch (2026-12-11):**
- `launch/crate_robot.launch.py`: 로봇 하나(`/robot_a` 또는 `/robot_b`)의 `crate_height_mapper` + (`sim:=true`) `depth_noise_injector` + (`fake_camera:=true`) 가짜 카메라. 인자 `robot`, `sim`, `fake_camera`, `noise_k`, `require_status`, `config_dir`, `fastdds_profile`. `use_sim_time`은 `sim:=true`이고 가짜 카메라가 아닐 때만.
- `launch/crate_system.launch.py`: 위를 A·B 두 번 + 수확 로봇 쪽 `crate_pose_provider` 하나 (`pose_source`, `pose_provider` 인자).
- **큰 영상 문제 (시험에서 발견):** Fast DDS 기본 공유 메모리 구획(512 KB)에 848×480 영상(컬러 1.2 MB, 깊이 0.8 MB)이 들어가지 않아, **다른 프로세스에서는 `camera_info`만 오고 영상은 0 Hz**였다. 구획을 16 MB로 늘린 프로필 `config/fastdds_large_images.xml`로 15 Hz 확인. launch는 `FASTRTPS_DEFAULT_PROFILES_FILE`이 비어 있으면 이 파일을 자동 지정한다. ⚠ Isaac Sim(발행 쪽)도 같은 환경 변수로 띄워야 한다 — Isaac PC에서 확인 필요.
- 시험: `test/test_launch_plan.py` 5/5 (인자별 띄울 것 목록), `test/ros_smoke_crate_launch.py` 10/10 (실제 `ros2 launch`: 노드 7개, robot_a BASELINE → PRE_SELECT 딸기 2개(노이즈 주입 경유), robot_b BASELINE, 상자 위치 `TF_INVALID`, `sim:=false` 구성, Ctrl+C 종료).

### 4.3 인터페이스 (제안, `strawberry_msgs`에 추가 ⚠)

| 종류 | 이름 | 타입 | 방향 |
|---|---|---|---|
| Service | `/<r>/measure_crate` | `MeasureCrate.srv` | `fleet_manager.py`, `place_controller.py` → `crate_height_mapper.py` |
| Topic | `/<r>/crate_height_map` | `CrateHeightMap.msg` (Reliable) | `crate_height_mapper.py` → `slot_manager.py`, `db_node.py` |
| Topic | `/<r>/crate_cam/aligned_depth_to_color/image_raw`, `/<r>/crate_cam/color/image_raw`, `/<r>/crate_cam/color/camera_info` | `sensor_msgs/Image`, `CameraInfo` | 카메라(Isaac Camera prim 또는 RealSense 드라이버) → `crate_height_mapper.py`. 깊이는 컬러 기준 정렬(RGB 마스크와 픽셀 대응) |
| Topic | `/<r>/crate_cam/semantic_segmentation` | `sensor_msgs/Image` | Isaac 전용 (`mask_source=gt_semantic`) |
| Topic | `/sim/ground_truth/<robot>/pose` | `geometry_msgs/PoseStamped` (`frame_id=map`) | Isaac Sim → `crate_pose_provider.py` (**시뮬레이션 전용**) |
| Topic | `/<r>/crate_pose_in_arm` | `geometry_msgs/PoseStamped` (`frame_id=m0609_base`) | `crate_pose_provider.py` → `motion_planner.py`, `place_controller.py` |

깊이 영상 단위는 v3 1.2 규칙대로 원본을 유지한다(Isaac 32FC1 = m, RealSense 16UC1 = mm). 역투영 후 m로 통일한다.

**구현 (임시 인터페이스, 2026-12-11):**
- 메시지는 팀 합의(7.1 #5) 전까지 임시 패키지 `strawberry_crate_msgs`(ament_cmake)에 둔다. 합의 후 파일 그대로 `strawberry_msgs`로 옮긴다.
  - `CrateHeightMap.msg`: 아래 제안에서 `EventMeta`(미정의) 대신 `request_id`, `zone_collision_height_m`·`grid_hash`·`reused` 추가, `ZONE_VALID`/`ZONE_UNKNOWN` 상수.
  - `MeasureCrate.srv`: `placement_result`에 `QUARANTINED` 추가, 응답에 `stacked` 추가.
- 노드 `strawberry_crate/nodes/crate_height_mapper.py` (`ros2 run strawberry_crate crate_height_mapper --ros-args -r __ns:=/robot_a`).
  - `RobotStatus`·`ConveyorStatus`가 아직 없어 **임시로** `mir_stopped`·`crate_locked`(`std_msgs/Bool`), 무효화 알림 `mir_moved`·`crate_exchanged`·`crate_external_placement`(`std_msgs/Empty`)를 받는다 ⚠
  - 팔 TCP는 TF `<r>/crate_seat ← tcp_frame`(파라미터, 기본 `tcp`). 조회 실패 = 팔 없음.
  - 영상 콜백과 측정 서비스는 콜백 그룹을 나눠 여러 스레드로 돌린다. 측정 잠금을 영상 콜백이 잡지 않게 한다(잡으면 스레드가 모두 막힘 — 시험에서 실제로 발생).
- Isaac 없이 시험: `scripts/fake_crate_camera.py`(합성 장면 + D435 노이즈를 실제 토픽으로 발행) + `test/ros_smoke_crate_height_mapper.py` — BASELINE → PRE_SELECT(새 측정·재사용) → POST_PLACE(OCCUPIED·ROLLED·NOT_FOUND) 10/10. 실제 시간 측정 1회 약 0.85 s (15 fps).

`MeasureCrate.srv` (제안):

```text
# Request
uint8 BASELINE=0
uint8 PRE_SELECT=1
uint8 POST_PLACE=2
uint8 reason
string request_id
string crate_id
int32 target_zone_index      # POST_PLACE에서 확인할 구역, 그 외 -1
float32 timeout_sec          # 기본 3.0 (제안값)
---
# Response
bool success
string error_code
strawberry_msgs/CrateHeightMap map
string placement_result      # POST_PLACE만: OCCUPIED, ROLLED, NOT_FOUND, UNCERTAIN
int32 detected_zone_index    # 높이가 늘어난 구역, 없으면 -1
int32 depth_zone_index       # 깊이 변화로 찾은 구역, 없으면 -1
int32 instance_zone_index    # 새 딸기 인스턴스 중심이 있는 구역, 없으면 -1
```

`CrateHeightMap.msg` (제안):

```text
strawberry_msgs/EventMeta meta
std_msgs/Header header       # frame_id = <r>/crate_seat
string robot_id
string crate_id
string reason                # BASELINE, PRE_SELECT, POST_PLACE
geometry_msgs/Point[] zone_centers
float32[] zone_height_m      # 구역별 최고 높이 (계산 방법은 8.4)
float32[] zone_valid_ratio
uint8[] zone_state           # 0 = VALID, 1 = UNKNOWN (커버리지 부족)
uint16 berry_instance_count  # 마스크에서 센 딸기 인스턴스 수
string mask_source           # gt_semantic, hsv, model
bool valid
bool uncertain               # 안정화 시간 초과 등
string error_code
```

**Isaac 쪽 발행 (I2 구현, Isaac PC 2026-12-11):** `strawberry_crate/isaac/crate_ros_bridge.py`, `crate_scene.py --ros`. 로봇 r = robot_a, robot_b.

| 토픽 | 형식 | 발행 방법 |
|---|---|---|
| `/<r>/crate_cam/color/image_raw` | Image rgb8, 848 × 480 | OmniGraph `ROS2CameraHelper` (rgb) |
| `/<r>/crate_cam/aligned_depth_to_color/image_raw_clean` | Image 32FC1 m (Z 깊이) | 〃 (depth). `depth_noise_injector`가 `…/image_raw`로 |
| `/<r>/crate_cam/semantic_segmentation`, `…/semantic_labels` | Image 32SC1, String(JSON id → class) | 〃 (semantic_segmentation) |
| `/<r>/crate_cam/color/camera_info` | CameraInfo, fx = fy 612.334, cx 423.5, cy 239.5 | Isaac 안 rclpy (helper의 주점 424·240을 쓰지 않음) |
| `/sim/ground_truth/{robot_a, robot_b, harvest}/pose` | PoseStamped, `map` | rclpy. MiR `base_link` 물리 자세. 수확 로봇은 I4 전까지 `--harvest-pose` 자리 임시 ⚠ |
| `/<r>/mir_stopped`, `crate_locked`, `motion_locked` | Bool | rclpy ⚠ 임시. 정지 = 0.5 s 동안 5 mm·0.3° 미만 (`crate_pose.yaml`과 같은 기준) |
| `/<r>/mir_moved` | Empty | rclpy ⚠ 임시. 정지 → 움직임 순간 |
| `/clock` | Clock | OmniGraph `ROS2PublishClock` |

- 컬러·깊이·semantic은 로봇별 render product 하나에서 나와 같은 stamp. 모든 stamp는 Isaac 시뮬레이션 시각. 렌더 15 Hz(물리 60 Hz), 벽시계에 맞춰 RTF 1.0.
- Fast DDS는 Isaac·노드 모두 `config/fastdds_large_images.xml` (UDP만 쓰는 프로필이면 영상 11~22%만 도착). 시험 결과는 코드 요약 7장.

### 4.4 `crate_pose_provider.py`의 `source` 모드

| `source` | 사용 시기 | 계산 |
|---|---|---|
| `ground_truth` | v1 (지금) | Isaac 정답 world 좌표 두 개 + URDF 고정 변환 |
| `ground_truth_noisy` | 강건성 시험 | 정답값에 위치·방향 오차를 일부러 더함 (예: ±2 cm, ±1°) |
| `tag_corrected` | 실기 전환 시 | 고정 오프셋으로 상자 위까지 이동 → 손목 D455 컬러 영상으로 MiR 상판 AprilTag를 보고 잔여 오차 보정 |

- `positioning_error_m`(기본 0.005 m)은 `zone_grid.py`의 여유에 들어간다. 이 값을 바꾸면 구역 격자가 다시 계산된다(상자 종류별 1회 계산 원칙은 유지).
- 두 로봇이 정지하고 잠금을 확보했을 때만 유효로 본다. stamp가 오래됐거나 한 로봇이라도 움직이면 `TF_INVALID`.

**구현:** `core/crate_pose.py` (`CratePoseEstimator`), 노드 `strawberry_crate/nodes/crate_pose_provider.py` (`ros2 run strawberry_crate crate_pose_provider`), 설정 `config/crate_pose.yaml`.
- 수확 로봇 쪽에 하나만 띄워 A·B를 함께 계산한다. 출력 `/<r>/crate_pose_in_arm`(유효할 때만), `/<r>/crate_pose_status`(항상, `""` = 정상, 아니면 `TF_INVALID: 이유`).
- 유효 조건 (제안값): 정답 위치 나이 ≤ 0.2 s, 최근 0.5 s 동안 이동 < 5 mm·회전 < 0.3°(두 로봇 모두), 주행 잠금. 잠금은 `SetMotionLock` 정의 전 **임시로** `/<r>/motion_locked`(`std_msgs/Bool`) ⚠
- `ground_truth_noisy`: 정지할 때마다 상자 기준 x·y 각 ±2 cm, yaw ±1° 균등분포로 한 번 뽑아 그 정지 동안 고정. 움직였다 다시 서면 새로 뽑는다.
- `tag_corrected`: 지정하면 시작할 때 "미구현" 오류.
- ⚠ 고정 변환 `harvest_base_to_arm`, `base_to_crate_seat`는 **예시값** — URDF에서 확인해 넣을 것.
- 시험: `test/test_crate_pose.py` 7/7 (손 계산 대조, 정지 판정, 오래됨·잠금, noisy 분포), `test/ros_smoke_crate_pose_provider.py` 10/10 (가짜 정답 위치 → 출력 위치 = 손 계산값, 주행 중·잠금 해제·끊김 → `TF_INVALID`, noisy 오차 고정).

---

## 5. 측정 동작

### 5.1 측정 시점

| 시점 | 조건 | 하는 일 | v3 위치 |
|---|---|---|---|
| T0 기준 | 새 상자 고정 + MiR 정지 | 바닥 평면 맞춤과 구역 편향 저장(8.4), 테두리 위치 점검(예상 대비 5 mm / 1° 이내, 제안값). 둘 다 통과해야 `READY` | `LE20` → `LE21` 사이 |
| T1 선택 전 | 최신 높이맵이 무효일 때만 | 선택용 높이맵 새로 측정 | `LP5`/`LP7` 앞 |
| T2 적재 후 | 개방 후 팔이 카메라 시야를 벗어났을 때 | 적재 확인(`LP17`) + 다음 선택용 높이맵 저장 | `LP15` 이후 (순서 변경 ⚠) |

T2는 팔이 다음 딸기로 이동하는 동안 수행되므로 사이클 시간에 더해지지 않는다(안정화 최대 1 s + 촬영 약 0.33 s + 계산 10 ms 미만).

### 5.2 유효 조건과 무효화 조건

측정이 유효하려면 모두 만족해야 한다.

| 조건 | 판단 방법 |
|---|---|
| 팔이 카메라 시야 밖 | 팔 링크가 "카메라 시야 ∩ 상자 위 공간" 밖. 간단히: TCP가 카메라보다 높거나 상자 영역 밖으로 일정 거리 이상 |
| MiR 정지, 상자 잠금 | `RobotStatus`, `ConveyorStatus` |
| 흔들림·굴러감 종료 | 연속 프레임 높이 차 3 mm 미만이 될 때까지 대기, 최대 1 s (제안값) |
| 영상 품질 | 프레임 최신, 상자 영역 유효 픽셀 비율 기준 이상 (구역 커버리지 60%, 8.7) |

저장된 높이맵은 다음 중 하나면 무효가 되어 T1을 수행한다.

- 측정 후 MiR이 움직임
- 측정 후 해당 상자에 다른 적재가 있었음
- 상자 교환 (T0부터 다시)
- 측정 후 `max_age` 경과 (30 s, 제안값)

카메라는 계속 켜 둔다(RealSense 재시작에 1~2 s). 판단은 트리거 시점의 스냅샷으로만 하고, 연속 스트림은 모니터링 용도로만 쓴다.

### 5.3 깊이 처리

높이 계산, 구역 높이, 적재 판정, 노이즈 주입은 8장(문제 2)에 정리했다.

### 5.4 예외 처리

| 상황 | 오류 코드 | 처리 |
|---|---|---|
| 팔이 시야를 벗어나지 않음 | `ARM_CLEARANCE_FAILED` (기존) | 타임아웃 후 실패 응답 |
| 1 s 안에 안정되지 않음 | `HEIGHTMAP_UNCERTAIN` (신규) | 마지막 프레임으로 판정, `uncertain=true`. 다음 선택 전 T1 강제 |
| 유효 픽셀 부족, 카메라 끊김 | `CAMERA_INVALID` (신규) | 적재 중단. 대체 수단(손목 카메라 관찰 자세)은 ⚠ 미정 |
| 테두리 점검 실패 | `CRATE_POSE_INVALID` (신규) | `READY` 금지. 상자 재고정 또는 마스트 점검 |
| 팔 ↔ 상자 변환 무효 | `TF_INVALID` (기존) | 적재 진입 금지 |
| 격자 계산 시 구역 0개 | `CRATE_TOO_SMALL` (신규) | 오프라인 오류. 상자 치수·그리퍼 여유 재검토 (9.2) |
| T0 안쪽 벽 위치가 YAML 치수보다 좁음 | `CRATE_POSE_INVALID` | `READY` 금지 (9.5) |

**구현:** `core/crate_measurement.py` (`CrateMeasurementSession`, 설정 `config/crate_measurement.yaml`), 단독 테스트 `test/test_crate_measurement.py`. ROS 노드의 판단 부분만 떼어 냈다. 프레임·시계·로봇 상태는 함수로 주입하고, 노드는 토픽·서비스를 연결만 한다.
- 안정화는 **5프레임 묶음끼리** 비교한다. 단일 프레임은 0.7 m 노이즈(약 5 mm)가 3 mm 기준을 넘기 때문. 정상이면 묶음 두 개(약 0.33 s)로 끝난다.
- 팔이 영상에 보이는 묶음은 건너뛴다(TCP 보고가 틀려도 안전). 안정화 시간 내내 보이면 `ARM_CLEARANCE_FAILED`.
- `PRE_SELECT`는 저장된 높이맵이 유효하면 다시 찍지 않는다 (`reused`). `uncertain` 결과는 저장해도 유효로 보지 않아 다음 선택 전 T1이 강제된다.
- `POST_PLACE`가 실패하면(팔·카메라 등) 저장된 높이맵을 무효로 한다. 적재는 이미 일어났기 때문.
- 비교 기준(T1)이 무효일 때 `POST_PLACE`는 측정만 저장하고 `placement_result = UNCERTAIN`을 돌려준다.
- `MeasureResult.success`는 측정 자체의 성공 여부다. `NOT_FOUND`·`QUARANTINED`도 측정은 성공이며 `error_code`에 `BERRY_DROPPED`·`PLACEMENT_UNCERTAIN`을 싣는다.
- ⚠ `CrateHeightMap.msg`에 구역별 **충돌 높이**(`zone_collision_height_m`) 필드 추가를 제안한다. 구역 선택(9.4 손가락 규칙)에 필요하다.
- T0 전 `PRE_SELECT`·`POST_PLACE` 요청은 `CRATE_POSE_INVALID`("READY 아님")로 거절한다. 전용 코드가 필요하면 팀 합의 ⚠

---

## 6. 흐름도

**컬러 규칙 (v3 1.6):** 🟢 입력 | 🟣 출력 | 🔵 처리 | 🟡 판단 | 🟠 예외. 노드 ID 접두어는 민관 파트 확장이라는 뜻으로 `LC`, 개발 흐름은 `DV`를 쓴다.

### 6.1 측정 서비스 처리 흐름 (`crate_height_mapper.py`)

```mermaid
flowchart TD
    subgraph LC_IN["1. 데이터 수신 및 요청 (Inbound)"]
        LC0[/"측정 요청 수신<br/>파일: crate_height_mapper.py<br/>Service: /robot_a/measure_crate (B 동일)<br/>MeasureCrate.srv; reason=BASELINE / PRE_SELECT / POST_PLACE"/]
        LC1[/"컬러·정렬 깊이·로봇 상태·TF 수신<br/>Topic: /robot_a/crate_cam/color/image_raw, aligned_depth_to_color/image_raw, camera_info<br/>RobotStatus.msg, ConveyorStatus.msg, 팔 링크 TF"/]
        LC0 --> LC1
    end
    subgraph LC_VAL["2. 상태 검증 (Validation)"]
        LC2{"팔 시야 밖·MiR 정지·상자 잠금?"}
        LC3["조건 충족까지 대기<br/>timeout_sec 초과 시 실패<br/>ARM_CLEARANCE_FAILED / MOTION_LOCKED"]
        LC4["안정화 대기<br/>연속 프레임 높이 차 3 mm 미만, 최대 1 s (제안값)"]
        LC5{"시간 안에 안정?"}
        LC6["uncertain=true 표시<br/>HEIGHTMAP_UNCERTAIN<br/>다음 선택 전 T1 강제"]
        LC7{"프레임 최신·유효 픽셀 충분?"}
        LC8["측정 실패<br/>CAMERA_INVALID<br/>적재 중단"]
        LC1 --> LC2
        LC2 -- "No" --> LC3
        LC3 -- "기한 내 재검사" --> LC2
        LC2 -- "Yes" --> LC4 --> LC5
        LC5 -- "No" --> LC6 --> LC7
        LC5 -- "Yes" --> LC7
        LC7 -- "No" --> LC8
    end
    subgraph LC_PROC["3. 처리 (Processing)"]
        LC9["5프레임 중앙값 + 3×3 중앙값<br/>파일: height_map.py<br/>3D 역투영 → crate_seat 좌표 (m)"]
        LC10{"reason = BASELINE?"}
        LC11["바닥 평면 맞춤 + 자세·벽 점검 (5 mm / 1°)<br/>구역 편향 b_z 저장<br/>파일: floor_plane.py, height_map.py"]
        LC12{"테두리·평면 잔차 통과?"}
        LC13["READY 금지<br/>CRATE_POSE_INVALID / CAMERA_INVALID"]
        LC20["RGB 딸기 마스크·인스턴스<br/>파일: crate_segmenter.py<br/>mask_source = gt_semantic / hsv / model"]
        LC14["h = 바닥 평면 거리, 마스크 밖 h = 0<br/>5 mm 격자 최댓값 → 그림자 채우기 → 3×3 중앙값<br/>구역 높이 = 최댓값 − b_z, 커버리지 60% 미만 UNKNOWN"]
        LC15{"reason = POST_PLACE?"}
        LC16["이중 판정<br/>깊이: 증가 ≥ 11 mm 구역<br/>인스턴스: 새 딸기 중심 구역"]
        LC21{"두 신호 일치?"}
        LC22["UNCERTAIN<br/>T1 재측정 1회, 불일치 지속 시 QUARANTINED<br/>PLACEMENT_UNCERTAIN"]
        LC7 -- "Yes" --> LC9 --> LC10
        LC10 -- "Yes" --> LC11 --> LC12
        LC12 -- "No" --> LC13
        LC10 -- "No" --> LC20 --> LC14 --> LC15
        LC15 -- "Yes" --> LC16 --> LC21
        LC21 -- "No" --> LC22
    end
    subgraph LC_OUT["4. 결과 송신 (Outbound)"]
        LC17[/"응답 + 최신 높이맵 발행<br/>Topic: /robot_a/crate_height_map (Reliable)<br/>CrateHeightMap.msg; zone_height_m, zone_state, valid, uncertain<br/>POST_PLACE: OCCUPIED / ROLLED / NOT_FOUND"/]
        LC18[/"DB 기록<br/>구역 높이 배열; 오류 시에만 깊이 영상 GridFS"/]
        LC19[/"실패 응답 + 오류 발행<br/>MeasureCrate success=false<br/>ErrorLog.msg"/]
        LC12 -- "Yes" --> LC17
        LC15 -- "No" --> LC17
        LC21 -- "Yes" --> LC17
        LC22 --> LC17
        LC17 --> LC18
        LC3 -- "기한 초과" --> LC19
        LC8 --> LC19
        LC13 --> LC19
    end
    classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
    classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
    classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
    classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
    classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
    style LC_IN fill:#f8fafc,stroke:#94a3b8
    style LC_VAL fill:#f8fafc,stroke:#94a3b8
    style LC_PROC fill:#f8fafc,stroke:#94a3b8
    style LC_OUT fill:#f8fafc,stroke:#94a3b8
    class LC0,LC1 input
    class LC17,LC18,LC19 output
    class LC4,LC9,LC11,LC14,LC16,LC20 process
    class LC2,LC5,LC7,LC10,LC12,LC15,LC21 decision
    class LC3,LC6,LC8,LC13,LC22 exception
```

### 6.2 v3 4.4 흐름에 들어가는 위치 (⚠ 민관 파트와 합의 필요)

```mermaid
flowchart TD
    LE20{"LE20 빈 상자 존재·잠금·벨트 정지?"}
    LCT0["T0: measure_crate BASELINE<br/>바닥 평면 + 구역 편향 + 테두리 점검"]
    LE21["LE21 도킹 해제 → 복귀 → READY"]
    LP2[/"LP2 A/B 로봇·상자·안전 상태 수신"/]
    LCV{"최신 높이맵 유효?<br/>MiR 이동·다른 적재·max_age 확인"}
    LCT1["T1: measure_crate PRE_SELECT"]
    LP7["LP7 대상 선택·주행 잠금·구역 선택·예약<br/>최저 높이 구역, 동률은 정해진 순서"]
    LP15["LP15 상자 위 이동 → 하강·개방"]
    LCX["신규: 카메라 시야 이탈<br/>상자 위에서 충분히 상승, 복귀는 계속"]
    LCT2["T2: measure_crate POST_PLACE<br/>= v3 LP16"]
    LP17{"LP17 상자 내부 적재 확인?"}
    LE20 -- "Yes" --> LCT0 --> LE21
    LP2 --> LCV
    LCV -- "No" --> LCT1 --> LP7
    LCV -- "Yes" --> LP7
    LP7 --> LP15 --> LCX --> LCT2 --> LP17
    classDef input fill:#D3F9D8,stroke:#2F9E44,stroke-width:2px,color:#123D1E;
    classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
    classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
    classDef newnode fill:#D0EBFF,stroke:#C92A2A,stroke-width:3px,color:#0B2E4F;
    class LP2 input
    class LE21,LP7,LP15 process
    class LE20,LCV,LP17 decision
    class LCT0,LCT1,LCX,LCT2 newnode
```

빨간 테두리는 이 문서로 새로 들어가는 단계다. 기존 v3에서 `LP16`은 `LP15` 바로 뒤에 있지만, 팔이 상자 위에 있는 동안에는 카메라가 상자 안을 볼 수 없으므로 "카메라 시야 이탈" 뒤로 옮긴다.

### 6.3 개발 흐름

이 PC(코딩)와 Isaac Sim PC(테스트)에서 할 일을 나눴다. 이 PC의 라이브러리(1단계)와 Isaac 장면(3단계)은 서로 기다리지 않고 동시에 진행할 수 있다. 상자 실측 치수는 격자 YAML과 Isaac collider에 함께 들어간다.

```mermaid
flowchart TD
    DV0(["설계 확정<br/>문제 1·2·3 (이 문서)"])

    subgraph P0["0. 합의·실측"]
        DVA["팀 합의 (7.1)<br/>메시지·오류 코드, crate_seat 프레임<br/>LP16·T0 순서, CrateStatus 의미, 상자 색"]
        DVB["상자 실측<br/>안쪽 치수 바닥·위쪽, 깊이 80 mm 이상<br/>커터 치수"]
    end

    subgraph P1["1. 이 PC: 라이브러리 (numpy, ROS 없음)"]
        DV1A["zone_grid.py (문제 3)<br/>9 cm 격자, 방향·배치 4조합<br/>구역 YAML + grid_hash"]
        DV1B["height_map.py (문제 2·3)<br/>역투영, 바닥 평면, 5 mm 격자, 그림자 채움<br/>구역 높이, 구역 선택 9.4, 이중 판정"]
        DV1C["crate_segmenter.py (문제 2)<br/>hsv 마스크·인스턴스"]
        DV1D["단위 테스트<br/>합성 깊이 영상 + 노이즈 k=3<br/>구역 높이 ±5 mm, 적재 판정, 570×370 → 15구역"]
    end

    subgraph P2["2. 이 PC: ROS 2 노드"]
        DV2["메시지 추가<br/>CrateHeightMap.msg, MeasureCrate.srv"]
        DV4["노드<br/>crate_height_mapper.py, depth_noise_injector.py<br/>crate_pose_provider.py (source=ground_truth)<br/>slot_manager.py 구역 선택 연동"]
    end

    subgraph P3["3. Isaac PC: 장면 (문제 1)"]
        DV3["MiR250 + 컨베이어 상판 + 상자 collider<br/>마스트 + D435 prim (컬러·정렬 깊이·semantic)<br/>딸기 강체 (semantic 라벨), 정답 pose 발행"]
    end

    subgraph P4["4. Isaac PC: 시험"]
        DV5["단독 시험 (문제 2)<br/>T0 바닥 평면·테두리 점검, mask_source=gt_semantic<br/>손으로 놓은 딸기, 노이즈 주입 → ±5 mm"]
        DV6["팔 연동 시험 (문제 1)<br/>마스트 높이 0.5 / 0.6 / 0.7 m 충돌 검사"]
        DV7{"전완과 카메라 충돌 없음?"}
        DV8["마스트 높이·바깥 오프셋 조정"]
        DV9["통합 시험 (문제 3 + v3 4.4)<br/>PlaceBerry: T1·T2, 구역 순서, 2층 h_full<br/>FULL → LP25 상자 교환, DB 기록"]
        DV14{"DamageMonitor<br/>낙하 50 mm·힘 3 N 이내?"}
        DV15["놓는 높이·h_full 재검토"]
    end

    subgraph P5["5. 분할 모델 (문제 2)"]
        DV12["Replicator 합성 데이터<br/>딸기 배치·조명 무작위, 자동 라벨"]
        DV13["YOLOv8-seg 학습·등록<br/>v3 4.5 TR 흐름, mask_source=model"]
    end

    DV10["강건성 시험<br/>위치 오차 키우기 (ground_truth_noisy)<br/>노이즈 배수 k 키우기, hsv vs model 비교"]
    DV11[/"산출물<br/>마스트 높이, positioning_error_m, 8.7 수치 확정<br/>실기 전환 시 tag_corrected 필요 여부 판단"/]

    DV0 --> DVA
    DV0 --> DVB
    DV0 --> DV1A
    DV0 --> DV1C
    DV0 --> DV3
    DVB -. "실측 치수" .-> DV1A
    DVB -. "실측 치수" .-> DV3
    DV1A --> DV1B --> DV1D
    DV1C --> DV1D
    DVA --> DV2 --> DV4
    DV1D --> DV4
    DV3 --> DV5
    DV4 --> DV5 --> DV6 --> DV7
    DV7 -- "No" --> DV8 --> DV6
    DV7 -- "Yes" --> DV9 --> DV14
    DV14 -- "No" --> DV15 --> DV9
    DV14 -- "Yes" --> DV10
    DV3 --> DV12 --> DV13 --> DV10
    DV10 --> DV11

    classDef output fill:#E5DBFF,stroke:#7048E8,stroke-width:2px,color:#2B1A66;
    classDef process fill:#D0EBFF,stroke:#1C7ED6,stroke-width:2px,color:#0B2E4F;
    classDef decision fill:#FFF3BF,stroke:#E0B000,stroke-width:2px,color:#4D3A00;
    classDef exception fill:#FFD8A8,stroke:#E8590C,stroke-width:2px,color:#5C2400;
    class DV0,DVA,DVB,DV1A,DV1B,DV1C,DV1D,DV2,DV3,DV4,DV5,DV6,DV9,DV10,DV12,DV13 process
    class DV7,DV14 decision
    class DV8,DV15 exception
    class DV11 output
```

**단계별 완료 기준**

| 단계 | 장소 | 완료 기준 |
|---|---|---|
| 0. 합의·실측 | 팀 | 7.1 항목 합의, 상자 안쪽 치수·깊이·커터 치수 확보 |
| 1. 라이브러리 | 이 PC | 570 × 370 → 15구역, 충돌 창이 벽 안쪽, 합성 영상에서 구역 높이 ±5 mm, 적재 판정 정답 |
| 2. ROS 2 노드 | 이 PC | `colcon build` 통과, 녹화 데이터(rosbag)나 합성 토픽으로 서비스 응답 확인 |
| 3. Isaac 장면 | Isaac PC | 컬러·정렬 깊이·semantic 토픽과 정답 pose 발행, 상자 collider가 `crate_seat`와 일치 |
| 4. 시험 | Isaac PC | 단독 ±5 mm, 전완 충돌 없는 마스트 높이, 상자가 `FULL`까지 2층으로 채워지고 손상 기준 이내 |
| 5. 분할 모델 | Isaac PC + 학습 PC | `model` 마스크가 `gt_semantic` 대비 적재 판정 결과가 같음 |
| 강건성·산출물 | Isaac PC | 판정이 처음 틀리는 위치 오차·노이즈 배수 확인, 8.7 수치와 마스트 높이 확정 |

---

## 7. 추가 고려 사항

### 7.1 팀 합의가 필요한 항목 (v3 9장에 추가 제안)

| # | 항목 | 관련 파트 | 이 문서의 가정 |
|---|---|---|---|
| 1 | 슬롯 모델 → 높이맵 구역 모델 전환. `ReserveSlot.requested_slot_index=-1`은 최저 높이 구역 자동 선택, `slot_index`는 구역 번호, `slot_pose.z`는 구역 높이 | 민관 | 인터페이스 형식은 유지, 의미만 변경 |
| 2 | `CrateStatus.capacity`·`remaining_slots`의 새 의미. 제안: `zone_count`·`eligible_zones` 추가, 관계식 폐기 (9.5) | 민관 | `h_full` = 70 mm(2층). 상자당 약 15~30개 (구역 15 × 1~2개) |
| 3 | `LP16`을 "카메라 시야 이탈" 뒤로 이동 (6.2) | 민관, 문혁 | 변경 필요 |
| 4 | `LE20` 뒤 T0 측정을 `READY` 조건에 추가 | 민관 | 추가 필요 |
| 5 | `strawberry_msgs`에 `CrateHeightMap.msg`, `MeasureCrate.srv` 추가, 오류 코드 4개 추가 | 전체 | 4.3, 5.4 |
| 6 | `<r>/crate_seat` 프레임 추가 | 전체 | 4.1 |
| 7 | 팔 ↔ MiR 상대 좌표는 v1에서 시뮬레이터 정답값 사용 (**시뮬레이션 전용 가정**), 실기 전환 시 `tag_corrected` 필요 | 민관, 태원 | 4.4 |
| 8 | 상자 인계 방향 X (MiR 길이 방향) | 민관 | (가정) |
| 9 | 상자 색: 빨강·초록과 대비, 검정 금지 (파랑·밝은 회색) | 민관, 전체 | 8.5 ① |
| 10 | 상자 분할 모델(YOLOv8-seg)을 v3 4.5 학습·모델 관리 흐름에 추가 | 전체 (4.5 담당 미정) | `model_target`에 상자 분할 추가 |
| 11 | **상자 크기 충돌.** `strawberry_sim/robot_a_conveyor_설계.md`·`crate_fill_monitor.py`는 400 × 260 × 100 mm 상자 1개를 가로로 싣는다(M0609 도달 거리 때문). 이 문서는 **600 × 400 상자(안쪽 570 × 370)를 MiR 길이 방향으로 유지하기로 결정** (2026-12-11). 400 × 260이면 9 cm 격자로 구역 4개뿐이다 | 적재 로봇 설계, 민관 | 600 × 400 유지. 적재 로봇 쪽 상자 배치·팔 도달 거리 재검토 필요, `crate_fill_monitor.py`(1 cm 격자 자유 배치)와 이 패키지 중 무엇을 쓸지 정리 필요 |

### 7.2 아직 정하지 않은 수치

| 항목 | 현재 값 | 정하는 방법 |
|---|---|---|
| 상자 모델·안쪽 치수(바닥·위쪽)·깊이 | 600 × 400 예시 | 팀 결정 + 실측 → `zone_grid.py` 재실행 |
| 컨베이어 상판 모듈 높이 | 미정 (Isaac 장면은 팀 `RobotAConfig.module_h` 0.20 m, `--module-h`로 변경) | 모듈 선정 → 마스트 전체 높이 |
| 마스트 높이 | 0.5~0.7 m (`config/crate_cam.yaml` 예시 0.6 m) | Isaac 충돌 검사 (DV6). 0.5 m는 컬러 정렬 시 테두리 모서리가 화면 밖 (3.2) |
| 마스트 측면 (+Y / −Y) | 수확 베드 반대편 권장 (Isaac 장면·`crate_cam.yaml`은 +Y 가정, `--mast-side`) | 통로·베드 배치 확인 |
| 허용 층수 `h_full` | **70 mm (2층, 확정)** | 눌림 손상은 Isaac `DamageMonitor`·실기에서 확인 |
| `positioning_error_m` | 0.005 m | 강건성 시험 (DV10) |
| `max_age`, 안정화 3 mm / 1 s, 테두리 5 mm / 1°, `timeout_sec` 3 s | 제안값 | Isaac 시험 후 조정 |
| 깊이 처리 수치 (평면 잔차, 판정 11 mm, δ, 그림자 창, 커버리지, k) | 8.7 제안값 | Isaac 강건성 시험 (DV10) |

### 7.3 Isaac Sim 구현 시 확인할 것

- MiR250 모델: 공식 에셋이 없으면 800 × 580 × 300 mm 상자 형태로 대체해도 측정 시험에는 충분하다.
- 상자 collider: 벽 두께와 안쪽 바닥 높이를 `crate_seat` 원점(안쪽 바닥면 중심)과 정확히 맞춘다.
- 딸기 강체: `ws/src/djshs2017/strawberry_sim/strawberry_mesh.py` 메쉬에 convex 분해 collider를 붙여야 쌓이고 굴러가는 모습이 재현된다.
- D435 Camera prim: 깊이 해상도 848 × 480, 화각 87° × 58°에 맞춘 intrinsics. 렌더 주기가 측정 대기 시간(1 s 안정화)과 맞는지 확인 (I2: 15 Hz).
- Isaac 깊이 영상은 노이즈가 없으므로, `depth_noise_injector.py`를 거치지 않으면 8장 처리가 검증되지 않는다.
- 깊이는 컬러 기준으로 정렬해 발행하고(RGB 마스크와 픽셀 대응), 딸기 prim에 semantic 라벨을 붙여 `gt_semantic` 마스크와 Replicator 학습 데이터에 쓴다.
- 정답 pose 발행: OmniGraph로 수확 로봇·MiR prim의 world pose를 `/sim/ground_truth/<robot>/pose`로 발행. Nav2가 쓰는 `/tf`와 섞이지 않게 한다.
- 손목 D455와 상자 D435의 IR 프로젝터 간섭은 시뮬레이션에서는 재현되지 않는다.
- D435 화각 87° × 58°는 깊이 센서 원래 값이다. 깊이를 컬러에 정렬해 쓰므로 Isaac 카메라는 **컬러 화각 69.4°(수평)**로 만든다 (3.2).

**구현 (I1, Isaac PC 2026-12-11):** `ws/src/djshs2017/strawberry_crate/isaac/crate_scene.py`(장면), `isaac/crate_scene_layout.py`(치수·자세 계산, 단독 시험 `test/test_isaac_scene_layout.py` 9/9). Isaac Sim 5.1.0, 팀 MiR250 URDF USD.

- prim 경로: `/World/<r>/MiR250/base_link/{crate_module, crate_seat/{crate, mast, crate_cam}}`, 딸기 `/World/berries/berry_<n>/{body, calyx, collision}`. 상자·마스트·카메라는 MiR `base_link` 강체의 자식이라 MiR와 함께 움직인다 (상자 잠금 상태, 교환은 아직 없음).
- MiR 윗면은 팀 값 0.300 m를 쓴다 (사용자 결정). 팀 URDF로 만든 USD 메시의 경계상자는 차체 0.303 m, 레이저 덮개 0.3071 m, URDF `surface` 관절은 0.352 m로 자료마다 다르다 ⚠. 이 값으로 `base_link → crate_seat` = (−0.004485, 0, 0.51) m — `config/crate_pose.yaml`도 I3 뒤 이 값으로 바꿨다 (이전 예시값 0.55, 사용자 결정 2026-12-11).
- 카메라 prim은 `crate_seat`의 자식이고 장착값은 `crate_cam.yaml`에서 읽는다. `--mast-height`·`--mast-side`가 YAML과 다르면 장면을 만들지 않는다 (측정 노드가 YAML로 역투영하므로).
- 확인 결과 (`--check`, 노이즈 없는 렌더): 안쪽 바닥 윗면 = `crate_seat` z 0 (오차 0.000 mm), 카메라 장착 = YAML (0.000 mm, 0.0000°), 깊이 `distance_to_image_plane` float32 m, 패키지 `camera_model`로 역투영한 바닥 z RMS 0.000 mm, T0 `check_empty_crate` 통과, 정답 딸기 중심 투영이 semantic 딸기 픽셀과 6/6 일치, semantic 라벨 `strawberry`·`calyx` 분리 (주석기 id 3, 2). 상세는 코드 요약 7장, 문제는 8.7.

**구현 (I2, Isaac PC 2026-12-11):** `isaac/crate_ros_bridge.py`(발행, 순수 함수 단독 시험 `test/test_isaac_ros_logic.py` 6/6), `isaac/run_crate_scene.sh`(Isaac 실행 환경), `crate_scene.py --ros`. 토픽은 4.3 끝의 표.

- 렌더 주기 15 Hz (rendering_dt 1/15 s, 물리 1/60 s). 측정 안정화 1 s 동안 15프레임.
- `test/ros_smoke_isaac_topics.py`(Isaac을 하위 프로세스로 띄워 20 s 수신): 양쪽 `fastdds_large_images.xml`이면 **14/14** — 영상 6개 15.00 Hz·수신 100%·RTF 1.000, encoding rgb8/32FC1/32SC1, K 일치, 세 영상 같은 stamp 300/300, 정답 pose 오차 0.18 mm 이하, 상태 토픽 true, DDS를 거친 깊이로 T0 통과(바닥 z RMS 0.000 mm), semantic strawberry id 3. `.bashrc` UDP 프로필이면 9/14 (영상 수신 11~22%).
- I3에서 확인 (아래 I3 블록).

**구현 (I3, Isaac PC 2026-12-11):** `isaac/crate_test_control.py`(실행 중 딸기 놓기·치우기·조회, `/sim/crate_test/cmd`·`result` String JSON, 단독 시험 `test/test_isaac_test_control.py` 8/8), `crate_scene.py --berry-pool N`, 시험 `test/ros_smoke_isaac_place.py` 12/12, `test/ros_smoke_isaac_measure.py` 33/33.

- 노드를 Isaac 영상에 그대로 붙임: `crate_system.launch.py sim:=true` (노이즈 주입 → 측정 A·B → `zone_manager`). 딸기 클래스 id는 `semantic_labels`에서 읽어 설정 `berry_semantic_ids`에 넣는다 (노드 자동 읽기는 미구현).
- 정확도 (DV5): `gt_semantic`, 노이즈 k = 0·3·5 모두 명확 딸기 구역 최대 오차 0.95 / 1.04 / 4.17 mm (±5 mm 안), 빈 구역 0.00 mm, UNKNOWN 0. 노이즈 주입은 |차이| 중앙값 0 / 3.1 / 5.2 mm로 들어감. T0 빈 상자 A·B 통과.
- T2: 목표 구역 `OCCUPIED`, 굴러간 딸기 `ROLLED`(정답 구역), 안 놓음 `NOT_FOUND`. 쌓으려던 딸기는 굴러 내려감 (물리).
- 채우기: `CRATE_FULL`까지 틀린 판정 0. 다만 같은 구역 둘째 딸기는 최고 높이가 안 바뀌어 깊이·인스턴스 신호가 갈리고 모두 `QUARANTINED` (확정 15 + 격리 14로 가득 참). → 옆자리 예외(8.5 ③)를 넣은 뒤: 격리 0, 처음 35번 놓기 틀린 판정 0이지만, 누운 딸기 한 층이 구역 높이 34 mm(가득 참 기준)를 거의 넘지 않아 80개를 놓아도 `CRATE_FULL`이 안 나오고 빽빽해진 뒤(36번째부터) 틀린 판정 7 → **구역당 개수 상한 2 (9.4)** 를 넣은 뒤: 32번 놓고 `CRATE_FULL`, 틀린 판정 0, 격리 0, 장부 loaded 32 = 실제 32 (코드 요약 8.7 ⑳·㉑).
- 팔 기준 상자 위치: 장면 값 (−0.004485, 0, 0.51)이면 정답과 0.00 mm (예시값 0.55는 40 mm 어긋나서 `crate_pose.yaml`을 장면 값으로 변경, 상판 높이는 실기에서 다시).
- 멈춤 판정은 Isaac `RigidPrim` 속도가 멈춘 딸기에서도 0이 아니어서 자세 기준(0.5 s 동안 1 mm)으로 바꿈.
- HSV: 실행마다 딸기 색이 달라(분홍빛 채도 0.40 / 빨강 0.60) IoU 0.00~0.07 또는 0.53~0.72 ⚠ 문턱값·재질 정리 필요. 상세는 코드 요약 7장, 8.7 ⑭~⑲.
- 남은 것: 팔 충돌·마스트 높이 (I4, DV6~DV8), 강건성 (I5, DV10).

### 7.4 실기로 옮길 때 다시 볼 것

| 항목 | 내용 |
|---|---|
| 팔 ↔ MiR 상대 좌표 | `tag_corrected` 모드 구현 (MiR 상판 AprilTag + 손목 D455 컬러 영상). 대안: 기구적 결합, MiR 공급사 마커 도킹 |
| 센서 설정 | High Accuracy 프리셋, 848 × 480, spatial·temporal 필터, hole filling 금지 (8.5 ①) |
| 분할 모델 | Replicator 합성 데이터로 학습한 모델의 실제 영상 성능 확인. 필요하면 실제 사진을 조금 섞어 재학습 |
| 깊이 품질 부족 시 | 학습 기반 스테레오(FoundationStereo 등) 검토. GPU·IR 스트림 필요 |
| 햇빛 | 비닐하우스 직사광은 IR 패턴을 약하게 만듦. 차광 검토 |
| 습기·먼지 | 렌즈 오염·결로 감시(유효 픽셀 비율). 필요하면 D457(IP65, GMSL 연결) 검토 |
| IR 간섭 | 손목 D455와 상자 D435가 동시에 상자를 비추지 않게 측정 시점 분리 |
| 통로 높이 | MiR 300 mm + 상판 + 마스트로 지면에서 1 m 이상. 재배 베드·늘어진 잎과의 간섭 확인 |
| 진동 | 정지 직후 마스트 흔들림. 안정화 판정 수치 재조정 |
| 카메라 장애 대체 수단 | 손목 카메라 관찰 자세로 대신 측정할지, 적재를 중단할지 결정 |

---

## 8. 깊이 정확도와 처리 (문제 2)

### 8.1 결론

- 딸기 높이를 정확히 잴 필요는 없다. **구역 높이 ±5 mm**면 충분하고, 보정 모델은 쓰지 않는다.
- 단, 측면에서 비스듬히 보므로 **3D 역투영 + 바닥 평면 거리**는 필수다. 이것은 보정이 아니라 기본 좌표 변환이다.
- 깊이만 쓰면 바닥 노이즈와 경계 튐 때문에 point cloud가 지저분하므로, **RGB 딸기 마스크로 깊이를 거르고**, 적재 확인은 **깊이와 인스턴스 두 신호**로 한다.

### 8.2 필요한 정밀도

| 용도 | 허용 오차 | 근거 |
|---|---|---|
| 적재 확인 (T2 전후 비교) | **±5 mm** (가장 엄격) | 판정 기준 11 mm(딸기 최소 높이 22 mm의 절반). 전후 두 측정 오차가 합쳐짐 |
| 구역 고르기 | ±5 mm | 동률 허용폭 δ = 5 mm 안의 순위 착오는 무해 |
| 놓는 높이 | ±20 mm | 측정 높이 + 30 mm에서 개방. 낮게 재도 30 mm까지는 닿지 않고, 높게 재도 낙하 50 mm 제한 안 (`harvest_utils.DamageMonitor.drop_limit`) |

### 8.3 오차 원인과 대응 (카메라 높이 0.5~0.7 m, 상자 안쪽 570 × 370 mm)

| 원인 | 크기 | 대응 |
|---|---|---|
| 비스듬한 시선 (깊이 차분을 쓸 경우) | 70 mm 더미에서 +17 / −5 mm (0.5 m), +9 / −3 mm (0.7 m) | 3D 역투영 후 바닥 평면 거리 → 0 |
| 마스트 장착 기울기 | 1°에 상자를 가로질러 약 7 mm | T0 바닥 평면 맞춤으로 흡수 |
| 랜덤 노이즈 | 픽셀당 이론 0.8~2.2 mm, 실제 약 3배 | 구역당 3,600~6,300 픽셀, 5프레임 중앙값 + 3×3 중앙값 |
| 최댓값의 양(+) 편향 | 노이즈 2~3 mm에서 구역 최댓값 +6~9 mm | RGB 마스크 밖은 높이 0 고정, 남은 편향은 T0 구역 편향 b_z로 뺌 |
| 깊이 스케일 오차 (1~2%) | 70 mm 더미에서 약 1 mm | 무시 |
| 경계 튐 (flying pixel) | 수십 mm 스파이크 | 마스크를 1~2 px 줄인 안쪽만 사용, 3×3 중앙값, h < −10 mm 버림 |
| 더미 뒤 그림자 | 19~39 mm | 카메라 쪽 60 mm 창의 최댓값으로 보수적 채움 |
| 측정 불가 픽셀 | 영상마다 다름 | 구역 커버리지 60% 미만이면 `UNKNOWN` |
| Isaac 깊이에 노이즈 없음 | 시뮬레이션이 낙관적 | `depth_noise_injector.py` (8.6) |

### 8.4 처리 알고리즘 (`height_map.py`)

**처음 한 번 (상자 종류·마스트 확정 시):** 카메라 내부 파라미터, 카메라 → `crate_seat` 변환, 구역 격자(문제 3), 5 mm XY 격자, 구역별 측정 창(9 cm 칸)과 충돌 창(그리퍼 157 × 96 mm, 9.3)을 준비한다.

**T0 (빈 상자):**

1. 5프레임 픽셀별 중앙값 (5장 중 3장 이상 유효한 픽셀만)
2. 3×3 중앙값 필터
3. 3D 역투영 → `crate_seat` 좌표
4. 벽에서 20 mm 이상 떨어진 바닥 점(|z| < 15 mm)으로 평면 맞춤 → 잔차 5 mm 초과 점을 빼고 다시 맞춤. 점 1,000개 미만이거나 잔차 RMS > 3 mm (제안값)이면 `CAMERA_INVALID`
5. 자세·벽 점검 (5.1, 9.5) → 어긋나면 `CRATE_POSE_INVALID`
   - 바닥: 원점 높이 어긋남 ≤ 5 mm, 기울기 ≤ 1°
   - 안쪽 벽: 바닥 위 20 mm ~ 깊이 − 10 mm, 예상 위치 ±30 mm 안의 점으로 위치(중앙값) ≤ 5 mm, 각도 ≤ 1°
   - 카메라 쪽 벽은 안쪽 면이 보이지 않으므로 점검하지 않는다 (카메라 위치로 판단. 바깥 면을 안쪽 면으로 오인하지 않게). X 벽·Y 벽을 하나씩 이상 봐야 통과
   - 합성 영상 확인: **마스트가 약 0.55° 넘게 기울면** 먼 벽이 5 mm 넘게 밀려 보여 실패한다. 기울기 기준(1°)보다 벽 기준이 먼저 걸리므로 마스트 장착 허용 오차는 사실상 ±0.5°다 ⚠
6. 빈 바닥에 T1/T2의 f~i를 적용한 값을 **구역 편향 b_z**로 저장 (`height_map.py`)

구현: `core/floor_plane.py`, 단독 테스트 `test/test_floor_plane.py` (합성 장면 `test/synthetic_scene.py`)

**T1 / T2:**

| 단계 | 처리 |
|---|---|
| a~c | T0 1~3과 같음 |
| d | RGB 딸기 마스크 생성 (`crate_segmenter.py`, 8.5) |
| e | 높이 h = T0 바닥 평면까지의 거리. **마스크 밖 점은 h = 0**, 마스크 안은 1~2 px 줄인 안쪽만 사용 |
| f | h < −10 mm 버림, 상자 안쪽 밖 버림. 테두리 + 50 mm보다 높은 점이 많으면 팔이 시야에 있다고 보고 측정 무효 |
| g | 5 mm 격자 칸마다 최대 h |
| h | **그림자 채우기**: 빈 칸은 카메라 쪽(+Y) 60 mm 안 칸들의 최댓값으로. 가려진 곳은 가린 물체 꼭대기보다 낮으므로 항상 상한값 |
| i | 격자에 3×3 중앙값 (1~2칸 스파이크 제거, 딸기는 약 6칸 폭이라 유지) |
| j | **구역 높이 = 구역 창 최댓값 − b_z**. 커버리지 60% 미만이면 `UNKNOWN` |
| k | 충돌 높이 = 그리퍼 창 최댓값 (문제 3의 이웃 더미 충돌 검사) |
| l | 구역 선택: 9.4 (제외 조건, 손가락 충돌 조건, 최저 높이, 동률 순서) |
| m | 적재 확인 (T2): 8.5 ③ |

계산량: 848 × 480 × 5프레임, numpy 기준 약 0.1~0.2 s (마스크 모델 추론 제외). 실측: 프레임 필터(a~b)만 약 80 ms (`depth_filter.py`). 팔이 다음 딸기로 가는 동안 돌아가므로 사이클 시간에는 영향 없음.

구현: `core/height_map.py` (e~k, b_z), 단독 테스트 `test/test_height_map.py`. 합성 영상(가우시안 노이즈 3 mm, 5프레임) 확인 결과:

| 조건 | 딸기 구역 오차 | 빈 구역 |
|---|---|---|
| 마스크 사용 (`gt_semantic` 흉내) | ±0.8 mm 이내 | 0 mm (b_z = 0) |
| 깊이만 사용, b_z(1.7 mm) 뺌 | −1.0 ~ −1.7 mm | 0.3 mm 이내 |

- 높이맵 계산(e~k)은 약 11 ms. 경계 튐(flying pixel)은 아직 넣지 않았다 → `noise_model.py` 후 다시 확인 ⚠
- 그림자 채우기는 보수적이라, 70 mm 더미 바로 뒤의 25 mm 구역이 70 mm로 보인다(가득 참으로 빠짐). 카메라에서 먼 줄부터 채우므로(9.3) 정상 순서에서는 드물다.
- 마스크 경계는 1 px 줄여 버리고, 팔은 마스크를 적용하기 전 높이로 감지한다 (마스크 밖 = 0으로 만들면 팔이 사라지므로).

### 8.5 보강 1~3단

**① 센서 설정 (실기 전용)**

- RealSense 프리셋 High Accuracy, 깊이 848 × 480 (D435 권장 해상도), 레이저 출력 최대
- 후처리는 spatial(경계 보존)·temporal 필터만. **hole filling은 쓰지 않는다** (없는 높이를 만들 수 있음)
- 상자 색은 빨강·초록과 대비되고 IR을 흡수하지 않는 색 (파랑, 밝은 회색). 검정 금지 ⚠

**② RGB 딸기 마스크로 깊이 거르기 (`crate_segmenter.py`)**

| `mask_source` | 사용 시기 | 내용 |
|---|---|---|
| `gt_semantic` | Isaac 1차 개발 | Isaac 정답 분할 정보. 파이프라인 자체를 먼저 검증 |
| `hsv` | 기준선 | 빨강 색 문턱값 (H < 10° 또는 > 340°, S ≥ 0.4, V ≥ 0.2, 제안값). 인스턴스 분리는 연결 성분으로 근사. 초록 꼭지는 넣지 않음 (누운 딸기의 꼭지는 윗면보다 낮아 구역 최댓값에 영향 없음) |
| `model` | 최종 | YOLOv8-seg 등 인스턴스 분할. 학습 데이터는 **Isaac Replicator**로 상자 속 딸기 배치·조명을 무작위로 바꿔 자동 라벨 생성. 모델은 v3 4.5 TR 흐름(MongoDB `model_registry`)으로 관리 |

추론 시간은 GPU 10~20 ms, CPU 약 100 ms. 측정은 팔이 다음 딸기로 가는 동안 돌아가므로 GPU가 없어도 된다.

구현: `core/crate_segmenter.py` (`CrateSegmenter`, 설정 `config/crate_segmenter.yaml`), 단독 테스트 `test/test_crate_segmenter.py`.
- 모든 방식에서 **상자 입구**(테두리 안쪽 사각형을 영상에 투영한 사각형) 밖은 버린다 → 상자 밖 빨간 물체 무시.
- `hsv`: 빨강 문턱값 → 입구 안 → 3×3 열기 → 30 px 미만 연결 성분 제거. numpy만으로 약 45 ms (848 × 480).
- `gt_semantic`: Isaac 인스턴스 영상이 있으면 그대로, 없으면 연결 성분. 딸기 클래스 id는 노드가 `idToLabels`에서 찾아 넘긴다.
- `model`: "컬러 → bool 마스크 또는 인스턴스 라벨" 함수를 `register_model`로 등록 (YOLOv8-seg 연결 자리).
- 합성 장면 확인: 정답 대비 IoU 0.998 이상, 어두운 딸기(V ≈ 0.3) 85% 이상 검출, 꼭지·파란 상자·1 px 빨간 잡음 제외, hsv 마스크 + D435 노이즈(k = 3)로 구역 높이 ±5 mm.
- ⚠ 합성 장면은 단색 + 약한 노이즈라 IoU가 실제보다 훨씬 좋게 나온다. 반사광(하이라이트는 S가 낮아 빠짐), 덜 익은 딸기(분홍·흰색), 조명 색온도는 Isaac/실기 영상으로 문턱값을 다시 맞춰야 한다 (DV10 hsv vs model 비교).

**③ 적재 이중 확인 (T2)**

| 신호 | 판단 |
|---|---|
| 깊이 변화 | 목표 구역 높이 증가 ≥ 11 mm인 구역 |
| 인스턴스 변화 | T2 직전 결과에 없던 딸기 인스턴스의 중심이 있는 구역 |

| 두 신호 | 결과 |
|---|---|
| 둘 다 목표 구역 | `OCCUPIED` |
| 둘 다 같은 다른 구역 | `ROLLED` (그 구역 기록) |
| 둘 다 변화 없음 | `NOT_FOUND` → v3 `BERRY_DROPPED` 절차 |
| 두 신호가 다름 | `UNCERTAIN` → T1 재측정 1회, 그래도 다르면 해당 구역 `QUARANTINED` (v3 `PLACEMENT_UNCERTAIN`) |
| 깊이 신호 없음 + 인스턴스 = 구역 Z, 새 딸기 자리 높이 증가 ≥ 11 mm (옆자리, I3 추가) | Z = 목표면 `OCCUPIED` + side, 아니면 `ROLLED` (Z) |

딸기가 다른 딸기 위에 겹쳐 놓이면 마스크로는 구분이 어렵지만 깊이 변화로 잡히고, 깊이가 애매하면 새 인스턴스로 확인된다.

구현: `core/placement_verifier.py` (`PlacementVerifier.verify`, 재측정 규칙 `resolve`), 단독 테스트 `test/test_placement_verifier.py`.
- **인스턴스 신호는 번호 대신 새 픽셀로 본다:** T2 마스크 − (T1 마스크를 2 px 넓힌 것) → 150 px 이상인 가장 큰 덩어리의 3D 중앙값 XY가 든 구역. hsv에서 기존 딸기에 붙어 한 덩어리가 되어도 잡힌다.
- 깊이 신호는 Δ ≥ 11 mm 구역 중 최대. T1·T2 어느 쪽이든 UNKNOWN인 구역은 제외.
- **쌓임 예외 (추가):** 깊이 = 목표 구역, 새 픽셀 없음, T1에서 목표 구역에 이미 딸기(≥ 11 mm) → `OCCUPIED` + stacked. 위에 얹힌 딸기는 새 픽셀이 거의 생기지 않기 때문 (합성 장면 56 px). `allow_stacked: false`로 끄면 `UNCERTAIN`.
- **옆자리 예외 (I3 추가, 사용자 승인 2026-12-11):** 이미 딸기가 있는 구역의 옆 바닥에 놓이면 구역 최고 높이가 안 바뀌어 깊이 신호가 없다. 이때 인스턴스 신호를 만든 새 픽셀 덩어리 자리에서 픽셀별 높이 증가(T2 점 z − T1 점 z, 카메라가 상자에 고정이라 같은 픽셀 = 같은 자리)의 중앙값이 11 mm 이상이면 깊이로도 확인된 것으로 본다 → 목표 구역이면 `OCCUPIED` + side, 다른 구역이면 `ROLLED`. 색만 바뀌고 높이가 그대로면 `UNCERTAIN`. 유효 픽셀 50개 미만이면 판단하지 않음. `allow_side: false`면 이전과 같음. Isaac 채우기: 둘째 딸기 격리 14개 → 0개 (코드 요약 8.7 ⑰).
- 재측정 후에도 `UNCERTAIN`이면 `QUARANTINED` (`PLACEMENT_UNCERTAIN`), `NOT_FOUND`는 `BERRY_DROPPED`.
- 합성 장면 (D435 노이즈 k = 3 + hsv 마스크, 시드 10개): 목표 놓기 / 이웃 구역으로 굴러감 / 변화 없음 / 기존 딸기에 붙여 놓기 / 딸기 위에 쌓기 모두 10/10 정답. 가장 작은 22 mm 딸기도 새 픽셀 약 370 px.

**보류: 학습 기반 스테레오 깊이** (FoundationStereo 등). IR 영상 두 장에서 더 깨끗한 깊이를 만들지만 GPU와 IR 스트림이 필요하다. 실기에서 1~3단으로도 부족할 때 검토한다.

### 8.6 Isaac 노이즈 주입 (`depth_noise_injector.py`)

Isaac 카메라 토픽과 `crate_height_mapper.py` 사이에 두어, 측정 노드는 실기와 같은 코드를 쓴다.

| 노이즈 | 내용 |
|---|---|
| 깊이 노이즈 | σ = k · z² · 0.08 / (f · B), 기본 k = 3 (D435 이론값의 3배) |
| 픽셀 누락 | 무작위 1% |
| 경계 튐 | 깊이가 20 mm 이상 끊기는 경계 픽셀의 절반을 앞뒤 값의 중간으로 |

k를 키워 가며 판정이 처음 틀리는 지점을 찾는다. Isaac 없이도 이 PC에서 numpy로 "상자 바닥 + 딸기 모양 타원체" 깊이 영상을 같은 카메라 모델로 합성해 단위 테스트한다 (구역 높이 오차 ±5 mm, 적재 판정 정답 여부).

구현: `core/noise_model.py` (`D435NoiseParams`, `depth_sigma`, `apply_noise`), 단독 테스트 `test/test_noise_model.py`.
- f는 깊이 센서 기준 848 폭·87° → 약 446.8 px. 0.7 m에서 σ ≈ 5.3 mm (k = 3).
- 순서: 경계 튐(깨끗한 영상 기준) → 거리 비례 노이즈 → 누락. 원래 무효인 픽셀은 그대로 NaN, 같은 시드면 같은 결과.

**k 한계 (합성 영상, 딸기 6개, 시드 3개, 5프레임 → 필터 → T0 → 높이맵, 경계 튐·누락 포함):**

| k | 0.7 m σ | 마스크 사용: 딸기 구역 최대 오차 | 깊이만 + b_z: 딸기 구역 최대 오차 / 빈 구역 |
|---|---|---|---|
| 3 (기본) | 5.3 mm | 0.9 mm | 2.5 / 0.7 mm |
| 5 | 8.8 mm | 2.0 mm | 3.4 / 1.0 mm |
| 8 | 14.0 mm | 3.5 mm | 5.0 / 1.6 mm |
| 10 | 17.6 mm | **5.6 mm ✗** | **6.1 mm ✗** / 1.8 mm |

→ 기본값(k = 3)의 약 **2.7배(k ≈ 8)까지** ±5 mm 요구를 만족한다. 경계 튐은 결과에 거의 영향이 없었다 (5프레임·3×3 중앙값과 구역 최댓값 처리에서 걸러짐). UNKNOWN 구역은 k = 10까지 생기지 않았다.
⚠ 합성 장면은 반사·직사광선·IR 패턴 간섭을 넣지 않았다 → Isaac/실기에서 다시 확인 (DV 단계).

**노드:** `strawberry_crate/nodes/depth_noise_injector.py` (`ros2 run strawberry_crate depth_noise_injector --ros-args -r __ns:=/robot_a`).
- Isaac은 정렬 깊이를 `crate_cam/aligned_depth_to_color/image_raw_clean`으로 발행하게 바꾸고, 이 노드가 노이즈를 넣어 원래 이름 `.../image_raw`로 다시 낸다. 헤더·encoding(16UC1 mm 또는 32FC1 m)은 그대로.
- 파라미터 `enabled`, `k`, `dropout`, `flying_ratio`, `edge_jump`, `seed`(−1 = 매번 다름)는 **실행 중 변경 가능** (`ros2 param set /robot_a/depth_noise_injector k 8.0`, DV10). 잘못된 값은 거부되고 이전 값 유지.
- 시험 (`test/ros_smoke_depth_noise_injector.py`, 두 encoding 모두): k = 0이면 출력 = 입력(바이트 동일), k = 3이면 바닥 노이즈 표준편차 / σ(z) = 1.01, 누락 1.02%, `enabled=false`면 그대로 통과 — 12/12. 가짜 카메라 → 노이즈 주입 → 측정 노드 구성으로 측정 서비스 시험도 10/10.

### 8.7 제안 수치

| 항목 | 값 |
|---|---|
| 구역 높이 목표 오차 | ±5 mm |
| 바닥 평면 잔차 상한 | 3 mm |
| 적재 판정 증가량 | 11 mm |
| 동률 허용폭 δ | 5 mm |
| 그림자 채우기 창 | 카메라 쪽 60 mm |
| `UNKNOWN` 커버리지 기준 | 60% |
| 마스크 축소 | 1~2 px |
| 노이즈 배수 k | 3 |

모두 Isaac 시험 후 조정한다.

---

## 9. 외곽 제외와 구역 격자·선택 (문제 3)

### 9.1 결론

- 격자는 상자 중심 기준 **9 cm × 9 cm 고정**이다. 농장 상자는 모두 같은 크기이므로 실측 치수로 **한 번만** 계산해 YAML로 저장한다.
- 구역은 **중심점**이 충돌 띠(벽에서 84 / 53 mm) 밖일 때만 만든다.
- 10 cm 격자는 570 × 370 상자에서 15구역이 나오지만 바깥 열 여유가 1.4 mm뿐이다. 안쪽 X가 567 mm보다 조금만 작아도 9구역으로 줄어든다. 9 cm는 같은 15구역에 여유 21.4 mm이고, 개방 방향 X만으로 안쪽 X 527 mm까지 버틴다. 생성기는 그리퍼를 90° 돌린 경우(개방 방향 Y)도 비교하므로 실제로는 안쪽 465.6 × 347.2 mm까지 15구역을 유지한다 (`test_zone_grid.py`에서 확인).

| 항목 (안쪽 570 × 370) | 10 cm | **9 cm (확정)** |
|---|---|---|
| 구역 수 | 15 (5 × 3) | 15 (5 × 3) |
| 바깥 열 여유 | 1.4 mm | 21.4 mm |
| 위·아래 줄 여유 | 32.2 mm | 42.2 mm |
| 5열 유지에 필요한 안쪽 X (개방 방향 X) | 567.2 mm | 527.2 mm |
| 15구역 유지 최소 안쪽 크기 (방향 자동 선택) | 567.2 × 305.6 또는 505.6 × 367.2 mm | 527.2 × 285.6 또는 465.6 × 347.2 mm |
| 위치 오차 ±20 mm일 때 구역 수 | 9 | 15 |

### 9.2 격자 생성 (`zone_grid.py`, 상자 종류별 1회)

**입력:** 상자 안쪽 크기 Lx × Ly와 깊이 D, 그리퍼 최대 개방 반폭 (73.6, 42.8 mm), 안전 여유 5 mm, `positioning_error_m` 5 mm, 격자 P = 0.09 m

**안쪽 크기:** 플라스틱 상자는 벽이 기울어 바닥 쪽이 좁다. 그리퍼가 내려가는 높이 범위에서 **가장 좁은 안쪽 치수**를 넣는다. 간단히 하려면 바닥 안쪽 치수를 쓴다.

1. 그리퍼 개방 방향 2가지(X, Y)마다 여유 m = 반폭 + 안전 여유 + 위치 오차
2. 중심 허용 영역: |x| ≤ Lx/2 − mx, |y| ≤ Ly/2 − my
3. 중심 배치 2가지
   - 홀수형: k · P (상자 중심에 칸 가운데)
   - 짝수형: (k + ½) · P (상자 중심에 칸 모서리)
   - 중심이 2의 영역 안에 있고, 칸이 상자 안쪽에 들어가는 것만 남긴다.
4. 4조합(방향 2 × 배치 2) 중 구역 수 최대를 고른다. 동률이면 바깥 여유가 큰 쪽, 그래도 같으면 홀수형·개방 방향 X
5. 구역이 0개면 `CRATE_TOO_SMALL`

570 × 370 상자의 결과: 개방 방향 X, 홀수형, 15구역

**단위 테스트:**
- 모든 구역의 충돌 창이 상자 안쪽 − 안전 여유 안에 있는지
- 상자 중심에 대해 대칭인지
- 칸끼리 겹치지 않는지
- 같은 입력이면 같은 결과(해시)인지

### 9.3 구역 데이터 (상자 종류별 YAML)

| 항목 | 내용 |
|---|---|
| `id`, `center` | 구역 번호, `crate_seat` 기준 (x, y) |
| `cell` | 측정 창. 9 cm 칸을 상자 안쪽으로 자르고, 벽에서 10 mm 이내는 벽으로 보고 제외 |
| `collision` | 충돌 창. 구역 중심의 그리퍼 크기 + 안전 여유 = 157 × 96 mm. 띠 영역에 굴러간 딸기도 여기서 잡는다 |
| `gripper_yaw` | 상자 종류별 고정 (570 × 370: 개방 방향 X) |
| `order_key` | 동률일 때 순서. ① 카메라에서 먼 줄부터 ② 팔에서 먼 칸부터 (팔 쪽: A −X, B +X, 로봇별 계산) |
| `grid_hash` | 입력 치수·파라미터의 해시. T0 때 카메라 노드와 같은지 확인 |

카메라 픽셀 표는 만들지 않는다. 높이맵은 픽셀을 `crate_seat`로 역투영한 XY로 5 mm 격자에 바로 넣으므로(8.4) 구역별 픽셀 표가 필요 없다.

**카메라에서 먼 줄부터 채우는 이유:** 카메라 쪽 더미가 늦게 생겨야 뒤쪽 구역이 가려지는 그림자(8.3)가 줄어든다.

구역 배치 (570 × 370, 카메라 +Y, 로봇 A 기준 채우는 순서):

| | X = −0.18 | −0.09 | 0 | +0.09 | +0.18 |
|---|---|---|---|---|---|
| **Y = +0.09 (카메라 쪽)** | 15 | 14 | 13 | 12 | 11 |
| **Y = 0** | 10 | 9 | 8 | 7 | 6 |
| **Y = −0.09** | 5 | 4 | 3 | 2 | 1 |

팔은 −X 쪽(표 왼쪽)에서 들어온다.

### 9.4 구역 선택 규칙 (T1/T2 높이맵 뒤)

1. **제외:** `UNKNOWN`, 예약 중, 격리(`QUARANTINED`), 구역 높이 ≥ `h_full` − 36 mm(딸기 최대 높이, `strawberry_mesh` 지름 최대) = **34 mm** (`h_full` = 70 mm, 2층)
2. **손가락 충돌 조건:**
   - 놓을 때 TCP 높이 = 구역 높이 + 60 mm(매달린 딸기) + 30 mm(개방 높이)
   - 최대 개방 손가락 끝은 TCP보다 11.5 mm 아래 (URDF 계산) → 구역 높이보다 78.5 mm 위
   - 안전 여유 10 mm를 빼고, **충돌 창 최댓값 − 구역 높이 ≤ 68.5 mm**인 구역만 고른다.
   - 최저 높이 구역부터 채우므로 정상이면 이웃과의 차이는 약 35~40 mm 이하다. 이 조건은 굴러간 딸기·격리 구역 옆처럼 높이 차가 비정상으로 커졌을 때만 걸린다.
   - **구역당 개수 상한 → 폐지 (사용자 결정 2026-12-11 저녁):** `max_berries_per_zone: 0`, 높이 기준만 사용 (코드 요약 8.7 ㉒, Isaac 재확인 필요 ⚠). 이전 기록 — 장부가 구역별 `COMMIT OCCUPIED` 수를 세고, `max_berries_per_zone`(기본 2)에 닿은 구역을 후보에서 뺀다 (`ZONE_COUNT_FULL`). 15구역 × 2 = 상자당 약 30개에서 `FULL`. 누운 딸기 한 층은 높이 34 mm를 거의 넘지 않아 높이 기준만으로는 가득 참이 나오지 않기 때문 (코드 요약 8.7 ⑳). Isaac 채우기: 32개에서 `CRATE_FULL`, 틀린 판정 0.
3. **남은 구역 중 최저 높이.** 5 mm 안 동률이면 `order_key` 순서
4. **결과:** `ReserveSlot.slot_index` = 구역 번호, `slot_pose` = (구역 중심 x, y, 구역 높이), 방향 = `gripper_yaw`, 프레임 `crate_seat`. 팔 쪽이 TCP 높이(+ 90 mm)를 더한다.
5. **고를 구역이 없을 때**
   - `UNKNOWN`이나 예약 중 구역이 있으면 **`UNCERTAIN`** → T1 재측정 후 다시 선택 (측정이 불확실한 것을 가득 참으로 오판해 상자를 교환하지 않도록)
   - 그 밖에는 **`FULL`** → v3 `LP25` 상자 교환

구현: `ws/src/djshs2017/strawberry_crate/strawberry_crate/core/zone_selector.py`, 파라미터 `config/zone_selector.yaml`, 단독 테스트 `test/test_zone_selector.py` (빈 상자부터 2층으로 채워 `FULL`까지 가는 시뮬레이션 포함)

**예약 장부 구현 (v3 `slot_manager` 대신 임시, 2026-12-11):** `core/zone_book.py` (`ZoneBook`, ROS 없음 — 민관 파트 `slot_manager`가 그대로 가져다 쓸 수 있음), 노드 `nodes/zone_manager.py` (`ros2 run strawberry_crate zone_manager`, A·B를 노드 하나가 관리), 설정 `config/zone_manager.yaml`.
- 서비스 `/farm/reserve_slot` (`ReserveSlot.srv`, v3 형식 그대로), 상태 `/<r>/crate_status` (`CrateStatus.msg`). 임시 메시지는 `strawberry_crate_msgs`에 v3 정의대로 두되 `EventMeta`(미정의)는 뺐고 `CrateStatus`에 `zone_count`·`eligible_zones`를 더했다 ⚠ 7.1 #1·#2
- `RESERVE`: 높이맵이 신선할 때만(유효·불확실 아님·30 s 이내·마지막 `COMMIT`된 예약 시각과 MiR 이동·외부 적재 알림 이후) 위 9.4 규칙으로 고른다. 예약 중·격리 구역은 제외. 아니면 `HEIGHTMAP_STALE`(→ T1 후 재시도), `HEIGHTMAP_UNCERTAIN`, `CRATE_FULL`(→ `LP25`).
- `slot_pose` = (구역 중심 x, y, 구역 높이), frame `<r>/crate_seat`, yaw = 그리퍼 개방 방향(`open_axis` x → 0, y → 90°).
- `COMMIT OCCUPIED`: `loaded_count + 1`, 실제 들어간 구역의 개수 + 1 (COMMIT의 `requested_slot_index` = 실제 구역, `ROLLED`면 `detected_zone_index`, −1 = 예약 구역 ⚠ 필드 의미 확장, 민관 합의 필요). `COMMIT QUARANTINED`: 그 구역 격리. 같은 토큰 반복 확정은 수량을 다시 늘리지 않는다. 예약 기간이 끝나도 자동으로 풀지 않는다(v3: 만료 = 새 진입 차단).
- `request_id` 멱등 처리(같은 id·같은 내용 → 같은 응답, 다른 내용 → `REQUEST_ID_CONFLICT`). 상자 교환은 BASELINE의 새 `crate_id`로 초기화(예약이 남아 있으면 하지 않음).
- `CrateStatus`: `capacity` = 구역 수 × 구역당 상한(30, 상한 0이면 구역 수; 굴러간 딸기로 `loaded_count`가 조금 넘을 수 있음), `remaining_slots` = `eligible_zones`(지금 고를 수 있는 구역 수). v3 관계식은 쓰지 않는다 ⚠ 민관 합의.
- ⚠ `motion_lock_token`은 `SetMotionLock` 정의 전이라 확인하지 않는다. `is_locked`는 항상 false. DB 기록 없음.
- 신규 오류 코드 제안 ⚠: `CRATE_MISMATCH`, `HEIGHTMAP_STALE`, `CRATE_FULL`, `ZONE_NOT_ELIGIBLE`, `TOKEN_INVALID`, `RESERVATION_EXPIRED`, `REQUEST_ID_CONFLICT`.
- 시험: `test/test_zone_book.py` 10/10 (빈 상자부터 2층으로 채워 `CRATE_FULL`까지 30개, 신선도 규칙, 기간·갱신·해제, 반복 확정·격리, 상자 교환), `test/ros_smoke_zone_manager.py` 11/11 (가짜 카메라 + 측정 노드 + 이 노드: BASELINE → RESERVE → 놓기·POST_PLACE → COMMIT → 다른 구역 RESERVE → MiR 이동 뒤 `HEIGHTMAP_STALE` → PRE_SELECT 뒤 성공).

### 9.5 남은 것

| 항목 | 내용 |
|---|---|
| 상자 깊이 | `h_full` = 70 mm(2층, 확정)이므로 상자 안쪽 깊이 **80 mm 이상** 필요 (`h_full` ≤ 깊이 − 10 mm) |
| 상자 실측 | 안쪽 치수(바닥·위쪽)와 깊이. 9 cm 격자는 안쪽 465.6 × 347.2 mm 이상이면 15구역 (550 mm 미만이면 개방 방향 Y) |
| `CrateStatus` 의미 | `zone_count`, `eligible_zones` 추가, `loaded_count`는 놓은 딸기 수, `capacity`·`remaining_slots` 관계식은 `schema_version` 2에서 폐기 제안 ⚠ 민관 합의 (7.1 #2) |
| 커터 치수 | URDF에 없음. 그리퍼 크기 밖으로 튀어나오면 반폭만 바꿔 다시 계산 |
| T0 치수 점검 | T0 때 카메라로 안쪽 벽 위치를 재서 YAML 치수보다 좁으면 `READY` 금지 (잘못 올린 상자, 잘못 넣은 치수) |

---

## 10. 참고

- MiR250 사양: [MiR250 2025 specification](https://cdn.elmark.com.pl/34520), [MiR250 product page](https://mobile-industrial-robots.com/products/robots/mir250)
- RealSense 사양: [Compare Intel RealSense Depth Cameras](https://intelrealsense.com/compare-depth-cameras), [D457 specifications](https://www.intel.com/content/www/us/en/products/sku/230571/intel-realsense-depth-camera-d457/specifications.html)
- RG2 평면 크기: `main` 브랜치 `isaac_ws/isaacpjt/M0609/robot/m0609_rg2.urdf` 충돌 메쉬로 `finger_joint=0`(최대 개방) 상태를 계산한 값. 커터 부착물은 URDF에 없어 포함되지 않았다 ⚠
