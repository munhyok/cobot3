# 상자 높이맵 적재 — 구현 코드 요약

| 항목 | 내용 |
|---|---|
| 작성일 | 2026-12-11 |
| 설계 문서 | [crate_height_map_camera_design.md](crate_height_map_camera_design.md) (이하 "설계") |
| 패키지 | `ws/src/djshs2017/strawberry_crate` (ament_python), `ws/src/djshs2017/strawberry_crate_msgs` (임시 메시지, ament_cmake) |
| 환경 | Ubuntu 24.04, ROS 2 Jazzy. Isaac Sim 연동은 아직 확인 전 |
| 상태 | 패키지 안에서 작성할 코드는 끝. 커밋 전 (GitHub 반영은 사용자가 직접) |

## 1. 한눈에 보기

MiR 위 상자를 외부 D435 카메라로 내려다보고, 상자 안을 9 cm 격자 **15개 구역**으로 나눈다. 구역별 **높이**를 재서 가장 낮은 구역에 딸기를 놓고, 놓은 뒤 다시 재서 제대로 들어갔는지 확인한다. v3 흐름도 4.4의 "고정 슬롯" 모델을 대신한다.

```mermaid
flowchart LR
    CAM[/"카메라<br/>Isaac 또는 RealSense"/] -->|"깊이 (Isaac은 _clean)"| INJ["depth_noise_injector<br/>(Isaac 전용)"]
    INJ -->|"깊이 + D435 노이즈"| MAP["crate_height_mapper<br/>로봇별"]
    CAM -->|"컬러, camera_info"| MAP
    MAP -->|"/&lt;r&gt;/crate_height_map"| ZM["zone_manager<br/>/farm/reserve_slot"]
    CALLER["fleet_manager /<br/>place_controller (v3)"] -->|"measure_crate<br/>T0 / T1 / T2"| MAP
    CALLER -->|"RESERVE / COMMIT"| ZM
    GT[/"Isaac 정답 위치"/] --> POSE["crate_pose_provider"]
    POSE -->|"/&lt;r&gt;/crate_pose_in_arm"| CALLER
```

**측정 시점 (설계 5.1, 6.2)**

| 시점 | 언제 | 하는 일 |
|---|---|---|
| **T0** `BASELINE` | 빈 상자를 실은 뒤 | 바닥 평면, 구역별 편향, 벽 점검 → `READY` |
| **T1** `PRE_SELECT` | 놓을 구역을 고르기 전 | 높이맵. 저장된 지도가 아직 유효하면 다시 찍지 않음 |
| **T2** `POST_PLACE` | 놓고 팔이 시야를 벗어난 뒤 | T1과 비교해 어느 구역에 들어갔는지 판정 |

## 2. 파일 구성

```text
strawberry_crate/
├─ strawberry_crate/core/      ROS 없이 numpy만 쓰는 판단 로직 (모두 단독 테스트 있음)
├─ strawberry_crate/           crate_setup.py (설정 읽기), frame_io.py (영상 메시지 ↔ numpy)
├─ strawberry_crate/nodes/     ROS 노드 4개 (core를 토픽·서비스에 연결만)
├─ launch/                     crate_robot.launch.py, crate_system.launch.py
├─ config/                     YAML 11개 + Fast DDS 프로필
├─ scripts/                    fake_crate_camera.py (Isaac 없이 시험), generate_zone_grid.py
└─ test/                       test_*.py (pytest 154개), ros_smoke_*.py (ROS 시험 5개)
strawberry_crate_msgs/         CrateHeightMap, CrateStatus, ResourceGrant, MeasureCrate, ReserveSlot
```

좌표는 모두 `<r>/crate_seat` 기준이다. 원점은 상자 안쪽 바닥 중심, X는 MiR 길이 방향, Z는 위쪽이며 단위는 m이다.

## 3. core 모듈 (ROS 없음)

### 3.1 구역 격자 — `zone_grid.py`, `types.py`

**기능:** 상자 치수와 그리퍼 크기로, 상자 종류마다 한 번 고정 구역 격자를 만들어 YAML(`config/zones_<type>.yaml`)로 저장한다.

**핵심 알고리즘**
- 상자 중심을 기준으로 9 cm 간격 격자를 만든다.
- 구역 중심이 **충돌 띠** 밖에 있을 때만 구역으로 인정한다.
  - 충돌 띠 폭 = 그리퍼 최대 개방 반폭 + 안전 여유 + 위치 오차
  - 570 × 370 mm 상자에서는 84 mm / 53 mm
- 그리퍼 개방 방향(X/Y) 2가지 × 중심 배치(홀수형/짝수형) 2가지 중 **구역 수가 가장 많은 조합**을 고른다. 동률이면 바깥 여유가 큰 쪽을 고른다.
  - 600 × 400 상자의 결과: 개방 X, 홀수형, 5 × 3 = **15구역**
- 각 구역에는 두 창이 있다.
  - 측정 창: 격자 칸에서 벽 쪽 폭을 뺀 것
  - 충돌 창: 최대 개방 그리퍼 + 여유
- `fill_order`: 높이가 같을 때 채우는 순서. 카메라에서 먼 줄부터, 그 안에서는 팔에서 먼 칸부터이며 로봇마다 다르다.
- YAML을 불러올 때 입력값으로 다시 계산해 `grid_hash`와 구역을 대조한다. 손으로 고친 파일을 막기 위해서다.

### 3.2 카메라 모델 — `camera_model.py`

**기능:** 핀홀 내부 파라미터와 장착 자세로 깊이 영상을 `crate_seat` 3D 점으로 바꾸고(역투영), 3D 점을 픽셀로 바꾼다(투영).

**핵심 알고리즘**
- ROS 광학 프레임(x 오른쪽, y 아래, z 앞)을 쓰고, 깊이는 Z 깊이로 본다.
- 역투영: `x = (u − cx)·z/fx`, `y = (v − cy)·z/fy`. 결과에 `T_seat_cam`을 곱한다.
- 장착 자세는 `look_at`(위치 + 바라보는 점)이나 `pose_from_xyz_rpy`(실측값)로 만든다.
- 깊이를 컬러에 정렬해서 쓰므로 내부 파라미터는 컬러 카메라 값이다. 왜곡 보정은 하지 않는다.

### 3.3 깊이 필터 — `depth_filter.py`

**기능:** 노이즈를 줄이고 측정 품질을 점검한다.

**핵심 알고리즘**
- `temporal_median`: 5프레임의 픽셀별 중앙값. 유효값이 일정 수 이상인 픽셀만 쓴다.
- `spatial_median3`: 3×3 중앙값. 가운데 픽셀이 무효면 그대로 NaN으로 두어 빈 곳을 지어내지 않는다.
- `nan_median3`: 높이 격자용 3×3 중앙값. NaN만 무효로 보고, 0과 음수는 유효값이다.
- `frame_difference`, `valid_ratio`: 안정화 판정과 `CAMERA_INVALID` 판정에 쓴다.
- scipy 없이 numpy만 쓴다.

### 3.4 바닥 평면·벽 점검 (T0) — `floor_plane.py`

**기능:** 빈 상자 점으로 바닥 평면을 맞추고, 상자가 제대로 놓였는지 점검한다.

**핵심 알고리즘**
- **평면 맞춤:** 벽에서 2 cm 이상 떨어지고 |z| < 15 mm인 점으로 최소제곱 평면을 구한다. 잔차 5 mm를 넘는 점을 빼고 한 번 더 맞춘다.
  - 잔차 RMS > 3 mm이거나 점이 1000개 미만이면 `CAMERA_INVALID`
- **자세 점검:** 바닥 높이 어긋남 ≤ 5 mm, 기울기 ≤ 1°. 넘으면 `CRATE_POSE_INVALID`.
- **벽 점검:** 벽 네 면 각각의 위치(±5 mm)와 각도(±1°)를 본다.
  - 카메라가 안쪽 면을 볼 수 없는 벽은 건너뛴다. 카메라 위치로 판단하며, 가까운 벽의 바깥 면을 안쪽 면으로 오인하던 버그를 이렇게 고쳤다.
  - 점이 200개 미만인 벽도 점검하지 않는다.

### 3.5 높이맵 — `height_map.py`

**기능:** 3D 점과 T0 바닥 평면으로 구역별 높이, 커버리지, 충돌 창 높이를 계산한다.

**핵심 알고리즘** (설계 8.4 e~k)

| 순서 | 처리 |
|---|---|
| ① | 높이 h = 바닥 평면까지의 거리 |
| ② | **팔 감지:** 마스크를 적용하기 전 높이로, 상자 깊이 + 5 cm보다 높은 점이 200개 이상이면 `ARM_CLEARANCE_FAILED` |
| ③ | 딸기 마스크가 있으면 마스크 밖 = 0, 마스크 경계 1 px = 버림 |
| ④ | 5 mm 격자 칸마다 최대 h |
| ⑤ | **그림자 채우기:** 빈 칸은 카메라 쪽으로 6 cm 안에 있는 측정 칸의 최댓값으로 채운다. 실제보다 낮게 나오지 않게 하기 위함 |
| ⑥ | 3×3 중앙값 |
| ⑦ | 구역 높이 = 측정 창 최댓값 − 구역 편향 b_z(T0). 채워진 칸이 60% 미만이면 `UNKNOWN`(NaN) |
| ⑧ | 충돌 높이 = 충돌 창 최댓값 |

`zone_bias`는 빈 상자에 ①~⑦을 그대로 적용해 구역마다 나온 값을 b_z로 저장한다.

### 3.6 D435 노이즈 모델 — `noise_model.py`

**기능:** Isaac 깊이 영상에는 노이즈가 없으므로, 실기 수준의 노이즈를 만든다.

**핵심 알고리즘**
- 거리별 표준편차 **σ(z) = k·z²·0.08 / (f·B)**. f ≈ 447 px, B = 50 mm, 기본 k = 3이다.
- 노이즈를 넣는 순서
  1. 경계 튐: 이웃과 깊이가 20 mm 이상 끊기는 픽셀의 50%를 앞뒤 깊이의 중간값으로 바꾼다.
  2. 정규분포 노이즈 σ(z)를 더한다.
  3. 1%를 무작위로 누락시킨다.
- 시험에서 k = 3일 때 측정 노이즈가 이론값의 1.01배였다.

### 3.7 딸기 분할 — `crate_segmenter.py`

**기능:** 컬러 영상에서 딸기 마스크와 인스턴스를 만든다. `mask_source`로 방식을 고른다.

**핵심 알고리즘**
- `gt_semantic`: Isaac 의미 분할 영상에서 딸기 클래스 id 픽셀을 쓴다.
- `hsv` (실기 기준선)
  1. 빨강 색 문턱값을 적용한다 (H < 10° 또는 > 340°, S ≥ 0.4, V ≥ 0.2).
  2. 상자 입구 다각형 안만 남긴다.
  3. 3×3 열기를 한다.
  4. 연결 성분을 찾는다. numpy로 최소 라벨 전파와 포인터 점프를 반복한다.
  5. 30 px 미만 성분은 지운다.
- `model`: 학습 모델(YOLOv8-seg 등)을 나중에 연결할 자리만 있다.
- 초록 꼭지는 마스크에서 제외한다. 붙어 있는 딸기는 한 인스턴스로 합쳐지며, 분리는 `model` 단계에서 한다.

### 3.8 적재 확인 (T2) — `placement_verifier.py`

**기능:** T1과 T2를 비교해 딸기가 어느 구역에 들어갔는지 판정한다.

**핵심 알고리즘**
- **깊이 신호:** 구역 높이 증가 Δ ≥ 11 mm인 구역 중 가장 많이 오른 구역.
- **인스턴스 신호**
  - 새 딸기 픽셀 = T2 마스크 − (T1 마스크를 2 px 넓힌 것)
  - 150 px 이상인 가장 큰 덩어리의 3D 중앙값 XY가 들어 있는 구역을 고른다.

| 두 신호 | 판정 |
|---|---|
| 둘 다 목표 구역 | `OCCUPIED` |
| 둘 다 같은 다른 구역 | `ROLLED` (그 구역) |
| 둘 다 변화 없음 | `NOT_FOUND` → `BERRY_DROPPED` |
| 서로 다름 | `UNCERTAIN` → 1회 재측정 → 그래도 다르면 `QUARANTINED` |
| 예외 (쌓임) | 깊이 신호 = 목표이고 새 픽셀이 없으며, T1에 이미 그 구역에 딸기가 있음 → `OCCUPIED` + `stacked` |

### 3.9 측정 흐름 — `crate_measurement.py`

**기능:** `crate_height_mapper` 노드의 판단 부분이다. 프레임, 시계, 로봇 상태를 함수로 받아 ROS 없이 돈다.

**핵심 알고리즘** (설계 5.1~5.4, 6.1)
1. **사전 조건 대기 (3 s):** 팔이 시야 밖이고, MiR가 정지했고, 상자가 잠겼는지 확인한다. 시간이 지나면 `ARM_CLEARANCE_FAILED` 또는 `MOTION_LOCKED`.
2. **5프레임 묶음마다:** 시간 중앙값 → 3×3 중앙값 → 역투영 → 품질 점검 → 마스크 → 구역 높이.
   - 품질 기준: 프레임 3장 이상, 나이 0.5 s 이하, 상자 입구 안 유효 깊이 50% 이상.
3. **안정화:** 연속 두 묶음의 차이가 모든 구역에서 3 mm 미만이면 안정으로 본다.
   - 1 s 안에 안정되지 않으면 `uncertain`(`HEIGHTMAP_UNCERTAIN`)으로 표시하고, 다음 PRE_SELECT에서 T1을 강제한다.
   - 팔이 보이는 묶음은 건너뛴다.
4. **종류별 처리**
   - `BASELINE`: 바닥·벽 점검과 b_z 계산 → `READY`
   - `PRE_SELECT`: 저장된 지도가 유효하면 재사용
   - `POST_PLACE`: verifier 판정. `UNCERTAIN`이면 1회 재측정해 확정
5. **저장된 지도 무효화:** MiR 이동, 외부 적재, 30 s 경과, `uncertain`, POST_PLACE 실패. 상자를 교환하면 T0부터 다시 한다.

### 3.10 구역 선택 — `zone_selector.py`

**기능:** 구역 높이와 충돌 높이로 놓을 구역 하나를 고른다 (설계 9.4).

**핵심 알고리즘**
1. **제외할 구역**
   - 격리, 예약 중, `UNKNOWN`
   - **가득 참:** 높이 ≥ h_full(70 mm, 2층) − 딸기 최대 높이(36 mm) = 34 mm
   - **손가락 충돌:** 충돌 창 최댓값 − 구역 높이 > 68.5 mm
     - 68.5 mm = 매달린 딸기 60 mm + 놓는 여유 30 mm − 손가락 끝 11.5 mm − 안전 여유 10 mm
2. 남은 구역 중 **최저 높이**를 고른다. 5 mm 안에서 동률이면 `fill_order` 순서로 정한다.
3. 고를 구역이 없을 때
   - `UNKNOWN`이나 예약 중 구역이 있으면 `UNCERTAIN` (T1 재측정)
   - 아니면 `FULL` (상자 교환)

### 3.11 구역 예약 장부 — `zone_book.py`

**기능:** v3 `slot_manager`의 높이맵판이다. `ReserveSlot`의 형식은 그대로 두고 의미만 바꾼다.

**핵심 알고리즘**
- **`RESERVE`:** 높이맵이 **신선**할 때만 `zone_selector`로 고른다.
  - 신선 조건: 유효함, 불확실하지 않음, 30 s 이내, 마지막 `COMMIT`된 예약과 MiR 이동·외부 적재 알림보다 나중에 찍힌 지도
  - 신선하지 않으면 `HEIGHTMAP_STALE` → 호출 쪽이 T1을 측정한 뒤 다시 예약한다.
  - 성공하면 토큰(uuid)과 예약 기간(기본 30 s, 최대 120 s)을 준다.
  - `slot_pose` = (구역 중심 x, y, 구역 높이). yaw는 그리퍼 개방 방향이다.
- **`COMMIT`**
  - `OCCUPIED`: `loaded_count + 1`. 구역에 표시는 하지 않는다 (다음 높이맵이 반영).
  - `QUARANTINED`: 그 구역을 격리한다.
  - 같은 토큰으로 반복하면 수량을 다시 늘리지 않는다.
- **`RENEW`**는 예약 기간을 연장하고, **`RELEASE`**는 예약을 지운다.
  - 기간이 끝나도 자동으로 풀지 않는다 (v3 규칙: 만료 = 새 진입 차단).
- **`RequestCache`:** `request_id` 멱등 처리. 같은 id·같은 내용이면 저장된 응답을, 다른 내용이면 `REQUEST_ID_CONFLICT`.
- **상자 교환:** BASELINE의 `crate_id`가 바뀌면 초기화한다. 예약이 남아 있으면 초기화하지 않는다.

### 3.12 팔 기준 상자 위치 — `crate_pose.py`

**기능:** `m0609_base → <r>/crate_seat` 변환을 계산한다 (설계 4.4).

**핵심 알고리즘**
- T(팔→상자) = (T(map→수확 로봇)·T(수확 로봇→팔))⁻¹ · T(map→MiR) · T(MiR→상자)
- **유효 조건.** 하나라도 어기면 `TF_INVALID`이고 위치는 내지 않는다.
  - 정답 위치 나이 ≤ 0.2 s
  - 두 로봇 모두 최근 0.5 s 동안 이동 < 5 mm, 회전 < 0.3°
  - 주행 잠금
- `ground_truth_noisy`: 정지할 때마다 상자 기준 xy ±2 cm, yaw ±1° 오차를 한 번 뽑아 그 정지 동안 고정한다. 도킹 오차를 흉내 낸 것이다.

## 4. 설정·영상 도우미

| 파일 | 기능 · 핵심 |
|---|---|
| `crate_setup.py` | `config/`의 YAML을 읽어 상자, 격자, 카메라, 분할기, 측정 파라미터를 만든다. 구역 YAML의 상자 종류가 `crate_type.yaml`과 다르면 거부 |
| `frame_io.py` | `sensor_msgs/Image` ↔ numpy 변환. 깊이 16UC1(mm)·32FC1(m), 무효 → NaN. `StampPairer`는 깊이마다 시각이 가장 가까운 컬러를 짝짓는다. `FrameBuffer`는 측정 쪽이 "다음 새 프레임"을 기다리게 한다 |
| `error_codes.py` | v3 기존 코드 5개와 신규 제안 코드 |

## 5. ROS 노드

| 노드 | 위치 | 입력 → 출력 | 핵심 |
|---|---|---|---|
| `crate_height_mapper` | 로봇별 `/<r>` | 컬러·깊이·camera_info, 임시 상태 토픽 → 서비스 `measure_crate`, 토픽 `crate_height_map` (Reliable, Transient Local) | `crate_measurement`를 연결한다. 영상 콜백(Reentrant)과 측정 서비스의 콜백 그룹을 나눈다. 영상 콜백이 측정 잠금을 잡으면 스레드가 모두 막혀서다 (시험에서 실제로 발생) |
| `depth_noise_injector` | 로봇별, Isaac 전용 | `…/image_raw_clean` → `…/image_raw` | 같은 헤더·encoding으로 다시 발행. `k`, `dropout` 등은 실행 중에 바꿀 수 있음 |
| `crate_pose_provider` | 수확 로봇 쪽 1개 | `/sim/ground_truth/*/pose`, `/<r>/motion_locked` → `/<r>/crate_pose_in_arm`, `/<r>/crate_pose_status` | A·B를 함께 10 Hz로 계산. 무효이면 위치는 내지 않고 상태 문자열만 냄 |
| `zone_manager` | 1개 | `/<r>/crate_height_map`, 무효화 알림 → 서비스 `/farm/reserve_slot`, 토픽 `/<r>/crate_status` | `zone_book`을 연결한다. 콜백을 한 스레드에서 차례로 돌려 상자별 작성자를 하나로 유지 |

**launch**
- `crate_robot.launch.py`: 로봇 하나. 측정 노드, `sim:=true`면 노이즈 주입 노드, `fake_camera:=true`면 가짜 카메라.
- `crate_system.launch.py`: A·B 두 로봇 + `crate_pose_provider` + `zone_manager`.

⚠ **큰 영상 문제 (시험에서 발견):** Fast DDS 기본 공유 메모리 구획(512 KB)에는 848×480 영상이 들어가지 않는다. 그래서 다른 프로세스에서는 `camera_info`만 오고 영상은 0 Hz였다. 16 MB 구획 프로필 `config/fastdds_large_images.xml`로 해결했고, launch가 이 파일을 자동으로 지정한다. **Isaac Sim도 같은 환경 변수(`FASTRTPS_DEFAULT_PROFILES_FILE`)로 띄워야 한다.**

## 6. 임시 메시지 (`strawberry_crate_msgs`)

| 이름 | 내용 |
|---|---|
| `CrateHeightMap.msg` | 구역별 높이, 충돌 높이, 커버리지, 상태, 인스턴스 수, `valid`/`uncertain`/`reused`, `grid_hash` |
| `MeasureCrate.srv` | `BASELINE`/`PRE_SELECT`/`POST_PLACE` 요청 → 높이맵, `placement_result`, 구역 판정 3개, `stacked` |
| `ReserveSlot.srv`, `CrateStatus.msg`, `ResourceGrant.msg` | v3 정의 그대로 (`EventMeta`만 뺌). `CrateStatus`에 `zone_count`, `eligible_zones` 추가 |

팀 합의(설계 7.1 #5) 뒤에는 파일을 그대로 `strawberry_msgs`로 옮긴다.

## 7. 시험

**ROS 없이 (pytest 154개 모두 통과):** `python3 test/test_<모듈>.py` 또는 `python3 -m pytest test -q`

| 테스트 | 개수 | 주요 확인 |
|---|---|---|
| `test_zone_grid` | 15 | 600 × 400 → 15구역, 해시 대조, 채우는 순서 |
| `test_zone_selector` | 12 | 최저 높이, 동률 순서, 손가락 충돌, `FULL`/`UNCERTAIN`, 2층까지 채우기 |
| `test_camera_model` | 12 | 투영·역투영 왕복, `look_at`, 마스트 높이별로 바닥·테두리가 시야에 드는지 |
| `test_depth_filter` | 12 | 중앙값 필터, NaN 처리 |
| `test_floor_plane` | 10 | 마스트 높이별 정상 통과, 상자 10 mm 밀림·2° 회전·바닥 8 mm 어긋남 검출, 마스트 기울기 |
| `test_height_map` | 11 | 노이즈 섞인 여러 딸기 ±5 mm, 그림자, 팔 감지, 빈 열 `UNKNOWN` |
| `test_noise_model` | 9 | σ(z), 누락률, 경계 튐, D435 노이즈에서 높이맵 ±5 mm |
| `test_crate_segmenter` | 12 | HSV와 정답 마스크 비교, 어두운 딸기, 꼭지·상자 밖 빨강 제외, 연결 성분 |
| `test_placement_verifier` | 12 | `OCCUPIED`/`ROLLED`/`NOT_FOUND`/`UNCERTAIN`/`QUARANTINED`, 쌓임 |
| `test_crate_measurement` | 16 | 사전 조건, 안정화, 재사용, 무효화, T2 재측정 |
| `test_crate_setup`, `test_frame_io` | 4, 7 | 설정 대조, 영상 변환·짝 맞추기 |
| `test_crate_pose` | 7 | 손 계산 대조, 정지 판정, noisy 오차 |
| `test_zone_book` | 10 | 빈 상자 → `CRATE_FULL`까지 30개, 신선도, 기간, 반복 확정, 상자 교환 |
| `test_launch_plan` | 5 | 인자별 띄울 노드, Fast DDS 프로필 지정 |

**ROS 시험 (Isaac 없이, 가짜 카메라):** `python3 test/ros_smoke_*.py`

| 스크립트 | 결과 | 흐름 |
|---|---|---|
| `ros_smoke_crate_height_mapper.py` (`--with-injector`) | 10/10 | BASELINE → PRE_SELECT(새 측정·재사용) → POST_PLACE(`OCCUPIED`·`ROLLED`·`NOT_FOUND`) |
| `ros_smoke_depth_noise_injector.py` | 12/12 | k = 0이면 그대로, k = 3이면 σ 1.01배, 16UC1·32FC1, 잘못된 값 거부 |
| `ros_smoke_crate_pose_provider.py` | 10/10 | 손 계산값 대조, 주행·잠금 해제·끊김 → `TF_INVALID`, noisy 오차 고정 |
| `ros_smoke_zone_manager.py` | 11/11 | RESERVE → 놓기 → POST_PLACE → COMMIT → 다른 구역, MiR 이동 → STALE → T1 → 성공 |
| `ros_smoke_crate_launch.py` | 10/10 | 실제 `ros2 launch`: 노드 8개, A·B 측정, `sim:=false` 구성, Ctrl+C 종료 |

## 8. 트러블슈팅

구현과 시험 중에 실제로 겪고 고친 문제다. ①·②는 오류 메시지가 같은데 원인이 전혀 달랐던 통신·동시성 문제이고, ③·④는 알고리즘 설계 문제다.

### 8.1 launch로 띄우면 카메라 영상이 전혀 오지 않음 (Fast DDS 공유 메모리)

| 항목 | 내용 |
|---|---|
| 증상 | 노드를 한 프로세스에 띄운 ROS 시험은 모두 통과했다. 그런데 `ros2 launch`로 노드를 각각 띄우면 측정이 `CAMERA_INVALID 최신 프레임 0장 < 3`으로 실패했다 |
| 확인 | `ros2 topic hz`로 보니 `camera_info`는 15 Hz, 컬러·깊이 영상은 0 Hz. 작은 메시지만 오고 큰 메시지는 오지 않았다 |
| 원인 | Fast DDS 기본 공유 메모리 구획은 512 KB인데, 848×480 영상 한 장(컬러 1.2 MB, 깊이 0.8 MB)이 들어가지 않는다 |
| 해결 | 구획을 16 MB로 늘린 프로필 `config/fastdds_large_images.xml`로 두 영상 모두 15 Hz를 회복. launch가 `FASTRTPS_DEFAULT_PROFILES_FILE`이 비어 있으면 자동으로 지정한다. 시험 `ros_smoke_crate_launch.py`는 이 환경 변수를 지우고 실행해, launch의 자동 지정까지 확인한다 |
| 교훈 | 한 프로세스 안에서 하는 시험은 통신 계층 문제를 가린다. 실제 배치(프로세스 분리) 형태로 한 번은 시험해야 한다 |
| 남은 확인 ⚠ | Isaac Sim(발행 쪽)도 같은 환경 변수로 띄워야 한다 — Isaac PC에서 확인 필요 |

### 8.2 측정 노드 교착 — executor 스레드 고갈

| 항목 | 내용 |
|---|---|
| 증상 | 8.1과 같은 `CAMERA_INVALID 최신 프레임 0장`. 이번에는 한 프로세스 시험(`ros_smoke_crate_height_mapper.py`) 안에서 발생 |
| 잘못 짚은 가설 | 처음에는 DDS 설정(`ROS_LOCALHOST_ONLY`)을 의심했으나 원인이 아니었다 |
| 원인 | 측정 서비스가 측정 잠금을 잡고 새 프레임을 기다리는 동안, `camera_info` 콜백들도 같은 잠금을 기다리며 MultiThreadedExecutor 스레드를 모두 차지했다. 영상 콜백이 돌 스레드가 남지 않아 프레임이 들어오지 않았다 |
| 해결 | 세션 생성용 잠금(`_session_lock`)을 따로 두고, 이미 세션이 있으면 잠그지 않는다. **영상 콜백은 측정 잠금을 절대 잡지 않는다**는 규칙을 세웠다. 콜백 그룹도 영상용(Reentrant)과 서비스·이벤트용(MutuallyExclusive)으로 나눴다 |
| 교훈 | 기다리는 콜백과 그 데이터를 공급하는 콜백이 같은 잠금을 공유하면 스레드 수와 상관없이 막힐 수 있다 |

### 8.3 T0 빈 상자 점검이 정상 상자를 불합격 처리 (벽 오인식)

| 항목 | 내용 |
|---|---|
| 증상 | 정상으로 놓인 빈 상자인데 벽 점검에서 +Y 벽 위치가 어긋났다고 나와 `READY`가 되지 않았다 |
| 원인 | 카메라가 상자 바깥 위(테두리 밖 2.5 cm)에 있어서, 가까운 벽은 안쪽 면이 아니라 **바깥 면**이 보인다. 이 점들을 안쪽 벽으로 읽었다 |
| 해결 | `check_walls`에 카메라 위치(`camera_position`)를 넘겨, 안쪽 면이 카메라를 향하지 않는 벽은 점검하지 않는다 (`sign·camera[axis] ≥ 반폭`이면 건너뜀) |
| 교훈 | 점군으로 하는 점검은 센서 시점에 따른 가림까지 함께 모델링해야 한다 |

### 8.4 쌓인 딸기를 `UNCERTAIN`·`QUARANTINED`로 잘못 판정

| 항목 | 내용 |
|---|---|
| 증상 | 이미 딸기가 있는 구역 위에 놓으면 깊이 신호는 목표 구역인데, 인스턴스 신호는 "새 픽셀 없음"이라 두 신호가 어긋났다 → `UNCERTAIN` → 재측정 후 `QUARANTINED` |
| 원인 | 위에서 보면 얹힌 딸기가 기존 딸기 마스크와 거의 겹쳐서 새 픽셀이 생기지 않는다 |
| 해결 | 예외 규칙 추가: 깊이 신호 = 목표이고, 새 픽셀이 150 px 미만이며, T1에 이미 목표 구역 높이 ≥ 11 mm이면 `OCCUPIED` + `stacked` (`VerifierParams.allow_stacked`) |
| 교훈 | 두 신호를 교차 확인할 때는, 한쪽 신호가 구조적으로 사라지는 경우를 따로 다뤄야 한다 |

### 8.5 작은 사례

| 사례 | 원인 | 해결 |
|---|---|---|
| 마스크를 적용하면 팔 감지가 안 됨 | 마스크 밖 높이를 0으로 만들면 팔 점도 지워짐 | 마스크 적용 **전** 높이로 팔 감지 (`height_map` ②) |
| 딸기 더미 뒤쪽 구역 높이가 낮게 나옴 | 카메라 그림자로 빈 칸이 생겨 최댓값이 빠짐 | 카메라 쪽 60 mm 안 측정 칸의 최댓값으로 채움 → 실제보다 낮게 나오지 않음 |
| 빨간 딸기 일부가 HSV에서 빠짐 | 빨강 색상값이 0°/360° 경계를 넘음 | `H < 10° 또는 H > 340°` |
| `project()`가 점 하나일 때 오류 | 0차원 배열에 `round()` | `np.where(...)[()]`로 스칼라 반환 |
| launch 종료 때 KeyboardInterrupt 오류가 쏟아짐 | 시험이 Ctrl+C를 프로세스 그룹 전체에 보내 노드가 두 번 받음 | launch 프로세스에만 SIGINT (launch가 노드에 전달) |
| ROS 시험이 첫 메시지 전에 통과함 | 상태 초기값 `""`가 "정상"과 같았음 | 초기값 `None` = 아직 받지 않음 |
| rclpy "Logger severity cannot be changed between calls" | 한 로그 호출 위치에서 info와 warn을 번갈아 씀 | 호출을 둘로 분리 |
| 측정 안정화 시험 기대값이 틀림 | 움직임이 섞인 5프레임 묶음의 중앙값은 정지 상태가 된다 | 시험 기대값을 묶음 단위로 수정 |

### 8.6 Isaac PC에서 예상되는 문제 (미확인)

| 지점 | 확인할 것 |
|---|---|
| Fast DDS | Isaac 쪽도 `fastdds_large_images.xml`을 쓰는지. 안 되면 영상 0 Hz (8.1) |
| 시계 | 모든 노드 `use_sim_time:=true`. 어긋나면 프레임 나이·정답 위치 나이 검사가 모두 실패 |
| 의미 분할 | 딸기 클래스 id(`berry_semantic_ids`)가 Isaac `idToLabels`와 맞는지 |
| QoS | Isaac 발행 QoS(Reliable/Best Effort)와 구독 쪽 호환 |
| 깊이 형식 | Isaac 32FC1(m), `distance_to_image_plane`(Z 깊이)인지 |

## 9. 남은 것

| 구분 | 항목 |
|---|---|
| Isaac PC에서 확인 | 장면 구성(상자 collider, 마스트 + D435, 딸기 의미 라벨), 정답 위치·`_clean` 깊이 발행, Fast DDS 프로필 적용, 개발 흐름 DV5·DV6 시험 |
| 값 확인 | `crate_pose.yaml` 고정 변환 (URDF), 측정 노드 `tcp_frame` 이름, 마스트 허용 오차 ±0.5°, HSV 문턱값 (실제 영상으로 재조정) |
| 팀 합의 (설계 7.1) | 슬롯 → 구역 의미 변경(#1, #2), 메시지·오류 코드 추가(#5), 임시 토픽을 `RobotStatus`·`ConveyorStatus`·`SetMotionLock`으로 교체, **상자 크기 충돌(#11, 600 × 400 유지 결정)** |
| 다른 파트 | `place_controller`·`fleet_manager`에서 T1·T2 호출과 `ReserveSlot` 사용, DB 기록, YOLOv8-seg 학습(`model` 방식), 실기용 `tag_corrected` |
