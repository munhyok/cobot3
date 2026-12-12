# 상자 높이맵 적재 — 구현 코드 요약

| 항목 | 내용 |
|---|---|
| 작성일 | 2026-12-11 |
| 설계 문서 | [crate_height_map_camera_design.md](crate_height_map_camera_design.md) (이하 "설계") |
| 패키지 | `ws/src/djshs2017/strawberry_crate` (ament_python), `ws/src/djshs2017/strawberry_crate_msgs` (임시 메시지, ament_cmake) |
| 환경 | 코딩 PC: Ubuntu 24.04, ROS 2 Jazzy. Isaac PC: Ubuntu 24.04.5, ROS 2 Jazzy, Isaac Sim 5.1.0-rc.19 (`isaacsim.ros2.bridge` 4.12.4, 내장 Jazzy rclpy), `rmw_fastrtps_cpp`, `ROS_DOMAIN_ID=123` |
| 상태 | 패키지 안에서 작성할 코드는 끝. Isaac PC: I1 장면, I2 ROS 발행, I3 단독 시험 완료 (7장 시험, 설계 4.3·7.3; I3에서 찾은 문제 8.7 ⑭~㉑), I4 팔 연동부터 남음. 커밋 전 (GitHub 반영은 사용자가 직접) |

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
├─ isaac/                      Isaac Sim 장면 crate_scene.py, 치수·자세 계산 crate_scene_layout.py, ROS 발행 crate_ros_bridge.py,
│                              실행 중 딸기 놓기·치우기 제어 crate_test_control.py (I3), 실행 래퍼 run_crate_scene.sh (설계 4.3·7.3)
└─ test/                       test_*.py (pytest 177개), ros_smoke_*.py (ROS 시험 8개, 그중 3개는 Isaac 필요),
                               isaac_crate_client.py (Isaac 시험 공용: Isaac 띄우기·제어 명령 보내기)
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
| 예외 (옆자리, I3) | 깊이 신호 없음, 인스턴스 = 구역 Z, 새 픽셀 덩어리 자리의 픽셀별 높이 증가(T2 z − T1 z) 중앙값 ≥ 11 mm(유효 50 px 이상) → Z가 목표면 `OCCUPIED` + `side`, 아니면 `ROLLED` (Z). `allow_side: false`면 끔 |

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
   - **구역당 개수 상한 → 폐지 (사용자 결정 2026-12-11 저녁):** 설정 기본값을 `max_berries_per_zone: 0`으로 바꿔 높이 기준만 쓴다. 코드(`ZONE_COUNT_FULL`)는 남겨 두어 값을 2로 되돌리면 다시 켜진다. `capacity`는 구역 수 15가 된다 ⚠. 이전 기록 — 장부가 구역별 `COMMIT OCCUPIED` 수를 세고, `max_berries_per_zone`(기본 2)에 닿은 구역을 후보에서 뺀다 (`ZONE_COUNT_FULL`). 15구역 × 2 = 상자당 약 30개에서 `FULL`. 누운 딸기 한 층은 높이 34 mm를 거의 넘지 않아 높이 기준만으로는 가득 참이 나오지 않기 때문 (8.7 ⑳). 다시 재도 풀리지 않으므로 `UNCERTAIN`이 아니라 `FULL` 쪽으로 센다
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
  - `OCCUPIED`: `loaded_count + 1`, 그리고 **실제 들어간 구역**의 개수 + 1 (구역당 상한 계산용). 실제 구역은 COMMIT 요청의 `requested_slot_index`로 받는다 (`ROLLED`면 POST_PLACE `detected_zone_index`, −1 = 예약 구역, 범위 밖이면 `ZONE_NOT_ELIGIBLE`). 굴러간 딸기가 이미 찬 구역에 들어가면 그 구역은 상한을 넘겨 세기만 한다.
  - `CrateStatus.capacity` = 구역 수 × 상한 (30). 상한 0이면 구역 수. ⚠ 굴러간 딸기 때문에 `loaded_count`가 capacity를 조금 넘을 수 있음 (Isaac 32/30).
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

**Isaac 장면 (`isaac/`, Isaac PC 2026-12-11, 설계 6.3 DV3·7.3)**

| 파일 | 기능 · 핵심 |
|---|---|
| `crate_scene_layout.py` | Isaac 없이 장면 치수·자세를 계산 (numpy, PyYAML). 상자 판 5개(벽 두께 = (바깥 − 안쪽)/2, 안쪽 바닥 윗면 = seat z 0), `base_link → crate_seat` = (차체 중심 x + 상자 오프셋, 0, MiR 윗면 0.30 + 상판 + 바닥 판), 마스트(카메라 바깥쪽 기둥 + 받침 + D435 외형), 카메라 자세 = `crate_cam.yaml` 광학 자세 × diag(1, −1, −1) (USD 카메라는 −Z 앞, +Y 위), 렌즈 = 수평 69.4°에 맞춘 초점거리(정사각 픽셀), K = (W−1)/2, (H−1)/2 주점. 인자가 YAML 장착값과 다르면 거부 |
| `crate_scene.py` | Isaac 장면. MiR250(팀 `mir250_asset`의 URDF USD, `--mir box`면 대체 상자) `base_link` 강체의 **자식**으로 상판·상자·`crate_seat`·마스트·카메라를 둔다 (= 상자 잠금, MiR와 함께 움직임). 딸기는 팀 `strawberry_mesh` 메시 + convex hull 강체, 라벨 `strawberry`(몸체)·`calyx`(꽃받침). `--berries 2,12,7,7`로 구역 위에서 떨어뜨리고, 안정된 뒤 정답(최고점 seat z, 구역)을 JSON으로 저장. `--check`는 렌더 영상을 패키지 `camera_model`·`floor_plane`으로 직접 확인 (7장). `--ros`면 ROS 2 발행 (아래). 렌더 1/15 s, 물리 1/60 s. I3: `--berry-pool N`이면 딸기 N개를 상자 밖(y = 3 m)에 세워 두고 명령으로 상자 안에 놓는다 (처음 딸기 배치·난수 순서는 I1과 같음). `crate_seat` 자세는 USD의 `base_link → crate_seat` × 물리 `base_link` 자세 |
| `crate_ros_bridge.py` | ROS 2 발행 (I2, 설계 4.3). 영상은 OmniGraph `ROS2CameraHelper` 3개(rgb8·32FC1 `_clean` 깊이·32SC1 semantic + 라벨 JSON)가 로봇별 render product 하나를 함께 써서 **같은 렌더·같은 stamp**로 내고, `/clock`은 `ROS2PublishClock`. camera_info·정답 pose(`map`, A·B `base_link` 물리 자세, 수확 로봇은 `--harvest-pose` 자리 임시 ⚠)·임시 상태 토픽(`mir_stopped`: 0.5 s 동안 5 mm·0.3° 미만, `crate_locked` = true, `motion_locked` = `--motion-locked`, `mir_moved`: 정지 → 움직임 순간)은 Isaac 안의 rclpy로 렌더 스텝마다 같은 시뮬레이션 시각 stamp. camera_info는 Isaac helper(주점 W/2·H/2)를 쓰지 않고 직접 계산(423.5, 239.5). 순수 함수는 단독 테스트 |
| `crate_test_control.py` | 실행 중 딸기 놓기 제어 (I3). Isaac 안 rclpy가 `/sim/crate_test/cmd`(String JSON: `place`·`clear`·`query`, `robot`, `zone`, `offset`, `on_top`, `drop_m`)를 받아 상자 밖 딸기를 순간이동해 놓고, **자세 기준**으로 멈춤을 판정(기준 꼭짓점 3개가 0.5 s 동안 1 mm 미만, 최대 3 s — 8.7 ⑭)한 뒤 0.6 s 더 기다려 `/sim/crate_test/result`에 정답(딸기별 구역·최고점·최저점·구역별 꼭짓점 비율, 구역별 정답 높이·명확/경계)을 낸다. 노드 메시지(`strawberry_crate_msgs`)는 Isaac 파이썬(3.11)에서 못 읽어 String JSON을 쓴다. 순수 함수는 단독 테스트 |
| `run_crate_scene.sh` | Isaac 실행 래퍼: `/opt/ros`·colcon 경로를 빼고(Isaac은 Python 3.11 내장 Jazzy rclpy), `ROS_DISTRO`·RMW·내장 라이브러리 경로·Fast DDS 프로필(기본 `config/fastdds_large_images.xml`, `CRATE_FASTDDS_PROFILE=keep`이면 그대로)을 맞춘 뒤 `crate_scene.py` 실행 |

## 6. 임시 메시지 (`strawberry_crate_msgs`)

| 이름 | 내용 |
|---|---|
| `CrateHeightMap.msg` | 구역별 높이, 충돌 높이, 커버리지, 상태, 인스턴스 수, `valid`/`uncertain`/`reused`, `grid_hash` |
| `MeasureCrate.srv` | `BASELINE`/`PRE_SELECT`/`POST_PLACE` 요청 → 높이맵, `placement_result`, 구역 판정 3개, `stacked` |
| `ReserveSlot.srv`, `CrateStatus.msg`, `ResourceGrant.msg` | v3 정의 그대로 (`EventMeta`만 뺌). `CrateStatus`에 `zone_count`, `eligible_zones` 추가 |

팀 합의(설계 7.1 #5) 뒤에는 파일을 그대로 `strawberry_msgs`로 옮긴다.

## 7. 시험

**ROS 없이 (pytest 183개 모두 통과, Isaac PC 2026-12-11):** `python3 test/test_<모듈>.py` 또는 `python3 -m pytest test -q`. `test_launch_plan`은 `launch` 모듈이 필요하므로 ROS를 `source`한 터미널에서 돌린다 (안 하면 5개가 ImportError)

| 테스트 | 개수 | 주요 확인 |
|---|---|---|
| `test_zone_grid` | 15 | 600 × 400 → 15구역, 해시 대조, 채우는 순서 |
| `test_zone_selector` | 13 | 최저 높이, 동률 순서, 손가락 충돌, `FULL`/`UNCERTAIN`, 2층까지 채우기, 개수 상한 구역 제외(`ZONE_COUNT_FULL`, 전부 상한이면 `FULL`) |
| `test_camera_model` | 12 | 투영·역투영 왕복, `look_at`, 마스트 높이별로 바닥·테두리가 시야에 드는지 |
| `test_depth_filter` | 12 | 중앙값 필터, NaN 처리 |
| `test_floor_plane` | 10 | 마스트 높이별 정상 통과, 상자 10 mm 밀림·2° 회전·바닥 8 mm 어긋남 검출, 마스트 기울기 |
| `test_height_map` | 11 | 노이즈 섞인 여러 딸기 ±5 mm, 그림자, 팔 감지, 빈 열 `UNKNOWN` |
| `test_noise_model` | 9 | σ(z), 누락률, 경계 튐, D435 노이즈에서 높이맵 ±5 mm |
| `test_crate_segmenter` | 12 | HSV와 정답 마스크 비교, 어두운 딸기, 꼭지·상자 밖 빨강 제외, 연결 성분 |
| `test_placement_verifier` | 15 | `OCCUPIED`/`ROLLED`/`NOT_FOUND`/`UNCERTAIN`/`QUARANTINED`, 쌓임, 옆자리(첫째 옆 낮은 둘째 → `OCCUPIED` side, 합성 장면 구역 높이 −0.2 mm·새 딸기 자리 +22.0 mm; 딸기 있는 옆 구역으로 굴러감 → `ROLLED`; 색만 바뀜·10 mm·유효 픽셀 부족·깊이가 다른 구역 → `UNCERTAIN`) |
| `test_crate_measurement` | 16 | 사전 조건, 안정화, 재사용, 무효화, T2 재측정 |
| `test_crate_setup`, `test_frame_io` | 4, 7 | 설정 대조, 영상 변환·짝 맞추기 |
| `test_crate_pose` | 7 | 손 계산 대조, 정지 판정, noisy 오차 |
| `test_zone_book` | 12 | 빈 상자 → `CRATE_FULL`까지 30개, 신선도, 기간, 반복 확정, 상자 교환, 구역당 2개 상한으로 30개에서 `CRATE_FULL`(높이는 34 mm 미만), `ROLLED`는 실제 구역으로 셈·반복 확정은 다시 안 셈·격리와 해제는 안 셈·없는 구역 거부·새 상자 초기화 |
| `test_launch_plan` | 5 | 인자별 띄울 노드, Fast DDS 프로필 지정 |
| `test_isaac_ros_logic` | 6 | Isaac ROS 발행 순수 함수: camera_info K = 612.33 / 423.5 / 239.5, 회전행렬 ↔ quaternion(xyzw), stamp 변환, 정지 판정(4 mm·0.2° 정지, 6 mm·0.4° 움직임, 0.5 s 전에는 정지 아님), `mir_moved` 순간 검출, 토픽 이름이 노드 구독 이름과 같은지 |
| `test_isaac_scene_layout` | 9 | Isaac 장면 치수: 광학 ↔ USD 카메라 축, 수평 69.4°·정사각 픽셀, 벽 안쪽 면 ±0.285/±0.185, 안쪽 바닥 = seat z 0, 마스트가 MiR 면적 안·시야 밖, YAML 불일치 거부, 마스트 높이별 테두리 모서리 |
| `test_isaac_test_control` | 8 | Isaac 놓기 제어 순수 함수: 명령 검사(구역 범위·bool 거부·offset·높이 제한), 구역 정답 높이·명확/경계/빈 구역, 쌓인 딸기, 딸기 요약(경계에 걸친 딸기의 구역별 비율), 놓을 자리 변환(최저점 = 받침 높이), 자세 기준 멈춤 판정(흔들림 → 멈춤, 시간 초과, 딸기 수 바뀜) |

**ROS 시험 (Isaac 없이, 가짜 카메라):** `python3 test/ros_smoke_*.py`

| 스크립트 | 결과 | 흐름 |
|---|---|---|
| `ros_smoke_crate_height_mapper.py` (`--with-injector`) | 10/10 | BASELINE → PRE_SELECT(새 측정·재사용) → POST_PLACE(`OCCUPIED`·`ROLLED`·`NOT_FOUND`) |
| `ros_smoke_depth_noise_injector.py` | 12/12 | k = 0이면 그대로, k = 3이면 σ 1.01배, 16UC1·32FC1, 잘못된 값 거부 |
| `ros_smoke_crate_pose_provider.py` | 10/10 | 손 계산값 대조, 주행·잠금 해제·끊김 → `TF_INVALID`, noisy 오차 고정 |
| `ros_smoke_zone_manager.py` | 11/11 | RESERVE → 놓기 → POST_PLACE → COMMIT → 다른 구역, MiR 이동 → STALE → T1 → 성공. capacity 30 확인 |
| `ros_smoke_crate_launch.py` | 10/10 | 실제 `ros2 launch`: 노드 8개, A·B 측정, `sim:=false` 구성, Ctrl+C 종료 |
| `ros_smoke_isaac_topics.py` (Isaac 필요) | 14/14 | 아래 "Isaac ROS 발행 시험" |
| `ros_smoke_isaac_place.py` (Isaac 필요) | 12/12 | 아래 "Isaac 단독 시험 (I3)": 놓기 제어만 |
| `ros_smoke_isaac_measure.py` (Isaac 필요) | 33/33 | 아래 "Isaac 단독 시험 (I3)": 노드를 Isaac 영상에 붙여 T0·T1·T2·채우기 |

Isaac PC에서 다시 돌린 결과 (2026-12-11): `colcon build` 통과, pytest 154 → 새 시험 포함 163 통과, `ros_smoke_crate_launch.py` 10/10. 이 시험은 Fast DDS 프로필을 ① 지정 안 함(launch 자동 지정), ② 이 PC `.bashrc`의 화이트리스트 프로필(8.7 ①) 두 조건 모두 10/10.

**Isaac 장면 시험 (I1, 설계 6.3 DV3):** `~/isaacsim/python.sh isaac/crate_scene.py --check --headless` — 완료 기준을 PASS/FAIL로 출력하고 영상·요약을 `isaac/out/`에 저장. ROS 발행 없이 Isaac 렌더 영상을 이 패키지 코드(`camera_model`, `floor_plane`)에 직접 넣어 확인한다. Isaac 깊이에는 노이즈가 없으므로 **좌표·규약 확인이지 높이 정확도 시험이 아니다** (정확도는 노이즈 주입 후 I3).

| 경우 | 결과 | 숫자 |
|---|---|---|
| 마스트 0.6 m, A·B 빈 상자 | 14/14 | 바닥 윗면·벽 안쪽 면 오차 0.000 mm, 카메라 장착 = YAML (0.000 mm, 0.0000°), 깊이 32FC1 상당(float32, 848×480) 중앙 0.6408 m = 예상 0.6408 m, 역투영 바닥 z RMS 0.000 mm (점 151,660), T0 `check_empty_crate` ok (±x·−y 벽 점검, +y 벽은 안쪽 면이 안 보여 건너뜀), 테두리 모서리 8/8 (최소 여유 19.4 px) |
| 마스트 0.7 m | 14/14 | 깊이 중앙 0.7353 m, T0 ok, 테두리 8/8 (여유 47.0 px) |
| 마스트 0.5 m | 12/14 (예상된 실패) | T0 ok. 테두리 0/8: 카메라 쪽(+Y) 모서리는 좌우로 밖(u = −66, 913), 먼 쪽(−Y)도 위로 1~14 px 밖 (설계 3.2 수정) |
| 0.6 m + 딸기 6개 (구역 2, 12, 7, 7, 0, 14) | 8/8 | 딸기 픽셀 제외 바닥 z RMS 0.001 mm, semantic `strawberry` id 3·`calyx` id 2 (uint32, 컬러화 끔), **정답 딸기 중심 투영 = 딸기 픽셀 6/6** (영상 좌우·상하 뒤집힘 검출 — 빈 상자는 X 대칭이라 T0로는 못 잡음). 구역 7에 겹쳐 떨어뜨린 딸기 1개는 구역 6으로 굴러감. 정답 최고점 21.4~35.2 mm |
| `--mast-height 0.7` (YAML 0.6) | 시작 거부 | YAML에 넣을 `eye_m` 안내 |

I2 변경(렌더 1/15 s) 뒤 다시 돌린 결과: 0.6 m 빈 상자 14/14, 딸기 6개(A·B 둘 다 확인) 15/15 — 숫자는 위와 같다.

Isaac 프로세스의 종료 코드는 FAIL이 있어도 0이다 (8.7 ③). 판정은 마지막 줄 `n/m 통과`로 한다.

**Isaac ROS 발행 시험 (I2, 설계 4.3):** `python3 test/ros_smoke_isaac_topics.py [--profile bashrc]` — Isaac을 `run_crate_scene.sh --ros --headless --berries 2,12,7`로 띄우고, 벽시계 맞춤 반복이 시작된 뒤 3 s 지나서부터 20 s 동안 받는다. 시각은 파이썬 콜백 시각이 아니라 DDS가 준 보낸·받은 시각으로 잰다 (8.7 ⑪).

| 확인 | A안: 양쪽 `fastdds_large_images.xml` | B안: 양쪽 `.bashrc` 화이트리스트 (UDP만) |
|---|---|---|
| Isaac 시작 → 영상 6개 수신 | 14 s | 15 s |
| 토픽 이름·형식 (22개) | 22/22 | 22/22 |
| 주기 (stamp 기준 15 ± 0.5 Hz) | 영상 6개·camera_info 모두 15.00 Hz | **영상 1.6~3.2 Hz** (camera_info 15.00) |
| 수신율 (받은 / 보낸 프레임) | 100% (A·B 각 300프레임 × 3) | **11~22%** |
| RTF (`/clock` 증가 ÷ Isaac 보낸 시각) | 1.000 | 1.000 |
| 전달 지연 (받은 − 보낸 시각) | 중앙 0.5 ms, 최대 2.4 ms | 중앙 0.7 ms, 최대 4.1 ms |
| encoding·크기 | rgb8 / 32FC1 / 32SC1, 848 × 480 | 같음 |
| camera_info K | fx = fy 612.334, cx 423.5, cy 239.5 (A·B) | 같음 |
| 컬러·깊이·semantic 같은 stamp | 300/300 (A·B) | **4/61, 2/63** (측정 노드가 짝을 거의 못 만듦) |
| stamp − 보낼 때의 `/clock` < 0.1 s | 영상 −66.7~0 ms (95.9%가 0, 4.1%가 한 프레임 늦은 stamp), 정답 pose 0 ms | FAIL (+200 ms: `/clock` 손실로 비교 기준이 오래됨) |
| 정답 pose (`map`, ±5 mm) | A (+0.9998, 0, 0) 0.18 mm, B (−1.0001, 0, 0) 0.09 mm, 수확 (0, 0, 0) | 같음 |
| 상태 토픽 | `mir_stopped`·`crate_locked`·`motion_locked` 모두 true, 정지 중 `mir_moved` 0번 | 같음 |
| DDS를 거친 깊이 + 받은 K + YAML 장착 → robot_b T0 | 바닥 z RMS 0.000 mm (점 151,660), T0 ok, 벽 밀림 0.0 mm | 같음 (받은 프레임만으로) |
| semantic 라벨표 | {0 BACKGROUND, 1 UNLABELLED, 2 calyx, 3 strawberry}, 딸기 픽셀 2,808 → `berry_semantic_ids: [3]` | 같음 |
| **합계** | **14/14** | **9/14** |

결론: Isaac과 노드 모두 **A안(`fastdds_large_images.xml`)** 으로 띄운다. 이 PC는 `.bashrc`가 B안 프로필을 지정해 두었으므로 launch에 `fastdds_profile:=<A안 파일>`을 직접 넘긴다 (`auto`는 기존 값을 그대로 둠, 8.7 ①·⑩). 측정 노드를 실제로 Isaac 영상에 붙여 보는 것은 I3.

**Isaac 단독 시험 (I3, 설계 6.3 DV5, 2026-12-11):** 측정 노드를 Isaac 영상에 붙여 기능별로 확인한다. 정답은 Isaac이 낸 딸기 몸체 꼭짓점(seat 좌표)으로 계산한다. 구역 정답 높이 = 그 구역 안 꼭짓점 최고 z. 딸기가 구역 경계에서 15 mm 안에 걸치면 "경계 구역"이고 ±5 mm는 "명확" 구역에만 적용, 경계 구역은 보고만 한다 (사용자 결정).

① `python3 test/ros_smoke_isaac_place.py` — 놓기 제어만 (Isaac만, `--berry-pool 12`): **12/12**

| 확인 | 결과 |
|---|---|
| 빈 상자 조회 | 15구역 모두 빈 구역, seat 자세 오차 0.09 mm (A·B), 풀 12개 |
| 구역 7·2에 놓기 | 멈춤 0.93 s, 응답 1.6 s, 최고점 29.4·32.8 mm, 최저점 −1.1 mm (8.7 ⑥), 카메라 딸기 픽셀 586 |
| 구역 7 위에 쌓기 | 받침 29.4 mm 위에 놓았으나 굴러 내려가 구역 8 (다른 실행은 구역 3) — 8.7 ⑯ |
| robot_b 구역 0, 잘못된 구역 99 | B만 바뀜 / `BAD_COMMAND` |
| robot_a만 치우기 → 전부 치우기 | B 딸기 남음, 카메라 딸기 픽셀 0 / 풀 12개 복귀 |
| semantic 딸기 id | 처음부터 끝까지 3 |

② `python3 test/ros_smoke_isaac_measure.py [--phase pose,t0,t1,t2,fill,hsv] [--masks gt_semantic,hsv] [--ks 0,3,5]` — Isaac(`--berry-pool 40`) + `crate_system.launch.py sim:=true pose_provider:=false config_dir:=<임시> fastdds_profile:=<A안>`. strawberry id는 딸기 하나를 놓고 같은 stamp의 `semantic_labels`에서 읽어 임시 설정의 `berry_semantic_ids`에 넣는다 (사용자 결정 A안, 노드는 그대로). 전 단계 한 번 실행: **33/33** (`isaac/out/i3/measure_20261211_181800.json`).

| 단계 | 내용 | 결과 |
|---|---|---|
| 팔 기준 상자 위치 | `crate_pose_provider`를 Isaac 정답 pose에 붙임. 기대값 = (수확 로봇 pose × `harvest_base_to_arm`)⁻¹ × Isaac `crate_seat` | 장면 값 (−0.004485, 0, 0.51)을 넣으면 A·B 0.00 mm·0.000° **통과**. 당시 패키지 예시값 (0, 0, 0.55)는 40.25 mm 어긋남 → 사용자 결정으로 패키지 값을 장면 값으로 바꾼 뒤 `--phase pose` 다시 실행: 패키지 설정 그대로 A·B 0.00 mm **3/3** (8.7 ⑲) |
| 노이즈 주입 | `image_raw` − `image_raw_clean` (같은 stamp) | \|차이\| 중앙값 k=0: 0.000, k=3: 3.14, k=5: 5.20 mm (95%: 0 / 18.6 / 30.6 mm), 무효 1.0% |
| T0 | k = 0·3·5마다 A·B BASELINE 후 새로 PRE_SELECT | 6/6 통과, 빈 상자 15구역 \|h\| 최대 0.00 mm, UNKNOWN 0 |
| T1 (`gt_semantic`) | 배치 L1 구역 2·7·12 / L2 구역 6에 둘 / L3 구역 7에 쌓기 / L4 구역 7·8 경계, 각 3번 새 측정 | 명확 딸기 구역 최대 오차 k=0: 0.95, k=3: 1.04, k=5: 4.17 mm (L3 쌓기) — 전부 ±5 mm 안. 빈 구역 0.00 mm, UNKNOWN 0. 명확 딸기 구역이 없는 배치(딸기가 굴러 경계에 걸침)는 보고만: 경계 구역 오차 최대 \|2.9\| mm |
| T1 (`hsv`) | 같은 배치 | 이 실행은 통과 (최대 2.24 mm). ⚠ **Isaac 실행 3번 중 2번은 HSV가 딸기를 거의 못 찾아 딸기 구역 오차 −33 mm** — 8.7 ⑱ |
| HSV IoU (보고) | HSV 마스크 vs semantic 딸기 (상자 안쪽) | 이 실행 IoU 0.53~0.72 (정밀도 1.00, 재현율 0.53~0.72). 다른 실행 2번은 IoU 0.00~0.07. 꽃받침을 딸기로 0~2 px |
| T2 | BASELINE → 놓기 → POST_PLACE, 정답으로 기대 판정. 딸기가 두 구역에 걸치면 꼭짓점 20% 이상 든 구역도 맞는 답 | `gt_semantic`·`hsv` 각 4/4: 목표 7 → `OCCUPIED` 7, 목표 2 → 굴러서 `ROLLED` 3, 안 놓음 → `NOT_FOUND`(`BERRY_DROPPED`), 쌓기 → 굴러 내려가 `ROLLED` 8 (구역 2·3·7·8에 18·45·15·22% 걸침) / 다른 실행 `OCCUPIED` 7 |
| 채우기 (옆자리 규칙 전) | RESERVE → 고른 구역에 놓기 → POST_PLACE → COMMIT (`OCCUPIED`·`ROLLED` → OCCUPIED, `UNCERTAIN`·`QUARANTINED` → QUARANTINED, `NOT_FOUND` → RELEASE), `CRATE_FULL`까지 | 두 마스크 모두 `CRATE_FULL`, **틀린 판정 0**. 1층 15개는 모두 `OCCUPIED`(정답과 같은 구역). 16번째부터 14개는 모두 `QUARANTINED`로 끝나 "가득 참"이 높이 기준이 아니라 **격리로 구역이 다 막혀서** 나옴 — 8.7 ⑰. 상자 안 딸기 29개(`hsv`는 28개), 모두 바닥층, 정답 구역 높이 24~40 mm |

**옆자리 규칙 뒤 다시 실행 (2026-12-11, `--phase t2,fill --masks gt_semantic`, 딸기 풀 80):** 8/9 (`isaac/out/i3/measure_*.json`)

| 단계 | 결과 |
|---|---|
| T2 5개 | 5/5. 새 사례 "옆자리": 구역 7에 첫째(x −25 mm) → `OCCUPIED`(깊이 7·인스턴스 7), 같은 구역 둘째(x +25 mm) → **`OCCUPIED`(깊이 없음·인스턴스 7, 옆자리)** |
| 채우기 | **FAIL** — 80번 놓아 상자 안 딸기 80개(위층 8개), `CRATE_FULL` 안 나옴(풀이 먼저 바닥남), 격리 0, 옆자리 판정 55, 장부 loaded 74 / 실제 80. **처음 35번(1층 15 + 옆자리 20)은 틀린 판정 0**. 36번째부터 틀린 판정 7: 다른 딸기 위에 얹힌 딸기(최저점 10~15 mm) `NOT_FOUND` 5, 바닥 딸기 `NOT_FOUND` 1(새 픽셀 부족으로 추정), 옆자리 `ROLLED` 6인데 정답 구역 5 1(설계 때 말한 "기존 딸기가 밀려 생긴 새 픽셀" 위험으로 추정) — 8.7 ⑳·㉑ |
| 같은 실행 `hsv` (먼저 돌린 실행) | HSV가 딸기를 거의 못 찾는 실행(8.7 ⑱)이라 T2 1/5, 채우기 틀린 판정 16 — 놓은 딸기를 `NOT_FOUND`(`BERRY_DROPPED`)로 판정. 높이맵이 마스크 밖을 0으로 두므로 마스크가 딸기를 놓치면 깊이 신호도 사라짐 |

**구역당 개수 상한 2를 넣은 뒤 다시 실행 (2026-12-11, 같은 명령):** **9/9**. T2 5/5(옆자리 포함). 채우기: 32번 놓고 `CRATE_FULL`, 틀린 판정 0, 보수 판정 0, 옆자리 판정 17, `ROLLED` 4(실제 구역으로 COMMIT), 상자 안 딸기 32개 모두 바닥층, 장부 loaded 32 / capacity 30 / 실제 32, 정답 구역 높이 25~35 mm. `hsv`는 이번에 돌리지 않음 (8.7 ⑱).

이 실행 전에 시험 코드 2곳을 고침: 딸기를 치운 뒤의 T1이 옛 높이맵을 재사용해서 첫째 딸기도 깊이 신호가 없게 나옴 → 치운 뒤에는 외부 적재 알림으로 새로 잼. 딸기 풀 40이 채우기 중에 바닥나 빈 놓기가 `NOT_FOUND`로 세어짐 → 풀 80, 풀이 바닥나면 채우기 중단.

이 실행 전에 고친 것 (첫 전체 실행은 PASS 19·FAIL 21에서 멈춤, FAIL 중 12개는 `hsv` T1 — 8.7 ⑱로 고친 것이 아님): 마스크 이름 `hsv`와 HSV 보고 기록 키가 겹쳐 두 번째 마스크에서 멈춤 → 키 분리. 경계에 걸친 딸기를 "중심 구역"만으로 판정해 쌓기 T2가 FAIL → 구역별 꼭짓점 비율로 인정. 명확 딸기 구역이 하나도 없는 T1 배치는 보고만. 노이즈 확인을 RMS(경계 튐 몇 점에 끌려 k = 0도 20 mm)에서 중앙값으로.

회귀: I3 변경(딸기 풀) 뒤 I1 `--check` 빈 상자 14/14, 딸기 6개 15/15 (숫자 같음). pytest 177 통과.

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

### 8.6 Isaac PC에서 예상되는 문제 (I1까지 일부 확인, 2026-12-11)

| 지점 | 확인할 것 |
|---|---|
| Fast DDS | ✅ I2: 양쪽 `fastdds_large_images.xml`이면 영상 6개 15 Hz·수신 100%. `.bashrc`의 UDP 화이트리스트 프로필이면 영상 11~22%만 도착 (8.7 ⑩) → 노드도 A안 파일을 직접 지정 |
| 시계 | 모든 노드 `use_sim_time:=true`. 어긋나면 프레임 나이·정답 위치 나이 검사가 모두 실패. I2: `/clock` 15 Hz, RTF 1.000, 영상·정답 pose stamp가 `/clock`과 같은 시계 (영상 4.1%는 한 프레임 66.7 ms 늦은 stamp — `max_frame_age` 0.5 s 안). ✅ I3: 측정 노드·`crate_pose_provider`·`zone_manager`가 Isaac 시계로 정상 동작 (7장) |
| 의미 분할 | ✅ I2: ROS `semantic_labels` JSON도 BACKGROUND 0, UNLABELLED 1, calyx 2, strawberry 3 (I1 주석기와 같음), 영상 32SC1. ⚠ I3: 같은 장면에서도 실행에 따라 strawberry 2·calyx 3으로 바뀐 적 있음 (8.7 ⑮) → 실행마다 라벨표로 확인. 측정 노드의 `berry_semantic_ids` 자동 읽기는 미구현 — I3 시험은 라벨표에서 읽어 설정에 넣음 (사용자 결정 A안, `crate_segmenter.yaml` 주석) |
| QoS | I2 시험 프로브가 노드와 같은 QoS로 구독해 모두 받음: 영상·camera_info·정답 pose는 `qos_profile_sensor_data`(Best Effort), 상태 Bool·`mir_moved`는 기본(Reliable, 깊이 10) |
| 깊이 형식 | ✅ I1 주석기: float32 m, Z 깊이. I2: ROS 메시지 32FC1, DDS를 거친 깊이로 역투영 바닥 z RMS 0.000 mm |

### 8.7 Isaac PC에서 찾은 문제 (I1·I2·I3, 2026-12-11)

| # | 사례 | 원인 | 해결·상태 |
|---|---|---|---|
| ① | Isaac PC 터미널에서는 launch가 `fastdds_large_images.xml`을 지정하지 않음 | `~/.bashrc`가 `FASTRTPS_DEFAULT_PROFILES_FILE=~/.ros/fastdds_whitelist.xml`(UDP만, 127.0.0.1·10.10.0.x)을 이미 지정하고, launch는 값이 있으면 그대로 둔다 | 가짜 카메라 launch 시험은 이 프로필로도 10/10 (공유 메모리를 안 쓰므로 512 KB 문제 없음). Isaac(발행)과 노드가 같은 프로필을 쓰도록 I2에서 하나로 정한다 ⚠ |
| ② | Isaac 스크립트의 `print`가 출력되지 않음 | `SimulationApp.close()`가 표준 출력 버퍼를 비우지 않고 종료 | `print(..., flush=True)` (`crate_scene.py`의 `log`) |
| ③ | `--check`에 FAIL이 있어도 종료 코드 0 | `SimulationApp.close()`가 프로세스를 직접 끝냄 | 시험 스크립트는 마지막 `n/m 통과` 줄로 판정 |
| ④ | 컬러 영상이 하얗게 날아감 (파랑 상자가 거의 흰색) | 조명 과다 (dome 600 + sun 2500) | dome 250, sun 900으로 낮춤. HSV 문턱값 IoU는 I3에서 측정 |
| ⑤ | 같은 구역 7에 정답 딸기 2개를 떨어뜨렸는데 하나는 구역 6 | 위 딸기가 굴러 떨어짐 (물리 정상) | 정답 JSON은 안정된 뒤 실제 위치로 구역을 다시 계산 (`zone`, `spawn_zone` 따로 기록) |
| ⑥ | 정답 딸기 최저점이 바닥 아래 0.9~1.5 mm | 충돌 convex hull(16 × 14 해상도)이 보이는 몸체 메시보다 작아 몸체가 바닥에 약간 묻힘 | 정답 최고점은 카메라가 보는 몸체 메시 기준. I3 ±5 mm 비교 때 이 1 mm를 감안 |
| ⑦ | Isaac 카메라 세로 화각이 42.5°가 아니라 42.8° | Isaac RTX는 정사각 픽셀: 수평 69.4°로 맞추면 세로는 영상 비율로 정해짐 | 노드는 `camera_info`의 K로 역투영하므로 문제없음. 렌더 결과가 fx = fy = 612.3, cx = 423.5, cy = 239.5와 오차 없이 일치 (I2 camera_info에 이 값) |
| ⑧ | 마스트 0.5 m에서 먼 쪽 테두리 모서리도 화면 밖 | 설계 3.2 표는 "가까운 쪽 모서리만 밖"으로 적혀 있었음 | 설계 3.2 수정 (먼 쪽도 위로 1~14 px 밖) |
| ⑨ | MiR 차체 윗면 높이가 자료마다 다름: 팀 코드 0.300 m, URDF `surface` 0.352 m, 모델 메시 경계상자 차체 0.303 m·레이저 덮개 0.3071 m | 경계상자 값은 팀 URDF(DFKI `mir_description`)로 만든 USD 메시를 잰 것 (실측 아님) | 사용자 결정으로 0.300 m 유지 (2026-12-11). 상판 아랫면이 메시와 3~7 mm 겹치지만 같은 강체라 물리 영향 없음 |
| ⑩ | `.bashrc` 프로필(UDP만)로 Isaac·노드를 띄우면 영상이 11~22%만 도착, 컬러·깊이 같은 stamp 짝이 2~4개/60 | 848 × 480 영상(1.2~1.6 MB)이 UDP 조각 수백 개로 나뉘고 Best Effort라 조각 하나만 잃어도 프레임 전체를 버림. camera_info·pose 같은 작은 메시지는 15 Hz 그대로 | 같은 PC 안에서는 양쪽 `fastdds_large_images.xml`(공유 메모리 16 MB) — 수신 100%. launch에 `fastdds_profile:=<파일>`을 직접 준다 (①). ⚠ PC를 나눠 UDP로 보내야 하면 소켓 버퍼·영상 압축 등 따로 검토 (I5) |
| ⑪ | 처음 시험에서 RTF 1.10, 벽시계 16.5 Hz, stamp − `/clock` 최대 133~267 ms로 FAIL | 측정 구간에 물리 안정 단계(`--settle-sec`, 벽시계 맞춤 없이 최대 속도)가 섞임. 또 처음에는 파이썬 콜백 안의 시각을 써서, 영상 90장/s 처리로 콜백이 밀린 만큼 시각이 틀어짐 | 시험이 Isaac 로그의 "ROS 2 발행 중"(맞춤 반복 시작)을 기다린 뒤 재고, 시각은 DDS `source_timestamp`·`received_timestamp`(rclpy 콜백 인자 2개)로 잼 → RTF 1.000, 15.00 Hz. Isaac 쪽: 맞춤은 stamp와 같은 시계(`SimulationManager.get_simulation_time`)로 하고, 0.1 s 넘게 뒤처지면 따라잡지 않고 기준을 다시 잡음 (몰아서 발행 방지) |
| ⑫ | 영상 stamp 4.1%가 보낼 때의 `/clock`보다 한 프레임(66.7 ms) 이전 | Isaac 렌더 파이프라인이 가끔 이전 렌더 결과를 다음 틱에 발행 (stamp는 그 렌더의 시뮬레이션 시각이라 맞는 값) | 컬러·깊이·semantic은 같은 stamp라 짝 맞추기에 영향 없음. `max_frame_age` 0.5 s 안. 기록만 |
| ⑬ | Isaac `ROS2CameraHelper`의 camera_info 주점이 W/2·H/2 (424, 240) | Isaac `camera_info_utils.py` 계산식. 렌더 영상은 (W−1)/2·(H−1)/2와 맞음 (⑦) | camera_info helper를 쓰지 않고 rclpy로 423.5, 239.5 발행. 424·240을 썼을 때 영향(I1 깊이로 계산): 바닥 +0.18 mm, 벽 ±0.5 mm, 기울기 0.006° — T0는 통과했을 값 |
| ⑭ | 놓은 딸기가 멈추지 않는다고 판정 (모든 놓기가 3 s 시간 초과) | Isaac `RigidPrim` 속도가 가만히 있는 딸기에서도 0.045 m/s, 7~49°/s로 읽힘 (실제 자세 변화는 0.5 s에 1 mm 미만) | 설계의 속도 기준(5 mm/s, 5°/s) 대신 **자세 기준**: 딸기 기준 꼭짓점 3개(x 최소·최대, z 최소)가 0.5 s 동안 1 mm 미만 움직이면 멈춤. 멈춤 0.8~1.07 s ⚠ 설계와 다름 |
| ⑮ | 딸기를 치운 뒤 시험이 딸기 픽셀을 −1(라벨 없음)로 셈 | `semantic_labels` JSON은 **그 프레임에 보이는 클래스만** 담고 `time_stamp`가 있음. 딸기가 안 보이면 strawberry 항목이 빠짐 | 라벨표를 영상과 같은 stamp로 짝지어 읽고, strawberry가 없으면 0픽셀. ⚠ **id는 Isaac 실행마다 바뀔 수 있음**: 여러 실행에서 strawberry 3·calyx 2였다가 `--phase pose` 재실행에서는 strawberry 2·calyx 3. 시험은 실행마다 라벨표에서 읽으므로 영향 없음. 노드를 손으로 띄울 때는 매번 라벨표 확인 필요 → `berry_semantic_ids` 자동 읽기 구현 검토 |
| ⑯ | 구역 7의 딸기 위에 놓은 딸기가 쌓이지 않고 옆 구역(3·8)으로 굴러감 | 누운 딸기 위는 둥글어 받침이 좁음 (물리 정상, 감쇠 선형 0.3·회전 2.0, 마찰 PhysX 기본) | 쌓기 T1·T2는 실제로 놓인 자리로 판정. 쌓인 상태를 시험하려면 딸기 사이에 끼워 놓기 등 배치 조정 필요 (I5) |
| ⑰ | 채우기에서 2번째 딸기부터 모두 `QUARANTINED` → 높이로 가득 차기 전에 격리로 `CRATE_FULL` | 구역(120 × 133 mm)에 누운 딸기 2개가 나란히 들어가는데, 둘째 딸기는 첫째 옆 바닥에 놓여 **구역 최고 높이가 안 바뀜** → 깊이 신호 없음(None), 인스턴스 신호만 그 구역 → 두 신호 불일치 `UNCERTAIN` → 재측정도 같음 → `QUARANTINED`. 틀린 판정은 아님 (보수 판정) | ✅ 옆자리 예외 추가 (사용자 승인 2026-12-11, 3.8): 새 픽셀 자리의 픽셀별 높이 증가로 깊이를 다시 확인. Isaac 채우기 격리 14 → 0, 처음 35번 틀린 판정 0. 대신 가득 참이 안 나옴(⑳) |
| ⑱ | HSV 마스크가 Isaac 실행마다 다르게 동작 (같은 장면·시드에서 IoU 0.00~0.07 / 0.53~0.72) | Isaac 딸기 색이 실행마다 다름: 5번 중 4번(I1 2번 포함)은 분홍빛 RGB 약 (218, 136, 130), 채도 중앙 0.40 → `min_saturation` 0.40 경계라 절반이 탈락하고 열기·최소 면적에서 더 빠짐. 1번은 빨강 (222, 85, 110), 채도 0.60 → 통과. 딸기 재질은 `displayColor` 꼭짓점 색(팀 메시: 선형 (0.715, 0.151, 0.087) 중앙, 씨앗 노랑 포함)을 `UsdPrimvarReader`로 읽고 대체색 (0.7, 0.05, 0.05) — 빨강 실행은 꼭짓점 색 대신 대체색이 쓰인 것으로 추정 (확인 안 함) | ⚠ 미해결. HSV 문턱값을 Isaac 분홍빛 딸기 기준으로 재조정하거나, 재질을 꼭짓점 색 대신 고정 색으로 바꿔 실행마다 같게. `gt_semantic`은 영향 없음. 마스크가 딸기를 놓치면 높이맵도 0이 되어 놓은 딸기가 `NOT_FOUND`(`BERRY_DROPPED`)로 판정됨 (옆자리 규칙 뒤 `hsv` 실행: 채우기 틀린 판정 16) |
| ⑲ | 패키지 `crate_pose.yaml`로 띄우면 팔 기준 상자 위치가 Isaac 정답과 40.25 mm 다름 | 예시값 `base_to_crate_seat` (0, 0, 0.55) vs 장면 (−0.004485, 0, 0.51) (MiR 윗면 0.30 + 상판 0.20 + 바닥 판 0.01) | ✅ 사용자 결정 (2026-12-11): `crate_pose.yaml` A·B `base_to_crate_seat`를 (−0.004485, 0, 0.51)로 변경. pytest 177, `ros_smoke_crate_pose_provider.py` 10/10, Isaac `--phase pose` 0.00 mm. ⚠ 상판 높이 0.20은 미정이라 실기에서 다시 잼 |
| ⑳ | 옆자리 규칙 뒤 채우기에서 80개를 놓아도 `CRATE_FULL`이 안 나옴 | 구역 선택기의 가득 참 기준은 구역 높이 ≥ 34 mm(h_full 70 − 딸기 최대 36). 누운 딸기 한 층은 측정 구역 높이 20~34 mm라 거의 넘지 않고, 600 × 400 상자 한 층에 누운 딸기가 수십 개 들어감. 이전에는 둘째 딸기 격리가 우연히 상자당 약 30개로 막아 주었음 | ✅ 사용자 결정 (2026-12-11): 구역당 개수 상한 2 (`zone_manager.yaml max_berries_per_zone`, 3.10·3.11). Isaac 채우기 다시 실행: 32번 놓고 `CRATE_FULL`, 틀린 판정 0, 격리 0, 장부 loaded 32 = 실제 32. 구역별 장부 개수 [2,2,2,2,2,2,2,2,4,2,2,2,2,2,2] (구역 8은 굴러온 딸기 2개 포함), 정답(중심 구역) [1,2,2,2,2,2,2,2,4,3,2,2,2,2,1] |
| ㉑ | 빽빽한 상자에서 다른 딸기 위에 얹힌 딸기를 `NOT_FOUND`(`BERRY_DROPPED`)로 판정 (80번 중 5) | 얹힌 딸기는 새 픽셀이 대부분 기존 딸기 마스크(2 px 넓힘) 안이라 인스턴스 신호가 없고, 구역 최고 높이도 11 mm 이상 오르지 않음 → 두 신호 모두 없음 | 구역당 상한 2(⑳)로 32개에서 멈추므로 이번 실행에서는 나오지 않음 (틀린 판정 0, 위층 0개). 상한을 3 이상으로 올리면 다시 확인 필요 ⚠ |
| ㉒ | 구역당 상한 2가 필요 없어 보임 (사용자 관찰: 딸기가 서로를 잘 가리지 않아 쌓아도 됨) | 상한 2는 ⑳의 임시 대책이었고, 실제 상자는 2층(h_full 70 mm)까지 채우는 것이 목표 | 상한 폐지 (`max_berries_per_zone: 0`). 가득 참은 구역마다 딸기가 얹혀 34 mm를 넘을 때 (추정 상자당 170개 이상). Isaac 채우기 다시 실행 필요 ⚠ — ㉑(얹힌 딸기 `NOT_FOUND`)이 다시 나오는지 확인. 미리 채운 상자 샘플 `--prefill`(README)로 중간 상태에서 바로 시험 가능 |

## 9. 남은 것

| 구분 | 항목 |
|---|---|
| Isaac PC에서 확인 | ~~장면 구성(상자 collider, 마스트 + D435, 딸기 의미 라벨)~~ I1 완료 (7장). ~~I2 ROS 발행~~ 완료 (7장, Fast DDS는 양쪽 `fastdds_large_images.xml`로 통일 — 8.7 ⑩). ~~I3 단독 시험~~ 완료 (7장: T0·T1·T2·채우기, `gt_semantic` 노이즈 k ≤ 5에서 ±5 mm). I3에서 남긴 것: ~~같은 구역 둘째 딸기 `QUARANTINED`(⑰)~~ 옆자리 예외로 해결, ~~가득 참 기준(⑳)~~ 구역당 상한 2로 해결, 빽빽할 때 얹힌 딸기 `NOT_FOUND`(㉑, 상한 2에서는 안 나옴), HSV 실행마다 다름·문턱값(⑱), `berry_semantic_ids` 자동 읽기 미구현(⑮). 남은 것: I4 팔 연동·마스트 높이(DV6~DV8), I5 강건성(DV10) |
| 값 확인 | `crate_pose.yaml` 고정 변환: `base_link → crate_seat`는 Isaac 장면 값 (−0.004485, 0, 0.51) m로 변경함 (MiR 윗면 0.300 + 상판 0.20 + 바닥 판 0.010, ⚠ 상판 높이 미정 — 실기에서 다시), `harvest_base_to_arm`은 M0609 URDF로. 측정 노드 `tcp_frame` 이름, 마스트 허용 오차 ±0.5°, HSV 문턱값 (I3: Isaac 분홍빛 딸기 채도 중앙 0.40 = 지금 `min_saturation` — 재조정 필요, 8.7 ⑱) |
| 팀 합의 (설계 7.1) | 슬롯 → 구역 의미 변경(#1, #2), 메시지·오류 코드 추가(#5), 임시 토픽을 `RobotStatus`·`ConveyorStatus`·`SetMotionLock`으로 교체, **상자 크기 충돌(#11, 600 × 400 유지 결정)** |
| 다른 파트 | `place_controller`·`fleet_manager`에서 T1·T2 호출과 `ReserveSlot` 사용, DB 기록, YOLOv8-seg 학습(`model` 방식), 실기용 `tag_corrected` |
