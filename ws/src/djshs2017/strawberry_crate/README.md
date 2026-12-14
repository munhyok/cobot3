# strawberry_crate

깊이 카메라 높이맵으로 딸기를 놓을 구역을 고르고 적재를 확인하는 패키지.
설계: [`docs/flowchart/crate_height_map_camera_design.md`](../../../../docs/flowchart/crate_height_map_camera_design.md) (외부 상자 카메라 기준으로 쓴 문서 — 아래 변경 사항이 우선)

## 2026-12-13 변경: 새 상자 기준의 가득 참 (두 층)

호태식 님 상자 모델(`world/box/box.json`)의 채움 상자를 기준으로 다시 잡았다 (높이는 안쪽 바닥 기준, 림 윗면 = 77 mm).

| 상자 모델 | 평균 높이 | 최고 높이 | 딸기 수 |
|---|---|---|---|
| 25 % | 17 mm | 48~52 mm | 48~53 |
| 50 % | 36 mm | 77 mm | 89~96 |
| 100 % (림 위 딸기 정리) | 51~53 mm | 77 mm | 139~146 |

| 항목 | 12-12 | 지금 |
|---|---|---|
| 상자 깊이 | 75 mm 가정 | 77 mm (바깥 80 − 바닥 두께 3, 상자 모델 값). 구역 격자 다시 생성 |
| 구역 가득 참 | 최고 높이 ≥ 40 mm 또는 평균 높이 ≥ 20 mm (25 % 상자에서 멈춤) | 최고 높이 ≥ 65 mm 또는 평균 높이 ≥ 36 mm (50 % 상자 수준, 약 90개) |
| 림 초과 | 없음 | 어느 구역이든 최고 높이 > 77 mm면 상자 가득 참 (`OVER_RIM`) → 교환 |
| 상자 채움 비율 (12-13 추가) | 없음 | 상자 채움 비율 ≥ 0.95이면 상자 가득 참 (`CRATE_FILL`) → 교환. `crate_full_ratio` ⚠ 가정값 (Isaac 물리 채우기 6회, 합성 깊이 측정: 104 ~ 120개에서 끝나고, 그 전에 림 초과로 먼저 끝난 것 2회. 0.90이면 96 ~ 106개·1회, 0.80이면 83 ~ 92개·0회) |
| 측정 없이 놓기 | 파지 높이 82 mm, 구역당 4개 | 그대로 (한 층까지만. `blind_zone_height_m: 0.040`으로 따로 둠) |

⚠ 평균 36 mm에서 실제로 약 90개가 들어가는지, 구역 중심에 놓은 딸기가 림을 넘는 일이 얼마나 생기는지는 Isaac 채우기 시험으로 확인해야 한다.

### 채우는 순서: 팔에서 먼 열부터 (2026-12-13)

상자를 세로로 실으면 팔이 상자의 X 끝에 있다. `zone_selector.yaml`의 `far_column_first: true`이면 동률일 때
① 팔에서 먼 열부터 ② 같은 열에서는 카메라에서 먼 칸부터 채운다 (`fill_order(..., far_column_first=True)`).
크게 기울여 놓는 먼 열을 먼저 놓기 위한 것이다. 구역 선택의 1순위는 여전히 채움 비율이라, 이 순서는 동률을 가를 때만 쓰인다.
`false`면 이전 순서(카메라에서 먼 줄부터)다.

## 2026-12-12 변경: 손목 카메라 · 채움 비율 방식

아래 표의 상자 깊이·가득 참 수치는 12-12 값이다. 지금 값은 위 12-13 표를 본다.

핵심 모듈(`core/`)과 설정(`config/`)만 바꿨다. 통신(노드·메시지·launch)과 Isaac 장면은 아직 예전 방식 그대로다.

| 항목 | 예전 | 지금 |
|---|---|---|
| 카메라 | 상자 옆 마스트의 전용 카메라 (고정) | M0609 손목 D455. 딸기를 든 채 촬영 자세에 멈춰서 잰다 (프레임마다 FK로 구한 카메라 자세 사용) |
| 상자 | 600 × 400 예시 (안쪽 570 × 370 × 100) | 화성 멀티박스 525 × 330 × 80 (안쪽 바닥 455 × 280, 깊이 75 가정) → 5 × 3 = 15구역 |
| 구역 선택 | 최고 높이가 가장 낮은 구역 | **채움 비율**(구역 평균 높이 ÷ 20 mm)이 가장 낮은 구역. 놓는 점은 항상 구역 중심 |
| 구역 가득 참 | 최고 높이 ≥ 34 mm | 최고 높이 ≥ 40 mm 또는 채움 비율 ≥ 1.0. 모든 구역이 가득 차면 상자 가득 참 |
| 구역별 개수 | 장부가 셈 (상한 옵션) | 세지 않는다 (딸기가 굴러도 측정값이 따라감). 상자 전체 개수만 센다 |
| 놓는 높이 | TCP = 놓는 높이 + 90 mm, 완전 개방 | 파지 위치(패드 중심) = 구역 최고 높이 + 42 mm (30 mm와 "니퍼 팁 32 mm + 여유 10 mm" 중 큰 값), 약 10°만 벌림 |
| 이웃 구역 검사 | 손가락이 이웃 더미에 닿는지 검사 | 없음 (벌린 그리퍼 반폭 35 mm가 9 cm 칸 안에 들어감) |
| 적재 확인 | 같은 픽셀끼리 비교 + 새 딸기 픽셀 덩어리 | 직전 측정과 5 mm 높이 격자 비교 (늘어난 부피). 다음 딸기를 들고 왔을 때 확인 |
| 측정을 못 쓸 때 | 예약 거절 | `allow_blind`로 채우는 순서대로 돌아가며 놓기 (구역당 4개까지) |
| 높이맵 유효 규칙 | MiR 이동·30초 경과 시 무효 | 없음 (매번 새로 잼). 직전 적재보다 이전 측정만 무효 |

아직 맞추지 않은 것 (통신 설계 후):
- ~~`nodes/crate_height_mapper.py`, `nodes/zone_manager.py`, `strawberry_crate_msgs`가 없어진 값을 참조~~ → 2026-12-14에 맞췄다 (아래 "ROS 노드").
- `isaac/crate_scene*.py`: 마스트 카메라·600 × 400 상자 장면 그대로. `test/test_isaac_scene_layout.py`의 6개 항목은 보류(SKIP) 표시.
- 손목 카메라 장착 위치(`T_tcp_cam`), 촬영할 때의 자기 가림 마스크(`Frame.self_mask`)를 만드는 부분.

## 기능별 단독 테스트

다른 파트와 병합하기 전까지 **기능마다 따로** 돌려볼 수 있게 만든다.

- 각 기능은 `strawberry_crate/core/`의 파일 하나와 `test/`의 테스트 파일 하나로 짝을 이룬다.
- 테스트 파일은 ROS·colcon 설치 없이 **그 파일 하나만** 실행해도 된다 (numpy, PyYAML만 필요).
- pytest가 없어도 `python3 test/<파일>`로 실행된다.

이 폴더(`strawberry_crate/`)에서 실행한다.

| 기능 | 파일 | 단독 테스트 | 직접 돌려보기 | 상태 |
|---|---|---|---|---|
| 구역 격자 (설계 9.2, 9.3) | `core/zone_grid.py` | `python3 test/test_zone_grid.py` | `python3 scripts/generate_zone_grid.py --png zones.png --camera-side 1 --arm-side -1` | 완료 |
| 카메라 모델·역투영 (설계 8.4) | `core/camera_model.py` | `python3 test/test_camera_model.py` | 설정 `config/crate_cam.yaml` | 완료 |
| 프레임 필터 (설계 8.4 a~b) | `core/depth_filter.py` | `python3 test/test_depth_filter.py` | | 완료 |
| 바닥 평면·T0 점검 (설계 8.4 T0, 5.1, 9.5) | `core/floor_plane.py` | `python3 test/test_floor_plane.py` | 합성 장면 `test/synthetic_scene.py` | 완료 |
| 높이맵: 구역 최고 높이·평균 높이, 자기 가림 제외 | `core/height_map.py` | `python3 test/test_height_map.py` | 합성 장면에 딸기 타원체·라벨 | 완료 (12-12 변경) |
| 딸기 마스크 (설계 8.5 ②) | `core/crate_segmenter.py` | `python3 test/test_crate_segmenter.py` | 설정 `config/crate_segmenter.yaml`, 합성 장면 컬러 렌더링 `render_rgb` | 완료 |
| 구역 선택: 채움 비율, 가득 참, 측정 없이 놓기 | `core/zone_selector.py` | `python3 test/test_zone_selector.py` | 설정 `config/zone_selector.yaml` | 완료 (12-12 변경) |
| 적재 확인: 높이 격자 비교 | `core/placement_verifier.py` | `python3 test/test_placement_verifier.py` | 놓기 전·후 합성 장면, 쌓임·옆자리·다른 촬영 자세 포함 | 완료 (12-12 변경) |
| D435 노이즈 모델 (설계 8.6) | `core/noise_model.py` | `python3 test/test_noise_model.py` | 높이맵 통합 확인 포함 (k = 3, ±5 mm) | 완료 |
| 측정 흐름: 손목 카메라 자세, 직전 적재 확인 | `core/crate_measurement.py` | `python3 test/test_crate_measurement.py` (약 30 s) | 설정 `config/crate_measurement.yaml`, 가짜 시계·합성 프레임 공급기 `World` | 완료 |
| 설정 읽기 | `crate_setup.py` | `python3 test/test_crate_setup.py` | `config/` 전체 → 카메라·격자·분할기·측정 파라미터 | 완료 |
| ROS 영상 변환·짝 맞추기 | `frame_io.py` | `python3 test/test_frame_io.py` | rclpy 없이 | 완료 |
| 팔 기준 상자 위치 (설계 4.4) | `core/crate_pose.py` | `python3 test/test_crate_pose.py` | 설정 `config/crate_pose.yaml` (고정 변환은 예시값 ⚠) | 완료 |
| 구역 예약 장부: 닿지 않는 구역 제외, 측정 없이 예약 | `core/zone_book.py` | `python3 test/test_zone_book.py` | 설정 `config/zone_manager.yaml` | 완료 (12-12 변경) |
| launch 인자별 띄울 것 | `launch/crate_robot.launch.py` | `python3 test/test_launch_plan.py` | ROS launch 패키지 필요 | 완료 |
| Isaac 장면 치수·자세 (설계 7.3) | `isaac/crate_scene_layout.py` | `python3 test/test_isaac_scene_layout.py` | Isaac 장면 `isaac/crate_scene.py` (아래) | 예전 장면 기준 — 6개 항목 보류 |
| Isaac ROS 발행 순수 함수 (설계 4.3, I2) | `isaac/crate_ros_bridge.py` | `python3 test/test_isaac_ros_logic.py` | Isaac 시험은 장면을 손목 카메라로 바꿀 때 새로 만든다 | 완료 |
| Isaac 실행 중 딸기 놓기 제어 (I3) | `isaac/crate_test_control.py` | `python3 test/test_isaac_test_control.py` | 〃 | 완료 |

전체 실행: `python3 -m pytest test -q`

## ROS 노드 (`crate_height_mapper`)

메시지는 팀 합의 전까지 임시 패키지 `../strawberry_crate_msgs`에 있다 (설계 4.3).

```bash
cd ~/cobot3/ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select strawberry_crate_msgs strawberry_crate
source install/setup.bash
ros2 run strawberry_crate crate_height_mapper --ros-args -r __ns:=/robot_a
```

카메라는 수확 로봇 팔 손목의 D455 한 대다 (A·B 측정 노드가 같은 카메라를 본다).

| 파라미터 | 기본값 | 뜻 |
|---|---|---|
| `camera_ns` | `/camera` | 이 아래의 `color/image_raw`, `aligned_depth_to_color/image_raw`, `color/camera_info`를 구독. 가짜 카메라는 `crate_cam` |
| `camera_pose_source` | `tf` | `tf` = 프레임마다 그 시각의 TF `<r>/crate_seat` ← `camera_frame`을 읽는다. `nominal` = `config/crate_cam.yaml`의 공칭 촬영 자세 (시험용) |
| `camera_frame` | `camera_color_optical_frame` | 카메라 광학 프레임 이름 |
| `arm_still_sec` | `0.3` | 카메라 자세가 이 시간 동안 2 mm · 0.5°(`crate_measurement.yaml`) 안에 머물러야 팔이 멈춘 것으로 본다 |
| `tf_timeout_sec` | `0.2` | 프레임 시각의 TF를 기다리는 시간 |

- TF를 못 읽으면 공칭 자세로 넘어가지 않고 측정이 `CAMERA_INVALID`로 실패한다. 팔이 계속 움직이면 `ARM_CLEARANCE_FAILED`.
- TF 사슬: `<r>/crate_seat` ← `m0609_base`(`crate_pose_provider`가 발행) ← … ← `camera_color_optical_frame`(팔 `robot_state_publisher` + 손목 카메라 장착 변환). 손목 장착 변환(`T_tcp_cam`)은 아직 우리 쪽에 없다.
- launch: 카메라가 한 대이므로 `crate_system.launch.py`는 노이즈 주입 노드를 `robot_a` 쪽에 하나만 띄운다. `fake_camera:=true`면 로봇마다 가짜 카메라·주입 노드가 따로 뜨고, 가짜 카메라가 카메라 자세 TF도 낸다.

Isaac 없이 시험 (가짜 카메라 + 측정 노드 + 서비스 호출을 한 프로세스에서):

```bash
cd ~/cobot3/ws/src/djshs2017/strawberry_crate
python3 test/ros_smoke_crate_height_mapper.py      # 위 source 두 개를 한 터미널에서
```

Isaac과 같은 구성(노이즈 없는 깊이 → `depth_noise_injector` → 측정 노드)으로 시험:

```bash
python3 test/ros_smoke_crate_height_mapper.py --with-injector
python3 test/ros_smoke_depth_noise_injector.py     # 주입 노드만: k=0이면 그대로, k=3 노이즈 크기, 실행 중 변경
```

Isaac에서는 깊이 토픽을 `<camera_ns>/aligned_depth_to_color/image_raw_clean`(기본 `/camera/...`)으로 발행하게 하고 노이즈 주입 노드를 하나 띄운다:

```bash
ros2 run strawberry_crate depth_noise_injector --ros-args -p k:=3.0
ros2 param set /depth_noise_injector k 8.0     # 실행 중 노이즈 배수 변경 (강건성 시험)
```

가짜 카메라만 따로 띄우고 직접 호출해 볼 수도 있다 (측정 노드는 `-p camera_ns:=crate_cam -p camera_frame:=robot_a/fake_camera_optical_frame`으로 띄운다):

```bash
python3 scripts/fake_crate_camera.py --ros-args -r __ns:=/robot_a
ros2 service call /robot_a/measure_crate strawberry_crate_msgs/srv/MeasureCrate "{reason: 0}"
ros2 topic pub --once /robot_a/fake_scene std_msgs/msg/String "{data: '2,12,7'}"
```

## 팔 기준 상자 위치 노드 (`crate_pose_provider`)

수확 로봇 쪽에 하나만 띄운다. Isaac 정답 위치 `/sim/ground_truth/{harvest,robot_a,robot_b}/pose`와 `/<r>/motion_locked`를 받아 `/<r>/crate_pose_in_arm`, `/<r>/crate_pose_status`를 내고, 같은 값을 TF `m0609_base` → `<r>/crate_seat`로도 낸다 (`publish_tf`, 기본 true. 위치가 유효할 때만).

```bash
ros2 run strawberry_crate crate_pose_provider                                   # source: ground_truth
ros2 run strawberry_crate crate_pose_provider --ros-args -p source:=ground_truth_noisy   # 강건성 시험
python3 test/ros_smoke_crate_pose_provider.py                                   # Isaac 없이 시험
```

⚠ `config/crate_pose.yaml`의 고정 변환(수확 로봇 → 팔, MiR → 상자)은 예시값이다. URDF에서 확인해 넣는다.

⚠ `mir_stopped`·`crate_locked`(Bool), `mir_moved`·`crate_exchanged`·`crate_external_placement`(Empty)와 `motion_locked`(Bool)는 `RobotStatus`·`ConveyorStatus`·`SetMotionLock` 정의 전 임시 토픽이다.

## 구역 예약 장부 노드 (`zone_manager`)

v3 `slot_manager`의 높이맵판 임시 구현이다. A·B를 노드 하나가 관리한다. 서비스 `/farm/reserve_slot`(`ReserveSlot.srv`, v3 형식), 상태 `/<r>/crate_status`.

- `slot_pose` = (구역 중심 x, y, **놓을 때 파지 위치 높이**) + 손가락이 벌어지는 방향(z축 회전).
- RESERVE에 `allow_blind: true`를 주면 높이맵을 쓸 수 없을 때 채우는 순서대로 예약한다 (응답 `blind: true`, 높이는 설정의 기본값).
- RELEASE에 `final_slot_state: UNREACHABLE`을 주면 그 구역을 '팔이 닿지 않음'으로 표시해 후보에서 뺀다.
- 높이맵의 `placement_result`가 `NOT_FOUND`(직전에 놓은 딸기가 상자에 없음)면 적재 수를 하나 줄인다 (측정마다 한 번만).

```bash
ros2 run strawberry_crate zone_manager
python3 test/ros_smoke_zone_manager.py      # 가짜 카메라 + 측정 노드 + 이 노드
ros2 service call /farm/reserve_slot strawberry_crate_msgs/srv/ReserveSlot \
  "{operation: 0, request_id: 'r1', robot_id: robot_a, crate_id: crate-001, requested_slot_index: -1}"
```

순서: T0(BASELINE) → `RESERVE` → 놓기 → T2(POST_PLACE) → `COMMIT`(`OCCUPIED`/`QUARANTINED`). `HEIGHTMAP_STALE`이면 T1(PRE_SELECT) 후 다시 `RESERVE`, `CRATE_FULL`이면 상자 교환.

⚠ v3 `slot_manager`가 생기면 둘 중 하나만 띄운다 (`crate_system.launch.py zone_manager:=false`). `motion_lock_token`은 확인하지 않는다.

## launch

```bash
ros2 launch strawberry_crate crate_system.launch.py                       # Isaac: A·B 측정 + 노이즈 주입 + 상자 위치 + 구역 장부
ros2 launch strawberry_crate crate_system.launch.py fake_camera:=true     # Isaac 없이 (가짜 카메라, 상자 위치는 TF_INVALID)
ros2 launch strawberry_crate crate_robot.launch.py robot:=robot_a sim:=false   # 실기 로봇 하나 (RealSense 드라이버는 따로)
ros2 launch strawberry_crate crate_robot.launch.py --show-args            # 인자 목록
python3 test/ros_smoke_crate_launch.py                                    # launch 시험 (Isaac 없이)
```

가짜 카메라 장면 바꾸기: `ros2 topic pub --once /robot_a/fake_scene std_msgs/msg/String "{data: '2,12'}"`

⚠ 큰 영상(848×480)은 Fast DDS 기본 설정으로는 프로세스 사이에 오지 않는다. launch가 `config/fastdds_large_images.xml`을 `FASTRTPS_DEFAULT_PROFILES_FILE`로 자동 지정한다(이미 지정돼 있으면 그대로). **Isaac Sim도 같은 환경 변수로 띄울 것:**

```bash
export FASTRTPS_DEFAULT_PROFILES_FILE=$(ros2 pkg prefix strawberry_crate)/share/strawberry_crate/config/fastdds_large_images.xml
```

## Isaac 장면 (`isaac/crate_scene.py`, Isaac PC)

MiR250 A·B + 상판 + 상자(600 × 400, 파랑) + 마스트 + 상자 카메라(848 × 480, 수평 69.4°) + 딸기. 카메라 장착은 `config/crate_cam.yaml` 그대로 쓴다. `--ros`면 ROS 2로 발행한다 (아래).

```bash
cd ~/cobot3/ws/src/djshs2017/strawberry_crate
~/isaacsim/python.sh isaac/crate_scene.py                                         # GUI
~/isaacsim/python.sh isaac/crate_scene.py --check --headless                      # 완료 기준 확인 → 마지막 줄 n/m 통과
~/isaacsim/python.sh isaac/crate_scene.py --check --headless --robots robot_a --berries 2,12,7,7   # 딸기 (같은 번호 = 쌓기)
~/isaacsim/python.sh isaac/crate_scene.py --check --headless --cam-yaml /tmp/cam_0p7.yaml          # 다른 마스트 높이
```

- 결과: `isaac/out/check/` (컬러·깊이·semantic PNG, 모서리 겹친 그림, `check_summary.json`, 딸기 정답 `<r>_berries_gt.json`). `isaac/out/`은 git에서 제외.
- `--mast-height`·`--mast-side`가 YAML과 다르면 장면을 만들지 않는다 (측정 노드가 YAML 장착값으로 역투영하므로). 충돌만 볼 때는 `--allow-yaml-mismatch`.
- 그 밖의 인자: `--mir urdf|box`, `--module-h 0.20`, `--crate-offset-x`, `--robot-a-pose x,y,yaw`, `--seed` (`--help`).
- ⚠ 종료 코드는 FAIL이 있어도 0이다 (`SimulationApp.close()`). 마지막 `n/m 통과` 줄로 판정한다.

### ROS 2 발행 (`--ros`, I2)

```bash
# 터미널 1: Isaac (래퍼가 ROS_DISTRO·내장 Jazzy 라이브러리·Fast DDS 프로필을 맞추고, /opt/ros 경로는 뺀다)
isaac/run_crate_scene.sh --ros --berries 2,12,7            # GUI, --headless 가능, --duration 60 (시뮬레이션 s)
# 터미널 2: 노드 — Isaac과 같은 Fast DDS 프로필 (.bashrc가 다른 프로필을 지정해 두었으면 auto로는 안 바뀜)
ros2 launch strawberry_crate crate_system.launch.py \
  fastdds_profile:=$(ros2 pkg prefix strawberry_crate)/share/strawberry_crate/config/fastdds_large_images.xml
```

| 토픽 (r = robot_a, robot_b) | 형식 | 발행 |
|---|---|---|
| `/<r>/crate_cam/color/image_raw` | Image rgb8 | OmniGraph `ROS2CameraHelper` |
| `/<r>/crate_cam/aligned_depth_to_color/image_raw_clean` | Image 32FC1 (m) | 〃 (노이즈 주입 노드가 `image_raw`로) |
| `/<r>/crate_cam/semantic_segmentation`, `…/semantic_labels` | Image 32SC1, String(JSON) | 〃 |
| `/<r>/crate_cam/color/camera_info` | CameraInfo, K = 612.33 / 423.5 / 239.5 | rclpy (Isaac helper의 주점 W/2·H/2를 피함) |
| `/sim/ground_truth/{robot_a,robot_b,harvest}/pose` | PoseStamped, `map` | rclpy. harvest는 `--harvest-pose` 자리 임시 ⚠ |
| `/<r>/mir_stopped`, `crate_locked`, `motion_locked` / `mir_moved` | Bool / Empty | rclpy, ⚠ 임시 토픽 |
| `/clock` | Clock | OmniGraph |

- 15 Hz (렌더 1/15 s, 물리 1/60 s), 벽시계에 맞춰 돈다 (`--no-realtime`이면 최대 속도).
- semantic 클래스 id는 실행마다 바뀔 수 있다 (대부분 calyx 2, strawberry 3이었으나 I3 재실행에서 strawberry 2, calyx 3). 장면을 바꾸면 `semantic_labels`로 확인해 `berry_semantic_ids`에 넣는다.
- ⚠ 이 PC `.bashrc`의 UDP 프로필로 띄우면 영상이 11~22%만 온다. Isaac·노드 모두 `fastdds_large_images.xml`을 쓴다 (래퍼 기본값, 노드는 위처럼 직접 지정).
- 시험 결과 (2026-12-11, 예전 Isaac 시험): 14/14 (A안), 9/14 (`.bashrc` 프로필).

### Isaac 시험 (I3) — 2026-12-14 삭제

`test/ros_smoke_isaac_topics.py`, `ros_smoke_isaac_place.py`, `ros_smoke_isaac_measure.py`와 도우미 `test/isaac_crate_client.py`는 지웠다. 마스트 카메라·600 × 400 상자 장면과 예전 메시지 필드(`reused`, `stacked` 등)에 맞춘 시험이라 지금 노드와는 돌지 않는다. Isaac 장면을 손목 카메라로 바꿀 때 새로 만든다 (예전 것은 git 기록에 있다). 아래는 그때의 기록이다.

- 실행 중 딸기 제어는 `/sim/crate_test/cmd`에 JSON: `{"seq":1,"op":"place","robot":"robot_a","zone":7}`, `"on_top":true`(쌓기), `"offset":[dx,dy]`, `{"op":"clear"}`, `{"op":"query","robot":"robot_a"}`. 딸기가 멈추면 `/sim/crate_test/result`에 정답(구역별 높이·딸기 위치)이 온다. Isaac을 `--ros --berry-pool N`으로 띄워야 한다.
- 결과 (2026-12-11): 놓기 제어 12/12, 측정 노드까지 33/33. `gt_semantic` 노이즈 k ≤ 5에서 명확 딸기 구역 최대 오차 4.17 mm.
- 같은 구역 둘째 딸기는 옆자리 예외로 `OCCUPIED` (새 딸기 자리 높이 증가로 확인, 이전에는 `QUARANTINED`). 가득 참은 높이 34 mm 기준에 더해 **구역당 개수 상한** (`config/zone_manager.yaml`의 `max_berries_per_zone: 2`, 15구역 × 2 = 약 30개)으로 판단 — Isaac 채우기 32개에서 `CRATE_FULL`, 틀린 판정 0. COMMIT할 때 `ROLLED`면 `requested_slot_index`에 실제 구역(`detected_zone_index`)을 넣는다 (−1 = 예약 구역). HSV는 Isaac 실행마다 딸기 색이 달라 결과가 바뀜 — 코드 요약 8.7 ⑰·⑱. semantic 딸기 id는 Isaac 실행마다 바뀔 수 있음(3 또는 2) — 노드를 손으로 띄울 때는 `semantic_labels`로 확인 (8.7 ⑮).
- `crate_pose.yaml`의 `base_to_crate_seat`는 Isaac 장면 값 (−0.004485, 0, 0.51) m (이전 예시값 0.55, 2026-12-11 변경). 상판 높이는 미정이라 실기에서 다시 잰다.

## 구역 격자 만들기

1. `config/crate_type.yaml`에 실측한 상자 안쪽 치수를 넣는다 (지금은 600 × 400 상자 예시값).
2. `python3 scripts/generate_zone_grid.py`를 실행하면 `config/zones_<crate_type>.yaml`이 만들어진다.
3. 이 YAML은 직접 고치지 않는다. 불러올 때 입력값으로 다시 계산해 값이 다르면 거부한다.

## 폴더·파일별 설명

판단(계산)은 모두 `strawberry_crate/core/`에 있고 ROS를 쓰지 않는다. `nodes/`는 토픽·서비스를 `core`에 연결만 한다.

### `strawberry_crate/core/` — 판단 부분 (numpy, PyYAML만)

| 파일 | 하는 일 |
|---|---|
| `types.py` | 공용 데이터 클래스. 길이는 m, 좌표는 `<r>/crate_seat`(상자 안쪽 바닥면 중심) 기준 |
| `error_codes.py` | 오류 코드 문자열 모음 (v3의 기존 코드와 이 설계에서 새로 제안한 코드를 구분) |
| `euler.py` | 회전 행렬 ↔ 오일러 각(RPY) ↔ 쿼터니언 변환 |
| `camera_model.py` | 핀홀 카메라 내부 파라미터와 장착 자세, 깊이 영상 → 상자 좌표 점으로 역투영 |
| `depth_filter.py` | 깊이 영상 필터: 여러 프레임의 픽셀별 중앙값 등 |
| `floor_plane.py` | 빈 상자(T0)의 바닥 평면 맞춤, 상자 자세·벽 점검 |
| `zone_grid.py` | 상자 치수·그리퍼 크기 → 고정 구역 격자 생성, YAML 저장·불러오기(값이 다르면 거부) |
| `height_map.py` | 역투영한 점 + T0 바닥 평면 → 구역별 최고 높이·평균 높이·커버리지 |
| `crate_segmenter.py` | 딸기 마스크·인스턴스 (`gt_semantic` / `hsv` / `model` 중 선택) |
| `zone_selector.py` | 구역 높이 → 놓을 구역 선택 (채움 비율이 가장 낮은 구역, 가득 참·불확실 판정) |
| `placement_verifier.py` | 놓기 전·후 높이 격자를 비교해 딸기가 상자에 들어갔는지, 어느 구역인지 판정 |
| `noise_model.py` | D435 깊이 노이즈 모델 (Isaac 깊이에 노이즈를 넣을 때와 테스트에서 사용) |
| `crate_measurement.py` | 측정 흐름 전체(사전 조건 대기 → 프레임 묶음 → 안정 판정 → 높이맵 → 직전 적재 확인) |
| `crate_pose.py` | 정답 위치들로 팔 기준 상자 위치 계산, 정지 판정, `TF_INVALID` 처리 |
| `zone_book.py` | 구역 예약 장부: 예약·갱신·확정·해제, 구역당 개수 상한, 닿지 않는 구역 제외 |

### `strawberry_crate/` (패키지 루트)

| 파일 | 하는 일 |
|---|---|
| `crate_setup.py` | `config/` 폴더를 읽어 카메라·격자·분할기·측정 파라미터 객체를 만든다 (노드와 테스트가 같이 씀) |
| `frame_io.py` | ROS 영상 메시지 → numpy, 컬러·깊이 시각 짝 맞추기, 프레임 버퍼 (rclpy 없이 테스트 가능) |

### `strawberry_crate/nodes/` — ROS 2 노드

| 파일 | 실행 이름 | 하는 일 |
|---|---|---|
| `crate_height_mapper.py` | `crate_height_mapper` | 상자 높이맵 측정 노드. 로봇마다 하나 (`/robot_a`, `/robot_b`). 서비스 `measure_crate` |
| `depth_noise_injector.py` | `depth_noise_injector` | Isaac 전용. 노이즈 없는 깊이(`image_raw_clean`)에 D435 수준 노이즈를 넣어 `image_raw`로 다시 발행 |
| `crate_pose_provider.py` | `crate_pose_provider` | 팔 기준 상자 위치 발행. 수확 로봇 쪽에 하나만 띄우고 A·B를 함께 계산 |
| `zone_manager.py` | `zone_manager` | 구역 예약 장부 노드 (`/farm/reserve_slot`). v3 `slot_manager`의 임시 대체 |

### `launch/`

| 파일 | 하는 일 |
|---|---|
| `crate_robot.launch.py` | 로봇 하나(A 또는 B)의 노드들. `sim`·`fake_camera` 인자에 따라 띄울 것이 달라진다 |
| `crate_system.launch.py` | 전체: A·B 각각 `crate_robot.launch.py` + `crate_pose_provider` 하나 + `zone_manager` 하나 |

### `config/`

| 파일 | 내용 |
|---|---|
| `crate_type.yaml` | 상자 종류와 안쪽 치수 (화성산업 멀티박스 525 × 330 × 80) |
| `gripper_rg2.yaml` | 커터 개조 RG2의 파지·놓기 각도, 상자 안에 들어가는 부분의 폭 |
| `zone_grid.yaml` | 구역 격자 파라미터 (간격 0.09 m, 여유, 위치 오차, 벽 제외 폭) |
| `zones_hs_multibox_525x330.yaml` | 자동 생성된 구역 격자 (`scripts/generate_zone_grid.py`가 만듦. 직접 고치지 않는다) |
| `crate_cam.yaml` | 손목 카메라 D455의 내부 파라미터 공칭값과 장착값 |
| `crate_segmenter.yaml` | 딸기 마스크 방식과 그 파라미터 |
| `crate_measurement.yaml` | 측정 흐름 파라미터 (대기 시간, 프레임 묶음 크기, 안정 기준) |
| `zone_selector.yaml` | 구역 선택 기준 (가득 참 높이 0.065 m, 채움 비율 기준 높이 등) |
| `crate_pose.yaml` | 팔 기준 상자 위치: 위치 출처, 고정 변환, 유효 조건 |
| `zone_manager.yaml` | 구역 예약 장부: 서비스 이름, 예약 유지 시간, 상태 발행 주기 |
| `fastdds_large_images.xml` | 큰 영상을 프로세스 사이에 넘기기 위한 Fast DDS 프로필 |

### `scripts/`

| 파일 | 하는 일 |
|---|---|
| `generate_zone_grid.py` | 상자 실측 치수 → 구역 YAML과 확인용 그림 생성 |
| `fake_crate_camera.py` | 가짜 상자 카메라 노드. 합성 장면을 실제 토픽 이름으로 발행해 Isaac 없이 측정 노드를 시험 |

### `isaac/` — Isaac Sim에서 도는 부분

| 파일 | 하는 일 |
|---|---|
| `crate_scene_layout.py` | 장면의 치수·자세 계산 (numpy만, Isaac 없이 시험 가능) |
| `crate_scene.py` | 상자 측정 장면: MiR250 A·B + 상판 + 상자 + 마스트 + 상자 카메라 + 딸기. `--check`로 완료 기준 자동 확인 |
| `crate_ros_bridge.py` | 장면 → ROS 2 발행 (영상, `camera_info`, 정답 위치, 정지·잠금 상태, `/clock`) |
| `crate_test_control.py` | 실행 중 딸기 놓기 제어 (`/sim/crate_test/cmd`로 놓기·쌓기·치우기·조회) |
| `fill_sim.py` | Isaac 물리로 딸기를 하나씩 떨어뜨려 상자를 채우는 시험. `zone_selector`가 고른 구역에 놓고 가득 참까지 기록 |
| `run_crate_scene.sh` | `crate_scene.py`를 ROS 2 발행 환경(Isaac 내장 Jazzy, Fast DDS 프로필)으로 띄우는 래퍼 |
| `.gitignore` | `isaac/out/`(생성된 MiR USD, 확인 영상·요약)을 git에서 제외 |

### `test/`

단위 테스트 `test_<기능>.py`는 위 "기능별 단독 테스트" 표의 기능과 하나씩 짝을 이룬다 (`test_euler.py`는 `core/euler.py`). 그 밖의 파일:

| 파일 | 하는 일 |
|---|---|
| `synthetic_scene.py` | 테스트용 합성 깊이·컬러 영상 (상자·딸기를 광선과 교차시켜 만든다) |
| `ros_smoke_crate_height_mapper.py` | 가짜 카메라 + 측정 노드 + 서비스 호출을 한 프로세스에서 시험 (Isaac 없이) |
| `ros_smoke_depth_noise_injector.py` | 노이즈 주입 노드만 시험: 입력·출력을 같은 시각끼리 비교 |
| `ros_smoke_crate_pose_provider.py` | 가짜 정답 위치로 상자 위치 노드 시험 |
| `ros_smoke_zone_manager.py` | 가짜 카메라 + 측정 노드 + 구역 장부 노드 시험 |
| `ros_smoke_crate_launch.py` | launch 파일 시험 (`fake_camera:=true`) |

`ros_smoke_*.py`는 ROS가 필요해서 pytest가 모으지 않도록 이름이 `test_`로 시작하지 않는다.

### 그 밖

| 파일 | 내용 |
|---|---|
| `package.xml`, `setup.py`, `setup.cfg`, `resource/strawberry_crate` | ROS 2 파이썬 패키지 정의. 실행 이름 4개는 `setup.py`에 있다 |
| `docs_img/zone_grid_robot_a.png` | 구역 격자 그림 |
