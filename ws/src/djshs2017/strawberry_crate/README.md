# strawberry_crate

상자 내부 깊이 카메라 높이맵으로 딸기를 놓을 구역을 고르고 적재를 확인하는 패키지.
설계: [`docs/flowchart/crate_height_map_camera_design.md`](../../../../docs/flowchart/crate_height_map_camera_design.md)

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
| 높이맵 (설계 8.4 e~k, b_z) | `core/height_map.py` | `python3 test/test_height_map.py` | 합성 장면에 딸기 타원체·라벨 | 완료 |
| 딸기 마스크 (설계 8.5 ②) | `core/crate_segmenter.py` | `python3 test/test_crate_segmenter.py` | 설정 `config/crate_segmenter.yaml`, 합성 장면 컬러 렌더링 `render_rgb` | 완료 |
| 구역 선택 (설계 9.4) | `core/zone_selector.py` | `python3 test/test_zone_selector.py` | | 완료 |
| 적재 이중 확인 (설계 8.5 ③) | `core/placement_verifier.py` | `python3 test/test_placement_verifier.py` | T1·T2 합성 장면, 쌓임·옆자리(I3) 예외 포함 | 완료 |
| D435 노이즈 모델 (설계 8.6) | `core/noise_model.py` | `python3 test/test_noise_model.py` | 높이맵 통합 확인 포함 (k = 3, ±5 mm) | 완료 |
| 측정 흐름 (설계 5.1, 5.2, 5.4, 6.1) | `core/crate_measurement.py` | `python3 test/test_crate_measurement.py` (약 30 s) | 설정 `config/crate_measurement.yaml`, 가짜 시계·합성 프레임 공급기 `World` | 완료 |
| 설정 읽기 | `crate_setup.py` | `python3 test/test_crate_setup.py` | `config/` 전체 → 카메라·격자·분할기·측정 파라미터 | 완료 |
| ROS 영상 변환·짝 맞추기 | `frame_io.py` | `python3 test/test_frame_io.py` | rclpy 없이 | 완료 |
| 팔 기준 상자 위치 (설계 4.4) | `core/crate_pose.py` | `python3 test/test_crate_pose.py` | 설정 `config/crate_pose.yaml` (고정 변환은 예시값 ⚠) | 완료 |
| 구역 예약 장부 (v3 slot_manager 대신, 설계 9.4) | `core/zone_book.py` | `python3 test/test_zone_book.py` | 설정 `config/zone_manager.yaml` | 완료 |
| launch 인자별 띄울 것 | `launch/crate_robot.launch.py` | `python3 test/test_launch_plan.py` | ROS launch 패키지 필요 | 완료 |
| Isaac 장면 치수·자세 (설계 7.3) | `isaac/crate_scene_layout.py` | `python3 test/test_isaac_scene_layout.py` | Isaac 장면 `isaac/crate_scene.py` (아래) | 완료 |
| Isaac ROS 발행 순수 함수 (설계 4.3, I2) | `isaac/crate_ros_bridge.py` | `python3 test/test_isaac_ros_logic.py` | `python3 test/ros_smoke_isaac_topics.py` (Isaac 필요) | 완료 |
| Isaac 실행 중 딸기 놓기 제어 (I3) | `isaac/crate_test_control.py` | `python3 test/test_isaac_test_control.py` | `python3 test/ros_smoke_isaac_place.py`, `ros_smoke_isaac_measure.py` (Isaac 필요) | 완료 |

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

Isaac에서는 깊이 토픽을 `crate_cam/aligned_depth_to_color/image_raw_clean`으로 발행하게 하고 노이즈 주입 노드를 함께 띄운다:

```bash
ros2 run strawberry_crate depth_noise_injector --ros-args -r __ns:=/robot_a -p k:=3.0
ros2 param set /robot_a/depth_noise_injector k 8.0     # 실행 중 노이즈 배수 변경 (강건성 시험)
```

가짜 카메라만 따로 띄우고 직접 호출해 볼 수도 있다:

```bash
python3 scripts/fake_crate_camera.py --ros-args -r __ns:=/robot_a
ros2 service call /robot_a/measure_crate strawberry_crate_msgs/srv/MeasureCrate "{reason: 0}"
ros2 topic pub --once /robot_a/fake_scene std_msgs/msg/String "{data: '2,12,7'}"
```

## 팔 기준 상자 위치 노드 (`crate_pose_provider`)

수확 로봇 쪽에 하나만 띄운다. Isaac 정답 위치 `/sim/ground_truth/{harvest,robot_a,robot_b}/pose`와 `/<r>/motion_locked`를 받아 `/<r>/crate_pose_in_arm`, `/<r>/crate_pose_status`를 낸다.

```bash
ros2 run strawberry_crate crate_pose_provider                                   # source: ground_truth
ros2 run strawberry_crate crate_pose_provider --ros-args -p source:=ground_truth_noisy   # 강건성 시험
python3 test/ros_smoke_crate_pose_provider.py                                   # Isaac 없이 시험
```

⚠ `config/crate_pose.yaml`의 고정 변환(수확 로봇 → 팔, MiR → 상자)은 예시값이다. URDF에서 확인해 넣는다.

⚠ `mir_stopped`·`crate_locked`(Bool), `mir_moved`·`crate_exchanged`·`crate_external_placement`(Empty)와 `motion_locked`(Bool)는 `RobotStatus`·`ConveyorStatus`·`SetMotionLock` 정의 전 임시 토픽이다.

## 구역 예약 장부 노드 (`zone_manager`)

v3 `slot_manager`의 높이맵판 임시 구현이다. A·B를 노드 하나가 관리한다. 서비스 `/farm/reserve_slot`(`ReserveSlot.srv`, v3 형식), 상태 `/<r>/crate_status`.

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
~/isaacsim/python.sh isaac/crate_scene.py --prefill floor100 --settle-sec 5 --view-robot robot_a      # 미리 채운 상자 샘플
~/isaacsim/python.sh isaac/crate_scene.py --check --headless --cam-yaml /tmp/cam_0p7.yaml          # 다른 마스트 높이
```

**미리 채운 상자 샘플 (`--prefill`, Isaac 실행은 아직 확인 전 ⚠):** 시작할 때 `--berry-robot` 상자에 딸기를 채워 둔다. `--seed`가 같으면 같은 배치. `--ros`에서는 `--berry-pool` 딸기를 여기에 더해 만들므로 그 위에 `place` 명령으로 더 놓을 수 있다.

| 이름 | 내용 | 딸기 수 (seed 0) |
|---|---|---|
| `floor70` | 바닥의 약 70 %가 가려짐 | 95 |
| `floor100` | 바닥이 다 가려진 한 층 | 145 |
| `layer1_half2` | 한 층 + 2층 절반 | 221 |
| `slope` | −X 쪽은 2층, +X 쪽은 바닥이 보임 | 160 |

위치는 `crate_scene_layout.prefill_points`가 정한다 (36 mm 육각 격자 + 반경 5 mm 흔들기, 겹치지 않게 높이 단계를 나눠 떨어뜨림). 결과는 로그의 구역별 개수·최고점과 `<robot>_berries_gt.json`으로 확인한다. 딸기가 튀어 나가거나 바닥이 덜 가려지면 `pitch`·`margin`을 조정한다.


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
# 시험: Isaac을 하위 프로세스로 띄워 토픽 확인 (n/m 통과)
python3 test/ros_smoke_isaac_topics.py                      # --profile bashrc 로 .bashrc 프로필 비교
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
- 시험 결과: `ros_smoke_isaac_topics.py` 14/14 (A안), 9/14 (`--profile bashrc`).

### 단독 시험 (I3: 노드를 Isaac 영상에 붙이기)

```bash
# 놓기 제어만 (Isaac만 띄움): 놓기·쌓기·치우기·조회, n/m 통과
python3 test/ros_smoke_isaac_place.py
# 노드까지: Isaac(--berry-pool 40) + crate_system.launch.py, 결과 JSON은 isaac/out/i3/
python3 test/ros_smoke_isaac_measure.py                               # 전부 (채우기가 길어져 8분보다 더 걸림)
python3 test/ros_smoke_isaac_measure.py --phase pose,t0 --masks gt_semantic --ks 3
```

- 단계: `pose`(팔 기준 상자 위치 = Isaac 정답), `t0`(빈 상자, k = 0·3·5, 노이즈 주입 확인), `t1`(배치 4가지 × 3번, 명확 구역 ±5 mm), `hsv`(HSV IoU 보고), `t2`(놓기 → POST_PLACE 판정), `fill`(RESERVE → 놓기 → COMMIT을 `CRATE_FULL`까지).
- 실행 중 딸기 제어는 `/sim/crate_test/cmd`에 JSON: `{"seq":1,"op":"place","robot":"robot_a","zone":7}`, `"on_top":true`(쌓기), `"offset":[dx,dy]`, `{"op":"clear"}`, `{"op":"query","robot":"robot_a"}`. 딸기가 멈추면 `/sim/crate_test/result`에 정답(구역별 높이·딸기 위치)이 온다. Isaac을 `--ros --berry-pool N`으로 띄워야 한다.
- 결과 (2026-12-11): `ros_smoke_isaac_place.py` 12/12, `ros_smoke_isaac_measure.py` 33/33. `gt_semantic` 노이즈 k ≤ 5에서 명확 딸기 구역 최대 오차 4.17 mm.
- 같은 구역 둘째 딸기는 옆자리 예외로 `OCCUPIED` (새 딸기 자리 높이 증가로 확인, 이전에는 `QUARANTINED`). **구역당 개수 상한은 폐지 (사용자 결정 2026-12-11, `max_berries_per_zone: 0`)** — 가득 참은 높이 34 mm 기준만 쓴다 (딸기가 서로를 잘 가리지 않아 쌓아도 된다고 판단, Isaac 채우기 다시 확인 필요 ⚠, 시험 기본값 `--fill-max 300 --pool 300`). 아래는 상한 2였을 때 기록: 가득 참은 높이 34 mm 기준에 더해 구역당 개수 상한 (`config/zone_manager.yaml`의 `max_berries_per_zone: 2`, 15구역 × 2 = 약 30개)으로 판단 — Isaac 채우기 32개에서 `CRATE_FULL`, 틀린 판정 0. COMMIT할 때 `ROLLED`면 `requested_slot_index`에 실제 구역(`detected_zone_index`)을 넣는다 (−1 = 예약 구역). HSV는 Isaac 실행마다 딸기 색이 달라 결과가 바뀜 — 코드 요약 8.7 ⑰·⑱. semantic 딸기 id는 Isaac 실행마다 바뀔 수 있음(3 또는 2) — 노드를 손으로 띄울 때는 `semantic_labels`로 확인 (8.7 ⑮).
- `crate_pose.yaml`의 `base_to_crate_seat`는 Isaac 장면 값 (−0.004485, 0, 0.51) m (이전 예시값 0.55, 2026-12-11 변경). 상판 높이는 미정이라 실기에서 다시 잰다.

## 구역 격자 만들기

1. `config/crate_type.yaml`에 실측한 상자 안쪽 치수를 넣는다 (지금은 600 × 400 상자 예시값).
2. `python3 scripts/generate_zone_grid.py`를 실행하면 `config/zones_<crate_type>.yaml`이 만들어진다.
3. 이 YAML은 직접 고치지 않는다. 불러올 때 입력값으로 다시 계산해 값이 다르면 거부한다.
