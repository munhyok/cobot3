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
| 적재 이중 확인 (설계 8.5 ③) | `core/placement_verifier.py` | `python3 test/test_placement_verifier.py` | T1·T2 합성 장면, 쌓임 예외 포함 | 완료 |
| D435 노이즈 모델 (설계 8.6) | `core/noise_model.py` | `python3 test/test_noise_model.py` | 높이맵 통합 확인 포함 (k = 3, ±5 mm) | 완료 |
| 측정 흐름 (설계 5.1, 5.2, 5.4, 6.1) | `core/crate_measurement.py` | `python3 test/test_crate_measurement.py` (약 30 s) | 설정 `config/crate_measurement.yaml`, 가짜 시계·합성 프레임 공급기 `World` | 완료 |
| 설정 읽기 | `crate_setup.py` | `python3 test/test_crate_setup.py` | `config/` 전체 → 카메라·격자·분할기·측정 파라미터 | 완료 |
| ROS 영상 변환·짝 맞추기 | `frame_io.py` | `python3 test/test_frame_io.py` | rclpy 없이 | 완료 |
| 팔 기준 상자 위치 (설계 4.4) | `core/crate_pose.py` | `python3 test/test_crate_pose.py` | 설정 `config/crate_pose.yaml` (고정 변환은 예시값 ⚠) | 완료 |
| 구역 예약 장부 (v3 slot_manager 대신, 설계 9.4) | `core/zone_book.py` | `python3 test/test_zone_book.py` | 설정 `config/zone_manager.yaml` | 완료 |
| launch 인자별 띄울 것 | `launch/crate_robot.launch.py` | `python3 test/test_launch_plan.py` | ROS launch 패키지 필요 | 완료 |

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

## 구역 격자 만들기

1. `config/crate_type.yaml`에 실측한 상자 안쪽 치수를 넣는다 (지금은 600 × 400 상자 예시값).
2. `python3 scripts/generate_zone_grid.py`를 실행하면 `config/zones_<crate_type>.yaml`이 만들어진다.
3. 이 YAML은 직접 고치지 않는다. 불러올 때 입력값으로 다시 계산해 값이 다르면 거부한다.
