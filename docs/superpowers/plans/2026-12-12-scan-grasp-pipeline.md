# scan_grasp 파이프라인 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 태원의 이동 완료 토픽 하나로 RGB-D 한 장 촬영 → 딸기 탐지 → 파지점 x, y, z (`m0609_base`, m) 계산 → 받는 쪽 서비스 전송이 이어지는 노드 3개를 `ros_ws/src/Hoteasik/scan_grasp/` 에 만든다.

**Architecture:** 파지점 노드(`grasp_point_server.py`)가 순서를 맡아 촬영 서비스 → 탐지 서비스를 차례로 부르고, ROS 와 무관한 계산은 `pipeline.py` 순수 함수로 모아 pytest 로 검증한다. 노드 3개는 python3 스크립트이며 서비스 정의 3개는 `strawberry_msgs` 에 추가한다.

**Tech Stack:** ROS 2 Jazzy (rclpy, message_filters, tf2_ros, tf2_geometry_msgs), Ultralytics YOLO 포즈 모델 (`models/best.pt`), numpy, OpenCV, pytest. 실행은 `~/strawberry_ml/.venv/bin/python`.

**Spec:** `docs/superpowers/specs/2026-12-12-scan-grasp-pipeline-design.md`

## Global Constraints

- **커밋·푸시 금지 (cobot3 규칙):** 어떤 단계에서도 `git commit`, `git push`, PR 을 하지 않는다. 변경은 작업 트리에 둔다.
- 새 코드는 모두 `ros_ws/src/Hoteasik/scan_grasp/` 에. 예외는 `strawberry_msgs/srv` 의 새 서비스 3개와 그 `CMakeLists.txt`·`package.xml`.
- `perception/` 폴더의 기존 파일은 고치거나 지우지 않는다.
- `scan_grasp/grasp.py` 는 `perception/grasp.py` 를 그대로 복사한다 (내용 변경 없음).
- 파이프라인 시작은 **이동 완료 토픽으로만**. 서비스 요청으로 촬영을 시작하지 않는다.
- 출력 좌표: `geometry_msgs/PointStamped`, `frame_id=m0609_base`, 단위 m, 자세 없음. 좌표 변환은 tf2 (쿼터니언) `do_transform_point`.
- 파지점 정의: `grasp.py` 의 꼭지·줄기 점 가운데 (`GRASP_RATIO = 0.5`).
- 숙도: `ripeness_of(d) = conf if cls == 0 else 1 - conf`, 파라미터 `min_ripeness` 기본 0.8, 실행 중 `ros2 param set` 으로 변경 가능.
- 응답 `message` 값: `OK`, `NO_TARGET`, `CAPTURE_FAILED: <사유>`, `DETECT_FAILED: <사유>`, `TF_FAILED: <사유>`.
- 모든 토픽·서비스 이름은 파라미터. 기본값:
  - 촬영: `rgb`, `depth`, `camera_info`, 서비스 `perception/capture`
  - 탐지: 서비스 `perception/detect`, `detect_debug_image`, `detect_service_image`
  - 파지점: 트리거 `arm/scan_pose_reached` (`std_msgs/Bool`), 조회 `vision/get_grasp_point`, 전송 `vision/grasp_points`, `grasp_service_image`
- 기본 파라미터 값: `sync_slop_s` 0.05, `capture_timeout_s` 1.0, `conf_threshold` 0.25, `imgsz` 640, `stream_hz` 0.0 (끔), `push_enabled` false, `push_timeout_s` 1.0, `tf_timeout_s` 0.2, `base_frame` `m0609_base`, `model_path` `Hoteasik/models/best.pt`.
- 깊이 인코딩 배율 `DEPTH_SCALE = {'32FC1': 1.0, '16UC1': 0.001}`, 컬러 `rgb8`/`bgr8` 만 지원.
- 명령 실행 방식: 짧은 확인(pytest, colcon build, `ros2 interface show`)은 실행해도 된다. Isaac Sim 이 필요한 노드 확인은 사용자가 실행하고 결과를 알려 준다.

## Review Focus

1. **팔 이동 전 프레임** — 촬영 요청 시각보다 이전 stamp 의 프레임은 버려야 한다 → Task 3 `test_frame_is_after_*`.
2. **키포인트 누락** — 꼭지나 줄기 점이 NaN 인 딸기는 파지점 없이 건너뛰고 다른 딸기는 계속 처리해야 한다 → Task 2 `test_unpack_missing_keypoint_gives_none`.
3. **탐지 0건 / 전부 덜 익음** — `success=false`, `NO_TARGET`, 빈 배열 → Task 3 `test_select_targets_empty_*`.
4. **배열 길이 불일치 응답** — 탐지 응답 배열 길이가 서로 맞지 않으면 예외로 잡혀 `DETECT_FAILED` → Task 2 `test_unpack_length_mismatch_raises`.
5. **받는 쪽 서비스 없음** — 전송이 실패해도 결과는 저장되어 조회 서비스로 볼 수 있어야 한다 → Task 6 Step 4 수동 확인.

---

### Task 1: 서비스 정의 3개 (`strawberry_msgs`)

**Files:**
- Create: `ros_ws/src/Hoteasik/strawberry_msgs/srv/CaptureRgbd.srv`
- Create: `ros_ws/src/Hoteasik/strawberry_msgs/srv/DetectStrawberries.srv`
- Create: `ros_ws/src/Hoteasik/strawberry_msgs/srv/ReportGraspPoints.srv`
- Modify: `ros_ws/src/Hoteasik/strawberry_msgs/CMakeLists.txt` (`find_package(sensor_msgs REQUIRED)`, 세 파일 추가, `DEPENDENCIES geometry_msgs sensor_msgs`)
- Modify: `ros_ws/src/Hoteasik/strawberry_msgs/package.xml` (`<depend>sensor_msgs</depend>`, description 의 "GetGraspPoint.srv 만 있다" 문구를 4개 서비스로 고침)

**Interfaces:**
- Produces: `strawberry_msgs.srv.CaptureRgbd`, `DetectStrawberries`, `ReportGraspPoints` — 필드는 spec 4.4 그대로:
  - `CaptureRgbd`: 요청 없음 / `bool success, string message, sensor_msgs/Image rgb, sensor_msgs/Image depth, sensor_msgs/CameraInfo camera_info`
  - `DetectStrawberries`: `sensor_msgs/Image rgb` / `bool success, string message, int32[] class_ids, float32[] confidences, float32[] boxes_xyxy, float32[] keypoints_xy`
  - `ReportGraspPoints`: `geometry_msgs/PointStamped[] grasp_points, float32[] ripeness_scores, string[] berry_ids, float32[] confidences` / `bool accepted, string message`
  - 각 파일 맨 위에 한 줄 주석 (누가 서버인지), 필드 주석은 spec 4.4 의 주석 그대로.

- [ ] **Step 1: 세 `.srv` 파일 작성, `CMakeLists.txt`·`package.xml` 수정**

- [ ] **Step 2: 빌드**

Run: `cd ros_ws && source /opt/ros/jazzy/setup.bash && colcon build --packages-select strawberry_msgs 2>&1 | tail -5`
Expected: `Finished <<< strawberry_msgs`, 에러 없음

- [ ] **Step 3: 생성 확인**

Run: `source ros_ws/install/setup.bash && ros2 interface show strawberry_msgs/srv/DetectStrawberries && ros2 interface show strawberry_msgs/srv/CaptureRgbd && ros2 interface show strawberry_msgs/srv/ReportGraspPoints`
Expected: 세 정의가 spec 필드대로 출력됨

- [ ] **Step 4: (커밋 안 함 — Global Constraints)**

---

### Task 2: 폴더 골격 + 공용 함수 + 탐지 결과 직렬화

**Files:**
- Create: `ros_ws/src/Hoteasik/scan_grasp/grasp.py` (`cp perception/grasp.py`, 첫 docstring 줄만 "perception/grasp.py 의 복사본" 으로 출처 표기 추가 허용)
- Create: `ros_ws/src/Hoteasik/scan_grasp/ros_image.py`
- Create: `ros_ws/src/Hoteasik/scan_grasp/pipeline.py`
- Create: `ros_ws/src/Hoteasik/scan_grasp/tests/conftest.py` (`isaac/strawberry_asset/tests/conftest.py` 와 같은 방식으로 `scan_grasp/` 를 `sys.path` 앞에)
- Test: `ros_ws/src/Hoteasik/scan_grasp/tests/test_pipeline.py`

**Interfaces:**
- Produces (`ros_image.py`, `perception/grasp_point_detector.py` 에서 그대로 옮김):
  - `DEPTH_SCALE: dict`, `RGB_TO_BGR: dict`, `RIPE_CLASS = 0`
  - `image_to_numpy(msg: Image) -> np.ndarray`, `numpy_to_image(img: np.ndarray, header) -> Image`
  - `ripeness_of(d: dict) -> float`, `project(xyz_cam, k: np.ndarray) -> tuple[int, int]`
- Produces (`pipeline.py`, ROS import 없음):
  - `pack_detections(result) -> dict` — Ultralytics Results 한 장 → `{'class_ids': list[int], 'confidences': list[float], 'boxes_xyxy': list[float] (4N), 'keypoints_xy': list[float] (6N)}`. 키포인트 순서 0 줄기 점, 1 꼭지, 2 끝점, 각 (x, y). `result.keypoints is None` 이면 해당 값 전부 `nan`. 탐지 0건이면 네 목록 모두 빈 목록.
  - `unpack_detections(class_ids, confidences, boxes_xyxy, keypoints_xy) -> list[dict]` — 각 dict `{'cls': int, 'conf': float, 'box': list[float] (4), 'kpts': np.ndarray (3, 2) | None}`. 줄기 점이나 꼭지에 `nan` 이 있으면 `kpts=None`. 길이가 `N, N, 4N, 6N` 이 아니면 `ValueError`.

- [ ] **Step 1: 실패하는 테스트 작성** (`tests/test_pipeline.py`)

가짜 Results 는 `types.SimpleNamespace` 로 만든다: `boxes.xyxy/cls/conf` 와 `keypoints.data` 에 `.cpu().numpy()` 가 되는 작은 래퍼.

```python
def test_pack_unpack_roundtrip():
    # 딸기 2개: cls [0, 1], conf [0.9, 0.4], 키포인트 (x, y, 신뢰도) 3개씩
    packed = pack_detections(fake_result)
    assert packed['class_ids'] == [0, 1]
    assert len(packed['boxes_xyxy']) == 8 and len(packed['keypoints_xy']) == 12
    berries = unpack_detections(**packed)
    assert berries[0]['cls'] == 0 and berries[0]['conf'] == pytest.approx(0.9)
    np.testing.assert_allclose(berries[1]['kpts'], fake_kpts[1][:, :2])

def test_pack_empty_result():
    assert pack_detections(empty_result) == {'class_ids': [], 'confidences': [],
                                              'boxes_xyxy': [], 'keypoints_xy': []}

def test_unpack_missing_keypoint_gives_none():
    # 두 번째 딸기의 꼭지(인덱스 1) x 를 nan 으로
    berries = unpack_detections([0, 0], [0.9, 0.8], [0.0] * 8, kp_with_nan)
    assert berries[0]['kpts'] is not None and berries[1]['kpts'] is None

def test_unpack_length_mismatch_raises():
    with pytest.raises(ValueError):
        unpack_detections([0], [0.9], [0.0] * 4, [0.0] * 5)

def test_ripeness_of():
    assert ripeness_of({'cls': 0, 'conf': 0.9}) == pytest.approx(0.9)
    assert ripeness_of({'cls': 1, 'conf': 0.9}) == pytest.approx(0.1)
```

`ripeness_of` 테스트는 `ros_image` 를 import 하므로 테스트 실행 환경에 `sensor_msgs` 가 있어야 한다 (ROS source 후 실행).

- [ ] **Step 2: 실패 확인**

Run: `cd ros_ws/src/Hoteasik/scan_grasp && source /opt/ros/jazzy/setup.bash && ~/strawberry_ml/.venv/bin/python -m pytest tests -v`
Expected: FAIL (`ModuleNotFoundError: pipeline`)

- [ ] **Step 3: `grasp.py` 복사, `ros_image.py` 옮겨 적기, `pipeline.py` 의 `pack_detections`·`unpack_detections` 구현**

- [ ] **Step 4: 통과 확인** — Step 2 명령, Expected: 5 passed

---

### Task 3: 파지점 선택·촬영 시각 판정 (`pipeline.py`)

**Files:**
- Modify: `ros_ws/src/Hoteasik/scan_grasp/pipeline.py`
- Test: `ros_ws/src/Hoteasik/scan_grasp/tests/test_pipeline.py`

**Interfaces:**
- Consumes: `unpack_detections` 의 dict, `grasp.grasp2d`, `grasp.grasp3d`, `ros_image.ripeness_of`
- Produces:
  - 상수 `MSG_OK = 'OK'`, `MSG_NO_TARGET = 'NO_TARGET'`, `MSG_CAPTURE_FAILED = 'CAPTURE_FAILED'`, `MSG_DETECT_FAILED = 'DETECT_FAILED'`, `MSG_TF_FAILED = 'TF_FAILED'`, `SINGLE_FRAME_SIGMA_MM = 0.0`
  - `frame_is_after(stamp_sec: int, stamp_nanosec: int, request_ns: int) -> bool` — `stamp_sec * 10**9 + stamp_nanosec >= request_ns`
  - `add_grasps(berries: list[dict], depth: np.ndarray, k: np.ndarray, depth_scale: float) -> None` — 각 dict 에 `'grasp_uv'` (`grasp2d(kpts[0], kpts[1])` 또는 None) 와 `'grasp'` (`grasp3d(kpts[0], kpts[1], depth, k, depth_scale)` 또는 None) 를 넣는다. `kpts is None` 이면 둘 다 None.
  - `select_targets(berries: list[dict], min_ripeness: float) -> list[dict]` — `'base_xyz'` (tuple 3 또는 None) 가 None 이 아니고 `ripeness_of(d) >= min_ripeness` 인 것만, `conf` 내림차순. 각 dict 에 `'ripeness'` 추가.
  - `make_berry_id(stamp_sec: int, stamp_nanosec: int, index: int) -> str` — `f'{stamp_sec}_{stamp_nanosec}_{index}'` (지금 노드 형식)

- [ ] **Step 1: 실패하는 테스트 작성**

```python
def test_frame_is_after_same_or_later():
    assert frame_is_after(10, 0, 10 * 10**9)
    assert frame_is_after(10, 1, 10 * 10**9)

def test_frame_is_after_earlier_is_false():
    assert not frame_is_after(9, 999_999_999, 10 * 10**9)

def test_add_grasps_flat_depth():
    # 깊이 전부 0.5 m, K fx=fy=100 cx=cy=50, 줄기 점 (50, 40), 꼭지 (50, 60)
    berries = [{'cls': 0, 'conf': 0.9, 'box': [0] * 4, 'kpts': np.array([[50, 40], [50, 60], [50, 80]], float)},
               {'cls': 0, 'conf': 0.8, 'box': [0] * 4, 'kpts': None}]
    add_grasps(berries, np.full((100, 100), 0.5, np.float32), K, 1.0)
    np.testing.assert_allclose(berries[0]['grasp']['xyz'], [0.0, 0.0, 0.5], atol=1e-6)
    assert berries[1]['grasp'] is None and berries[1]['grasp_uv'] is None

def test_select_targets_filters_and_sorts():
    berries = [{'cls': 0, 'conf': 0.85, 'base_xyz': (1, 2, 3)},
               {'cls': 0, 'conf': 0.95, 'base_xyz': (4, 5, 6)},
               {'cls': 0, 'conf': 0.70, 'base_xyz': (7, 8, 9)},   # 숙도 0.70 < 0.8
               {'cls': 0, 'conf': 0.99, 'base_xyz': None}]        # 파지점 없음
    out = select_targets(berries, 0.8)
    assert [d['conf'] for d in out] == [0.95, 0.85]
    assert out[0]['ripeness'] == pytest.approx(0.95)

def test_select_targets_empty_when_all_unripe():
    assert select_targets([{'cls': 1, 'conf': 0.9, 'base_xyz': (0, 0, 0)}], 0.8) == []

def test_make_berry_id():
    assert make_berry_id(12, 34, 0) == '12_34_0'
```

- [ ] **Step 2: 실패 확인** — Task 2 Step 2 명령, Expected: 새 테스트 FAIL (`ImportError`)

- [ ] **Step 3: 구현**

- [ ] **Step 4: 통과 확인** — Expected: 11 passed

---

### Task 4: 촬영 노드 `capture_synced.py`

**Files:**
- Create: `ros_ws/src/Hoteasik/scan_grasp/capture_synced.py`

**Interfaces:**
- Consumes: `pipeline.frame_is_after`, `pipeline.MSG_CAPTURE_FAILED`, `ros_image.DEPTH_SCALE`, `ros_image.RGB_TO_BGR`
- Produces: 노드 `capture_synced`, 서비스 `perception/capture` (`CaptureRgbd`)

동작 (spec 4.1):
- 파라미터 `rgb_topic`, `depth_topic`, `camera_info_topic`, `service_name`, `sync_slop_s`, `capture_timeout_s`.
- `ApproximateTimeSynchronizer` 콜백은 최신 (rgb, depth) 만 저장, `camera_info` 콜백은 최신 메시지 저장.
- 서비스 콜백: `request_ns = self.get_clock().now().nanoseconds` 기록 → `capture_timeout_s` 동안 10 ms 간격으로 최신 프레임이 `frame_is_after(rgb.header.stamp…, request_ns)` 인지 확인. 되면 rgb·depth·camera_info 를 담아 `success=true, message='OK'`.
- 실패 사유: camera_info 없음 → `CAPTURE_FAILED: no camera_info`, 시간 초과 → `CAPTURE_FAILED: timeout`, 인코딩 미지원 → `CAPTURE_FAILED: encoding <rgb>/<depth>`.
- 서비스는 `MutuallyExclusiveCallbackGroup`, 구독은 별도 `ReentrantCallbackGroup`, `main()` 은 `MultiThreadedExecutor` — 서비스가 기다리는 동안 영상 콜백이 돌아야 함.
- 기다리는 동안 `time.sleep` 사용 (sim time 이어도 실제 시간 기준 타임아웃).
- 실행 줄 docstring: `~/strawberry_ml/.venv/bin/python capture_synced.py --ros-args -p use_sim_time:=true`

- [ ] **Step 1: 구현**

- [ ] **Step 2: 문법·import 확인**

Run: `cd ros_ws/src/Hoteasik/scan_grasp && source ../../../install/setup.bash && ~/strawberry_ml/.venv/bin/python -c "import capture_synced"`
Expected: 출력 없이 종료

- [ ] **Step 3: 실제 확인 (사용자 실행, Isaac Sim 씬 재생 중)**

```
~/strawberry_ml/.venv/bin/python capture_synced.py --ros-args -p use_sim_time:=true
ros2 service call /perception/capture strawberry_msgs/srv/CaptureRgbd | head -c 400
```
Expected: `success=True, message='OK'`, rgb encoding `rgb8` 640×640, depth `32FC1`. Isaac Sim 을 멈춘 상태로 부르면 1 s 뒤 `CAPTURE_FAILED: timeout`.

---

### Task 5: 탐지 노드 `detect_objects.py`

**Files:**
- Create: `ros_ws/src/Hoteasik/scan_grasp/detect_objects.py`

**Interfaces:**
- Consumes: `pipeline.pack_detections`, `pipeline.MSG_DETECT_FAILED`, `ros_image.image_to_numpy`, `ros_image.numpy_to_image`, `ros_image.RGB_TO_BGR`
- Produces: 노드 `detect_objects`, 서비스 `perception/detect` (`DetectStrawberries`), 토픽 `detect_debug_image`, `detect_service_image` (bgr8)

동작 (spec 4.2):
- 파라미터 `model_path`, `conf_threshold`, `imgsz`, `service_name`, `rgb_topic`, `stream_hz`, `debug_image_topic`, `service_image_topic`.
- 서비스: `image_to_numpy(request.rgb)` → `model.predict(img, conf, imgsz, verbose=False)[0]` → `pack_detections` 결과를 응답 필드에 채움, `success=true, message='OK'` (탐지 0건도 success=true, 빈 배열 — NO_TARGET 판단은 파지점 노드 몫). `result.plot()` 을 `detect_service_image` 로 발행.
- 실패: rgb 인코딩 미지원 또는 추론 예외 → `success=false, message='DETECT_FAILED: <사유>'`.
- `stream_hz > 0` 일 때만 `rgb_topic` 구독 (최신 저장) + `1/stream_hz` 타이머로 추론해 `result.plot()` 을 `detect_debug_image` 로 발행하고 탐지 개수 로그. 깊이·TF 는 쓰지 않는다.
- 모델 호출이 서비스와 타이머에서 동시에 일어나지 않도록 둘 다 같은 `MutuallyExclusiveCallbackGroup`, 구독은 별도 그룹, `MultiThreadedExecutor`.

- [ ] **Step 1: 구현**

- [ ] **Step 2: import 확인** — Task 4 Step 2 와 같은 방식, `import detect_objects`. Expected: 출력 없이 종료

- [ ] **Step 3: 실제 확인 (사용자 실행)**

```
~/strawberry_ml/.venv/bin/python detect_objects.py --ros-args -p use_sim_time:=true -p stream_hz:=2.0
ros2 run rqt_image_view rqt_image_view /detect_debug_image
```
Expected: 2 Hz 로 박스·키포인트가 그려진 화면, 로그에 탐지 개수. `stream_hz` 를 주지 않으면 `/detect_debug_image` 가 발행되지 않음.

---

### Task 6: 파지점 노드 `grasp_point_server.py` + README

**Files:**
- Create: `ros_ws/src/Hoteasik/scan_grasp/grasp_point_server.py`
- Create: `ros_ws/src/Hoteasik/scan_grasp/README.md`

**Interfaces:**
- Consumes: 서비스 `CaptureRgbd`, `DetectStrawberries` (Task 1·4·5), `pipeline.unpack_detections`, `add_grasps`, `select_targets`, `make_berry_id`, `MSG_*`, `SINGLE_FRAME_SIGMA_MM`, `ros_image.image_to_numpy`, `numpy_to_image`, `project`, `DEPTH_SCALE`
- Produces: 노드 `grasp_point_server`, 구독 `arm/scan_pose_reached` (`std_msgs/Bool`), 서버 `vision/get_grasp_point` (`GetGraspPoint`), 클라이언트 `vision/grasp_points` (`ReportGraspPoints`), 토픽 `grasp_service_image`

동작 (spec 4.3):
- 파라미터 `trigger_topic`, `capture_service`, `detect_service`, `query_service`, `push_enabled`, `push_service`, `push_timeout_s`, `min_ripeness`, `base_frame`, `tf_timeout_s`, `capture_timeout_s` (촬영 서비스 응답 대기, 기본 2.0), `detect_timeout_s` (기본 3.0), `service_image_topic`. `min_ripeness` 는 매 실행 시 `get_parameter` 로 다시 읽어 `ros2 param set` 이 바로 반영되게 한다.
- 트리거 콜백: `msg.data` 가 false 면 무시. 실행 중(`self._busy`)이면 `'처리 중, 트리거 무시'` 로그 후 무시. 아니면 파이프라인 1회:
  1. 촬영 서비스 호출 (`call_async` + future 대기, `capture_timeout_s`). 실패·시간 초과 → 결과 `CAPTURE_FAILED: …`
  2. 탐지 서비스 호출 (rgb 전달). 실패 → `DETECT_FAILED: …`. `unpack_detections` 의 `ValueError` 도 `DETECT_FAILED: bad arrays`
  3. `add_grasps(berries, depth_np, K, DEPTH_SCALE[depth.encoding])`
  4. tf2 `lookup_transform(base_frame, rgb.header.frame_id, rgb.header.stamp, tf_timeout)` 실패 → `TF_FAILED: <frame> -> <base>`
  5. `grasp['ok']` 인 것만 `do_transform_point` 로 `base_xyz` 채움, 나머지 None
  6. `select_targets(berries, min_ripeness)` → 결과 조립: `success = len > 0`, `message = OK / NO_TARGET`, `grasp_points` (`header.frame_id = base_frame`, stamp 는 촬영 stamp), `berry_ids = make_berry_id(stamp, i)`, `ripeness_scores`, `confidences`, `sigma_mm = SINGLE_FRAME_SIGMA_MM`
  7. 결과를 `self._last` (`GetGraspPoint.Response`) 에 저장 — **실패 결과도 저장**, 처음엔 `success=false, message='NO_RESULT_YET'`
  8. 성공 시 탐지 결과 이미지 대신 rgb 위에 응답 파지점을 주황 원(`project`)으로 그려 `grasp_service_image` 발행, 로그는 지금 노드의 서비스 로그 형식
  9. `push_enabled` 이고 `success` 일 때 `ReportGraspPoints` 호출. 서비스가 `push_timeout_s` 안에 준비되지 않거나 응답이 없으면 경고 로그만. `accepted=false` 면 응답 `message` 를 경고 로그.
- 조회 서비스 콜백: 요청 필드는 쓰지 않고 `self._last` 를 복사해 돌려준다.
- 서비스 호출 대기는 콜백 안에서 하므로 트리거 구독·클라이언트는 `ReentrantCallbackGroup`, 조회 서비스는 별도 그룹, `MultiThreadedExecutor`. 파이프라인은 트리거 콜백 스레드에서 실행.
- README: 세 노드 실행 명령(`.venv` python, `use_sim_time`), 파라미터 표, spec 8장의 확인 명령, "트리거는 태원 토픽으로만", "`perception/` 은 건드리지 않음", 합의 필요 2건.

- [ ] **Step 1: 구현**

- [ ] **Step 2: import 확인** — `import grasp_point_server`. Expected: 출력 없이 종료

- [ ] **Step 3: 단위 테스트 전체 재확인** — Task 2 Step 2 명령. Expected: 11 passed

- [ ] **Step 4: 전체 흐름 확인 (사용자 실행, Isaac Sim 씬 재생 중, 세 노드 실행)**

```
ros2 topic pub --once /arm/scan_pose_reached std_msgs/msg/Bool "{data: true}"
ros2 service call /vision/get_grasp_point strawberry_msgs/srv/GetGraspPoint "{}"
ros2 run rqt_image_view rqt_image_view /grasp_service_image
```
Expected:
- 트리거 후 로그에 `OK | 파지점 N 개 …` 와 각 `m0609_base x y z`, 조회 응답에 같은 값, 이미지에 주황 원.
- `push_enabled:=true` 이고 받는 쪽 서버가 없으면 경고 로그만 나오고 조회 응답은 정상 (Review Focus 5).
- 트리거 전에 조회하면 `NO_RESULT_YET`.
- `ros2 param set /grasp_point_server min_ripeness 0.95` 후 다시 트리거하면 파지점 개수가 줄거나 같음.

---

## Self-Review 결과

- spec 커버리지: 4.1 → Task 4, 4.2 → Task 5, 4.3 → Task 6, 4.4 → Task 1, 5장(복사·공용 함수) → Task 2, 8장 확인 → 각 노드 Task 의 실제 확인 단계. 비목표(DB, 융합, 월드 좌표)는 작업 없음.
- 이름 일치: `pack_detections`/`unpack_detections`/`add_grasps`/`select_targets`/`make_berry_id`/`frame_is_after` 가 Task 2·3 정의와 Task 4~6 사용에서 같음.
