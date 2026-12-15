# scan_grasp — 탐색 자세 촬영 → 딸기 탐지 → 파지점 x, y, z

설계: `docs/superpowers/specs/2026-12-12-scan-grasp-pipeline-design.md`

태원 파트가 M0609 를 탐색 자세로 옮기고 이동 완료 토픽을 보내면, 사진 한 장을 찍어 딸기를 탐지하고
파지점 x, y, z (`m0609_base`, m, 자세 없음)를 계산해 받는 쪽 서비스로 보낸다.

```
[태원] arm/scan_pose_reached (Bool true)
   ▼
grasp_point_server.py ─(서비스)→ capture_synced.py   perception/capture  (CaptureRgbd)
                      ─(서비스)→ detect_objects.py   perception/detect   (DetectStrawberries)
                      ─ grasp.py 파지점 → tf2 m0609_base → 숙도 필터·정렬
                      ─ 결과 저장 (조회: vision/get_grasp_point, GetGraspPoint)
                      └(서비스)→ 받는 쪽 vision/grasp_points (ReportGraspPoints, push_enabled 일 때)
```

- 파이프라인은 **이동 완료 토픽으로만** 시작한다. 조회 서비스는 마지막 결과만 돌려준다 (요청 필드 안 씀, 결과가 없으면 `NO_RESULT_YET`).
- 파지점 = 꼭지와 줄기 점의 가운데 (`grasp.py`, `perception/grasp.py` 복사본 — 두 파일을 함께 고친다).
- `perception/` 폴더의 기존 파일은 건드리지 않았다.

## 가상환경 (처음 한 번)

`scan_grasp/.venv` 에 노드 실행에 필요한 것만 설치한다 (버전은 `ml/requirements.txt` 와 같음, cu128).
`.venv` 는 `.gitignore` 에 들어 있다. ultralytics 패치는 적용하지 않는다 — `best.pt` 는 기본 YOLOv8s 포즈 모델이라
LSNet·HWD 모듈이 필요 없고, 패치를 적용하면 `PYTHONPATH` 에 `ml/models` 가 없을 때 `import ultralytics` 가 실패한다.

```bash
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/scan_grasp   # 절대 경로: cd 가 실패하면 엉뚱한 폴더에 .venv 가 생긴다
mkdir -p logs
python3 -m venv .venv
.venv/bin/pip install --extra-index-url https://download.pytorch.org/whl/cu128 \
  torch==2.11.0+cu128 torchvision==0.26.0+cu128 ultralytics==8.4.233 \
  opencv-python==5.1.0.95 numpy==2.5.4 pytest \
  PyYAML==6.0.4 lark==1.1.9 2>&1 | tee logs/venv_install.log
```

- `PyYAML`: ROS `rclpy`·`launch` 가 쓴다 (없으면 노드 import 실패)
- `lark`: pytest 가 자동으로 불러오는 ROS 플러그인 `launch_testing` 이 쓴다 (없으면 pytest 실패). 시스템 ROS 와 같은 1.1.9

확인 (`cuda True | task pose | names {0: 'ripe', 1: 'unripe'}`, `node imports OK` 가 나오면 정상):

```bash
source /opt/ros/jazzy/setup.bash
source ~/Desktop/cobot3/ros_ws/install/setup.bash
.venv/bin/python - <<'PY' 2>&1 | tee logs/venv_check.log
import torch, cv2, rclpy
from ultralytics import YOLO
m = YOLO('../models/best.pt')
print('cuda', torch.cuda.is_available(), '| task', m.task, '| names', m.names)
import capture_synced, detect_objects, grasp_point_server
print('node imports OK')
PY
```

## 준비 (새 터미널마다)

ROS 기본 설정을 **먼저** 불러온다. `ros_ws/install/setup.bash` 만으로는 `strawberry_msgs` 경로만 잡히고
`rclpy`·`sensor_msgs` 는 잡히지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/Desktop/cobot3/ros_ws && colcon build --packages-select strawberry_msgs   # 서비스 정의 4개 + 자기 폴더 위치 유의!! (처음·srv 수정 시)
source install/setup.bash
cd src/Hoteasik/scan_grasp
```

## 실행

Isaac Sim 은 launch 에 넣지 않았다 — **따로 띄운다**. Isaac (Python 3.11) 과 시스템 ROS (Python 3.12) 가
충돌하므로 `/opt/ros/jazzy` 를 source 하지 않은 **새 터미널**에서 실행한다.

시뮬레이션 씬은 두 가지다 (둘 다 `ros_ws/src/Hoteasik/isaac`).

| 씬 | 실행기 | 카메라 앞 | 트리거 |
|---|---|---|---|
| 사진 판 | `run_view_world.sh` | 판에 test 사진 (5 s 마다·Enter 로 바뀜) | 직접 보낸다 (`ros2 topic pub`) |
| 모종 3개 | `run_plants_world.sh [--seed N]` | `world/variants` 에서 무작위 3개를 0.5 m 간격으로 세운 모종 | Isaac 이 자동으로 보낸다 |

**모종 3개 씬 흐름**: 로봇 베이스가 1번 모종 앞으로 순간이동 → 30 프레임 뒤 Isaac 이 `arm/scan_pose_reached` (Bool true) 발행
→ scan_grasp 가 촬영·탐지·파지점 계산 → **터미널 1 에서 Enter** → 다음 모종 앞으로 순간이동 → 다시 트리거 (3번 다음은 1번).
Enter 는 Isaac 창이 아니라 Isaac 을 띄운 터미널에서 누른다. 시작할 때 고른 모종과 seed 를 출력한다 (`--seed N` 으로 같은 배치).

```bash
# 터미널 1: Isaac Sim 씬 (source 하지 않은 새 터미널). 출력을 로그로 남긴다
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/isaac && ./run_plants_world.sh 2>&1 | tee ~/Desktop/cobot3/logs/plants_world.log
# 사진 판 씬: ./run_view_world.sh
```

```bash
# 터미널 2: 가짜 TF (m0609_base -> sim_camera). 터미널 1 출력의 "TF | 다른 터미널에서 실행:" 아래 줄을 한 줄로 붙여넣고 켜 둔다
source /opt/ros/jazzy/setup.bash
ros2 run tf2_ros static_transform_publisher --x 0.5416 --y -0.0053 --z 0.5904 --qx -0.500000 --qy 0.500102 --qz -0.500101 --qw 0.499796 --frame-id m0609_base --child-frame-id sim_camera
# 출력이 묻히면: grep -A1 "다른 터미널에서 실행" ~/Desktop/cobot3/logs/plants_world.log
```

- 두 씬 모두 로봇 자세가 같아 TF 값이 같다 (모종 씬은 베이스째 옮기므로 모종이 바뀌어도 같다). 값은 출력된 것을 쓴다.
- TF 가 없으면 결과가 `TF_FAILED: ... "m0609_base" ... does not exist` 가 된다. 확인: `ros2 run tf2_ros tf2_echo m0609_base sim_camera`

```bash
# 터미널 3: "준비" 를 마친 터미널 — 노드 3개를 .venv python 으로 한 번에
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/scan_grasp
ros2 launch launch/scan_grasp.launch.py 2>&1 | tee ~/Desktop/cobot3/logs/scan_grasp_plants.log
# 어느 폴더에서든: ros2 launch ~/Desktop/cobot3/ros_ws/src/Hoteasik/scan_grasp/launch/scan_grasp.launch.py
# 인자 예: ros2 launch launch/scan_grasp.launch.py stream_hz:=2.0 min_ripeness:=0.6 push_enabled:=true
```

- 상대 경로 `launch/...` 는 scan_grasp 폴더에서만 된다. 다른 폴더에서 실행하면 `'launch/scan_grasp.launch.py' is not a valid package name`.
- 모종 씬은 시작 직후 트리거를 **한 번만** 보낸다. 터미널 3 이 그보다 늦게 뜨면 첫 트리거를 놓치므로
  같은 모종에서 `ros2 topic pub --once /arm/scan_pose_reached std_msgs/msg/Bool "{data: true}"` 로 다시 보낸다 (Enter 는 다음 모종으로 넘어간다).

| launch 인자 | 기본값 | 넘기는 곳 |
|---|---|---|
| `use_sim_time` | true | 노드 3개 (실기는 false) |
| `stream_hz` | 0.0 | detect_objects |
| `min_ripeness` | 0.8 | grasp_point_server |
| `push_enabled` | false | grasp_point_server |
| `rgb_topic` | `rgb` | capture_synced·detect_objects (둘에 같은 값) |
| `depth_topic` / `camera_info_topic` | `depth` / `camera_info` | capture_synced (실기 D455 는 여기서 바꾼다) |
| `trigger_topic` | `arm/scan_pose_reached` | grasp_point_server (⚠ 태원과 합의 필요) |

### 통합 launch (v1·v2 선택 + 이미지 저장)

`launch/scan_grasp_all.launch.py` 하나로 v1·v2 를 고르고, 탐지·파지 이미지를 트리거마다 PNG 로 저장한다 (`image_saver.py`).
기존 `scan_grasp.launch.py`·`scan_grasp_v2.launch.py` 는 그대로 남아 있다.

```bash
# 터미널 3: "준비" 를 마친 터미널
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/scan_grasp
ros2 launch launch/scan_grasp_all.launch.py 2>&1 | tee ~/Desktop/cobot3/logs/scan_grasp_all_plants.log   # v2 + 이미지 저장
ros2 launch launch/scan_grasp_all.launch.py version:=v1                         # v1 파지점 서버
ros2 launch launch/scan_grasp_all.launch.py rqt:=true                           # rqt 창 2개도 띄움
```

| 추가 인자 | 기본값 | 내용 |
|---|---|---|
| `version` | `v2` | `v1` → `grasp_point_server.py`, `v2` → `grasp_point_server_v2.py` (그 밖의 값은 launch 가 거부) |
| `save_dir` | `scan_grasp/images` | 이미지 저장 폴더. 실행마다 그 아래 시작 시각 폴더 (`20261214_112942/`) 를 만든다 |
| `rqt` | `false` | `true` 면 `rqt_image_view` 창 2개: `/detect_service_image` (노드 `rqt_detect`), `/grasp_service_image` (노드 `rqt_grasp`) |

나머지 인자 (`use_sim_time`, `stream_hz`, `min_ripeness`, …) 는 위 표와 같다.

- 저장 파일: `detect_<sec>_<nanosec>.png` (박스·키포인트), `grasp_<sec>_<nanosec>.png` (응답 파지점 주황 원 + base x, y, z.
  v2 는 응답 딸기마다 줄기 점 초록 `S`·꼭지 분홍 `C` 와 그 사이 노란 선도 그린다. 파지점은 이 선 위에 있다).
  뒤쪽은 촬영 프레임 stamp 라 같은 트리거의 두 장이 같다. 같은 이름이 이미 있으면 `_1`, `_2` … 를 붙인다 (Isaac Stop/Play 로 sim 시각이 되돌아갈 때).
  저장할 때마다 로그에 `저장 | detect_….png` 가 나온다. 폴더는 `.gitignore` 에 들어 있다.
- **촬영·탐지가 실패하면 (`CAPTURE_FAILED`, `DETECT_FAILED`) 이미지가 발행되지 않으므로 저장도 안 된다.** `NO_TARGET` 이면 파지 이미지는 원 없이 사진만 저장된다.
- 저장 노드·rqt 창은 다른 노드와 함께 뜨므로 트리거보다 먼저 떠 있다 (`*_service_image` 는 트리거마다 한 번만 발행된다).
  그래도 launch 가 Isaac 의 첫 트리거보다 늦게 뜨면 첫 이미지는 놓친다. 이때는 `ros2 topic pub --once ...` 로 다시 보낸다.
- 세 launch 파일은 노드·서비스 이름이 같다. **하나만 띄우고, 노드를 하나씩 띄운 터미널이 남아 있지 않은지 확인한다**
  (`ps aux | grep -E "capture_synced|detect_objects|grasp_point_server"`). 같은 이름의 노드가 두 벌이면 트리거·서비스 요청이 두 벌로 처리된다.
- 연속 탐지 창 (`/detect_debug_image`) 은 띄우지 않는다. `stream_hz` 를 켤 때 `ros2 run rqt_image_view rqt_image_view /detect_debug_image` 로 따로 띄운다.

노드를 하나씩 띄울 때 (터미널 3개):

```bash
.venv/bin/python capture_synced.py     --ros-args -p use_sim_time:=true
.venv/bin/python detect_objects.py     --ros-args -p use_sim_time:=true
.venv/bin/python grasp_point_server.py --ros-args -p use_sim_time:=true
.venv/bin/python image_saver.py        --ros-args -p use_sim_time:=true   # 이미지 저장 (선택)
```

### v2 (꼭지에서 고정 거리 파지점)

줄기가 3개 이상 갈라진 송이에서는 가운데 과육의 줄기 점이 분기점에 찍혀, v1 파지점 (꼭지와 줄기 점의 가운데) 이
분기점 쪽으로 끌려가는 일이 있다. v2 는 줄기 점을 **방향으로만** 쓰고 꼭지에서 **1.5 cm** (`grasp_v2.py` 의
`GRASP_DIST_M`) 떨어진 곳을 파지점으로 한다. 줄기 점이 1.5 cm 보다 가까우면 줄기 점에서 멈춘다. 깊이 처리는 v1 과 같다.

| v2 파일 | 내용 |
|---|---|
| `grasp_v2.py` | 고정 거리 파지점 계산 |
| `pipeline_v2.py` | `add_grasps` 만 v2, 나머지는 `pipeline.py` 그대로 |
| `grasp_point_server_v2.py` | `grasp_point_server.py` 의 `add_grasps` 를 v2 로 바꿔 끼워 같은 노드를 띄운다. 파지 이미지 `_draw` 도 바꿔 끼워 줄기 점·꼭지를 더 그린다 |
| `launch/scan_grasp_v2.launch.py` | `scan_grasp.launch.py` 복사본, 파지점 서버만 v2 |
| `launch/scan_grasp_all.launch.py` | v1·v2 통합 (`version:=v1\|v2`, 기본 v2) + 이미지 저장 + rqt 창 선택 ("통합 launch" 절) |

v1 파일은 고치지 않았다. v2 는 노드 이름·파라미터·서비스·토픽이 v1 과 같으므로 **v1 과 동시에 띄우지 않는다**.
Isaac Sim (터미널 1)·가짜 TF (터미널 2) 는 v1 과 같고, 터미널 3 만 바꾼다:

```bash
# 터미널 3: "준비" 를 마친 터미널
cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/scan_grasp
ros2 launch launch/scan_grasp_v2.launch.py 2>&1 | tee ~/Desktop/cobot3/logs/scan_grasp_v2_plants.log
# 인자는 v1 과 같다: ros2 launch launch/scan_grasp_v2.launch.py min_ripeness:=0.6 push_enabled:=true
```

노드를 하나씩 띄울 때는 파지점 서버만 바꾼다:

```bash
.venv/bin/python grasp_point_server_v2.py --ros-args -p use_sim_time:=true
```

확인 명령 ("확인" 절) 도 그대로 쓴다 (노드 이름이 `/grasp_point_server` 로 같다). v2 테스트는 `tests/test_grasp_v2.py`, `tests/test_pipeline_v2.py`, `tests/test_grasp_point_server_v2.py`.

## 파라미터

| 노드 | 파라미터 | 기본값 | 설명 |
|---|---|---|---|
| capture_synced | `rgb_topic` / `depth_topic` / `camera_info_topic` | `rgb` / `depth` / `camera_info` | 실기 D455 는 launch 에서 바꾼다 |
| | `service_name` | `perception/capture` | |
| | `sync_slop_s` | 0.05 | rgb·depth 시각 차 허용 (s) |
| | `capture_timeout_s` | 1.0 | 요청 이후 프레임 대기 (s) |
| detect_objects | `model_path` | `Hoteasik/models/best.pt` | 포즈 모델 |
| | `conf_threshold` / `imgsz` | 0.25 / 640 | |
| | `service_name` | `perception/detect` | |
| | `stream_hz` | 0.0 | 테스트용 연속 탐지 주기 (Hz), 0 = 끔 |
| | `rgb_topic` / `debug_image_topic` / `service_image_topic` | `rgb` / `detect_debug_image` / `detect_service_image` | |
| grasp_point_server | `trigger_topic` | `arm/scan_pose_reached` | ⚠ 태원과 합의 필요 (`std_msgs/Bool`) |
| | `min_ripeness` | 0.8 | 실행 중 `ros2 param set` 으로 변경 가능 |
| | `push_enabled` / `push_service` / `push_timeout_s` | false / `vision/grasp_points` / 1.0 | ⚠ 받는 쪽 이름 합의 필요 |
| | `query_service` | `vision/get_grasp_point` | 테스트용 조회 |
| | `capture_service` / `detect_service` | `perception/capture` / `perception/detect` | |
| | `capture_timeout_s` / `detect_timeout_s` | 2.0 / 3.0 | 서비스 응답 대기 (s) |
| | `base_frame` / `tf_timeout_s` | `m0609_base` / 0.2 | |
| | `service_image_topic` | `grasp_service_image` | 응답 파지점 주황 원 |
| image_saver | `save_dir` | `scan_grasp/images` | 그 아래 실행마다 시작 시각 폴더 |
| | `detect_image_topic` / `grasp_image_topic` | `detect_service_image` / `grasp_service_image` | 받아서 PNG 로 저장할 토픽 |

응답 `message`: `OK`, `NO_TARGET`, `CAPTURE_FAILED: …`, `DETECT_FAILED: …`, `TF_FAILED: …`

## 확인

```bash
# 촬영만
ros2 service call /perception/capture strawberry_msgs/srv/CaptureRgbd | head -c 400
# 태원 대신 트리거 한 번
ros2 topic pub --once /arm/scan_pose_reached std_msgs/msg/Bool "{data: true}"
# 저장된 결과
ros2 service call /vision/get_grasp_point strawberry_msgs/srv/GetGraspPoint "{}"
# 화면
ros2 run rqt_image_view rqt_image_view /grasp_service_image
# 연속 탐지 (탐지 노드를 -p stream_hz:=2.0 으로 실행)
ros2 run rqt_image_view rqt_image_view /detect_debug_image
# 숙도 기준 바꾸기
ros2 param set /grasp_point_server min_ripeness 0.6
```

### rqt 이미지

`rqt_image_view` 창 하나에 토픽 하나가 보인다 (토픽 없이 실행하면 왼쪽 위 드롭다운에서 고른다). 여러 개 보려면 창을 여러 개 띄운다.

| 토픽 | 내용 | 갱신 |
|---|---|---|
| `/rgb` | Isaac 카메라 원본 | 재생 중 계속 |
| `/detect_service_image` | 탐지 결과 (박스·키포인트) | 트리거마다 한 번 |
| `/grasp_service_image` | 응답 파지점 (주황 원 + base x, y, z. v2 는 줄기 점 초록 S·꼭지 분홍 C·사이 노란 선 추가). 파지점 0 개면 원 없이 사진만 | 트리거마다 한 번 |
| `/detect_debug_image` | 연속 탐지 | `stream_hz` > 0 일 때 |

`*_service_image` 는 한 번만 발행되므로 rqt 를 먼저 켠 뒤 트리거를 보낸다. 모종 씬에서는 터미널 1 에서 Enter 를 누를 때마다 두 창이 새 모종 이미지로 바뀐다.

### 결과 읽기

| 로그 | 뜻 |
|---|---|
| `탐지 N 개 → 파지점 0 개 (min_ripeness 0.80)` + `NO_TARGET` | 탐지는 됐지만 숙도 기준 미달이거나 파지점 계산 실패. `min_ripeness 0.0` 으로 다시 보내서 x, y, z 가 나오면 숙도 때문 (응답 `ripeness_scores` 에 점수) |
| `TF_FAILED` | 터미널 2 (static TF) 가 안 떠 있다 |
| `결과 \| OK \| 파지점 N 개` 아래 `[i] ... x y z` | 파지점 (m0609_base, m) |

## 단위 테스트

"준비" 를 마친 터미널에서 (36 passed, v2·image_saver 테스트 포함):

```bash
.venv/bin/python -m pytest tests -q
```

## 합의가 필요한 항목

- 태원 이동 완료 토픽 이름·타입 (지금 기본값 `arm/scan_pose_reached`, `std_msgs/Bool`)
- 받는 쪽 서비스 이름과 `ReportGraspPoints` 형식
