# 탐색 자세 촬영 → 딸기 탐지 → 파지점 xyz 파이프라인 설계

- 작성일: 2026-12-12
- 작업 위치: `ros_ws/src/Hoteasik` (perception, strawberry_msgs)
- 기준 문서: `docs/flowchart/strawberry_robot_flowchart_main_1.md` 4.2절 (일 분배 변경으로 일부 다름, 아래 "흐름도와 다른 점")

## 1. 의도

태원 파트가 M0609를 탐색(Scan) 자세로 옮기고 "이동 완료" 토픽을 보내면, 호태식 파트가 자동으로 RGB-D 한 장을 찍고, 딸기를 탐지하고, 파지점 x, y, z (`m0609_base`, m)를 계산해 받는 쪽 서비스로 보낸다. 탐색 자세에서는 사진 한 장으로 탐지와 파지점 계산이 충분하므로 연속 영상은 실제 흐름에 쓰지 않는다.

## 2. 목표 / 비목표 / 실패 기준

- 목표
  - 이동 완료 토픽 하나로 촬영 → 탐지 → 파지점 → 전송이 사람 개입 없이 이어진다.
  - 세 단계가 노드로 나뉘어 각각 터미널에서 따로 불러 볼 수 있다.
  - 테스트할 때 터미널에서 서비스로 최근 결과를 받아 확인할 수 있다.
  - 테스트용 연속 탐지를 Hz 파라미터로 켜고 끌 수 있다.
- 비목표
  - 팔 움직이기 (태원), 파지점 → 접근 자세 생성 (문혁)
  - 다중 프레임 융합, MongoDB 저장, 월드 좌표 기록 (흐름도 H0·H25·H29·H30) — 이번 범위 밖
  - 새 모델 학습. 지금 `models/best.pt` (포즈 모델: 박스 + ripe/unripe + 키포인트 3개)를 그대로 쓴다.
- 실패 기준 (돌아가도 실패로 보는 것)
  - 팔이 움직이기 전(또는 움직이는 중)에 찍힌 프레임으로 파지점을 낸다.
  - 단계 하나가 실패했는데 아무 응답 없이 멈춘다.

## 3. 결정된 방식 (사용자 확정)

### 접근 방식 비교

| 안 | 내용 | 장단점 |
|---|---|---|
| **A. 서비스로 차례대로 부르기 (채택)** | 파지점 노드가 촬영 서비스 → 탐지 서비스를 차례로 부르고 계산 후 전송 | 사진 한 장과 결과가 정확히 짝지어짐, 실패 단계가 바로 드러남, 단계별 단독 테스트 가능. 서비스 정의 2개 추가 필요 |
| B. 토픽으로 흘려보내기 | 촬영 → 탐지 → 파지점이 토픽 발행·구독 | 정의 추가 없음. 결과 짝짓기를 stamp 로 해야 하고, 중간 누락 시 조용히 멈춤 |
| C. 노드 하나에 함수 3개 | 지금 `grasp_point_detector.py` 정리 | 가장 단순·빠름. "노드를 나눈다"는 요구와 맞지 않음 |

A 를 고른 이유: 실제 흐름이 "사진 한 장 → 결과 하나"이고, 테스트 때 촬영·탐지를 각각 불러 볼 수 있어서.

### 전체 흐름

```
[태원] 이동 완료 토픽
   │
   ▼
[grasp_point_server.py]  (파지점 노드, 순서 담당)
   ├─(서비스) [capture_synced.py]   → RGB-D 한 장 + camera_info
   ├─(서비스) [detect_objects.py]   → 박스·클래스·신뢰도·키포인트
   ├─ grasp.py 로 카메라 좌표 파지점 → tf2 로 m0609_base 변환
   ├─ 결과 저장 (테스트용 조회)
   └─(서비스 클라이언트) 받는 쪽 서비스로 x, y, z 전송  (파라미터로 켜고 끔)
```

- 실제 흐름: 계산이 끝나면 받는 쪽 서비스로 바로 보낸다 (사용자 확정, "나").
- 테스트: 저장된 결과를 터미널에서 서비스로 요청해 확인한다 (사용자 확정, "가").
- 연속 영상: 테스트할 때 화면 변화를 실시간으로 보기 위한 것. Hz 파라미터 (사용자 확정).
- 파일 이름은 흐름도를 따른다 (내 판단, 사용자 확인).
- 파지점 정의는 지금 코드(`grasp.py`)의 키포인트 방식: 꼭지와 줄기 점의 가운데 (내 판단, 사용자 확인). 흐름도의 bbox 중심 방식은 쓰지 않는다.

## 4. 노드별 설계

모든 새 코드는 새 폴더 `ros_ws/src/Hoteasik/scan_grasp/` 하나에 둔다 (사용자 확정). 기존 `perception/` 폴더는 건드리지 않는다. 노드는 지금 `grasp_point_detector.py` 처럼 python3 스크립트로 두고 `strawberry_ml` .venv 에서 실행한다 (내 판단: 지금 실행 방식 유지, ament 패키지로 만들지 않음). 토픽·서비스 이름은 모두 파라미터.

```
ros_ws/src/Hoteasik/scan_grasp/
├── capture_synced.py       촬영 노드
├── detect_objects.py       탐지 노드
├── grasp_point_server.py   파지점 노드 (순서 담당 + 전송 + 테스트 조회)
├── ros_image.py            공용 이미지 변환 함수
├── grasp.py                perception/grasp.py 복사본 (사용자 확정, 원본을 고치면 함께 고친다)
├── tests/                  pytest 단위 테스트
└── README.md               실행 방법
```

예외: 새 서비스 정의 3개는 `strawberry_msgs/srv` 에 둔다 (ROS 인터페이스는 별도 빌드 패키지에서만 생성됨).

### 4.1 촬영 노드 `perception/capture_synced.py`

- 구독: `rgb`, `depth` (ApproximateTimeSynchronizer, `sync_slop_s` 0.05), `camera_info`
- 서비스 서버: `perception/capture` (`strawberry_msgs/srv/CaptureRgbd`)
- 동작: 요청을 받은 시각 **이후** stamp 의 동기 프레임이 올 때까지 기다렸다가 돌려준다 (`capture_timeout_s` 1.0). 요청 전 프레임은 쓰지 않는다 — 팔 이동 전 프레임 방지 (내 판단, 흐름도 H3 "요청 이후 프레임만" 과 같음).
- 실패: 시간 안에 프레임이 없거나 camera_info 가 없으면 `success=false`, `message="CAPTURE_FAILED: <사유>"`.
- 콜백 그룹: 서비스 대기 중에도 영상 콜백이 돌아야 하므로 MultiThreadedExecutor + 재진입 가능 콜백 그룹 (내 판단).

### 4.2 탐지 노드 `perception/detect_objects.py`

- 서비스 서버: `perception/detect` (`strawberry_msgs/srv/DetectStrawberries`) — 요청의 rgb 한 장을 추론해 결과를 돌려준다.
- 모델: `model_path` (기본 `models/best.pt`), `conf_threshold` 0.25, `imgsz` 640 — 지금 값 그대로.
- 테스트용 연속 탐지: 파라미터 `stream_hz` (기본 0 = 끔). 0 보다 크면 `rgb` 를 구독해 그 주기로 추론하고 박스·키포인트를 그린 이미지를 `detect_debug_image` 로 발행한다. 깊이·TF 는 쓰지 않는다 — 탐지만 본다 (내 판단).
- 서비스 결과 이미지도 `detect_service_image` 로 한 번 발행 (rqt 확인용, 지금 노드와 같은 방식).

### 4.3 파지점 노드 `perception/grasp_point_server.py`

- 구독: 이동 완료 토픽 `trigger_topic` (기본 `arm/scan_pose_reached`, `std_msgs/Bool`, `data=true` 일 때만 시작) — ⚠ 이름·타입은 태원과 합의 필요 (아래 7장).
- 순서: 촬영 서비스 → 탐지 서비스 → `grasp.py` 로 꼭지·줄기 점 깊이 역투영 → 촬영 stamp 의 tf2 `sim_camera → m0609_base` 변환 → 숙도 필터 (`min_ripeness` 파라미터, 기본 0.8 — 지금 값 유지, 실행 중 `ros2 param set` 으로 바꿀 수 있게, 사용자 확정) → confidence 내림차순 → 결과 저장 → 전송.
- 처리 중 트리거가 또 오면 무시하고 로그만 남긴다 (내 판단).
- 결과 형식: 지금 `GetGraspPoint` 응답과 같은 필드 (`success`, `message`, `grasp_points`, `ripeness_scores`, `berry_ids`, `confidences`, `sigma_mm`). `message` 는 `OK` / `NO_TARGET` / `CAPTURE_FAILED: …` / `DETECT_FAILED: …` / `TF_FAILED: …`.
- 전송: `push_enabled` (기본 false), `push_service` (기본 `vision/grasp_points`), 서비스 타입 `strawberry_msgs/srv/ReportGraspPoints`. 받는 쪽이 없으면 `push_timeout_s` 동안 기다린 뒤 경고 로그만 남기고 결과는 저장해 둔다.
- 테스트용 조회: 기존 `vision/get_grasp_point` (`GetGraspPoint`) 서버를 이 노드가 맡는다 (내 판단). 마지막 저장 결과만 돌려준다. 파이프라인은 **태원의 이동 완료 토픽으로만** 시작한다 (사용자 확정) — 서비스 요청으로는 촬영을 시작하지 않으며 `scan_trigger`·`min_ripeness` 요청 필드는 쓰지 않는다.
- 결과 이미지: 응답한 파지점을 주황 원으로 그려 `grasp_service_image` 발행 (지금 방식 유지).
- 서비스 호출은 콜백 안에서 블로킹하지 않도록 별도 콜백 그룹 + MultiThreadedExecutor (내 판단).

### 4.4 새 서비스 정의 (`strawberry_msgs/srv`)

```
# CaptureRgbd.srv — 촬영 노드
---
bool success
string message
sensor_msgs/Image rgb
sensor_msgs/Image depth
sensor_msgs/CameraInfo camera_info
```

```
# DetectStrawberries.srv — 탐지 노드
sensor_msgs/Image rgb
---
bool success
string message
int32[] class_ids          # 0 ripe, 1 unripe
float32[] confidences
float32[] boxes_xyxy       # 4 × N, px
float32[] keypoints_xy     # 3 × 2 × N, px. 순서: 0 줄기 점, 1 꼭지, 2 끝점. 없는 키포인트는 NaN
```

```
# ReportGraspPoints.srv — 받는 쪽이 서버 (⚠ 받는 쪽과 합의 필요)
geometry_msgs/PointStamped[] grasp_points   # m0609_base, m, confidence 내림차순
float32[] ripeness_scores
string[] berry_ids
float32[] confidences
---
bool accepted
string message
```

`CMakeLists.txt` 에 세 파일과 `sensor_msgs` 의존을 추가, `package.xml` 에 `sensor_msgs` 추가.

## 5. 지금 코드와의 관계

- `grasp.py` 는 `scan_grasp/` 에 복사해 쓴다 (`detections()` 대신 서비스 응답 배열에서 꼭지·줄기 점을 꺼내 `grasp3d()` 호출).
- `grasp_point_detector.py` 의 `image_to_numpy`, `numpy_to_image`, `ripeness_of`, `project` 는 세 노드가 같이 쓰므로 `scan_grasp/ros_image.py` 에 옮겨 적는다 (내 판단). 원래 파일은 고치지 않는다.
- `perception/` 의 기존 파일은 지우거나 고치지 않는다. 정리 여부는 사용자가 정한다.

## 6. 흐름도와 다른 점

| 항목 | 흐름도 4.2 | 이번 설계 |
|---|---|---|
| 시작 신호 | 문혁 `GetGraspPoint` 요청 | 태원 이동 완료 토픽 |
| 단계 연결 | 촬영 → 탐지 토픽, 나머지 프로세스 내부 | 모두 서비스 |
| 결과 전달 | 서버로 응답 | 받는 쪽 서비스로 전송 + 테스트용 조회 서버 |
| 촬영 장수 | 같은 자세 N장 융합 | 1장 (`sigma_mm` 은 0) |
| 파지점 | bbox 중심 + 열매 중심 보정 | 꼭지·줄기 점 가운데 (키포인트) |

## 7. 합의가 필요한 항목

- 태원 이동 완료 토픽 이름·타입 (지금 태원 코드에 없음, 기본값 `arm/scan_pose_reached` `std_msgs/Bool`로 둠)
- 받는 쪽 서비스 이름·`ReportGraspPoints` 형식

## 8. 확인 방법

- 단위 테스트 (pytest, ROS 없이): 탐지 응답 배열 ↔ 딸기 목록 변환, 숙도 필터·정렬, 결과 조립 함수
- 노드 확인 (Isaac Sim 씬 실행 중):
  - `ros2 service call /perception/capture strawberry_msgs/srv/CaptureRgbd`
  - `ros2 topic pub --once /arm/scan_pose_reached std_msgs/msg/Bool "{data: true}"` → 로그와 `grasp_service_image`
  - `ros2 service call /vision/get_grasp_point strawberry_msgs/srv/GetGraspPoint "{}"` → 저장된 결과
  - `stream_hz:=2.0` 으로 탐지 노드 실행 → `detect_debug_image`

## 9. 빌더에게 남기는 것

- 서비스 대기 시간 기본값(1.0 s, 3.0 s 등)은 실행해 보고 조정
- 로그 문구, 이미지 그리기 색은 지금 노드 방식을 따른다
