# 트러블슈팅: scan_grasp 통합 launch · 이미지 저장 · 모종 배치 조정 (2026-12-14)

- 작성자: hoteasik
- 작업: v1·v2 통합 launch 작성, rqt 대신 탐지·파지 이미지를 파일로 저장, 모종 거리·높이 조정, 파지 이미지에 줄기 점·꼭지 표시
- 브랜치: `hoteasik_integration_v2` (기준 커밋 `b46d66e`, 이번 변경은 커밋 전)
- 작업 파일
  - `ros_ws/src/Hoteasik/scan_grasp/launch/scan_grasp_all.launch.py` (새로)
  - `ros_ws/src/Hoteasik/scan_grasp/image_saver.py`, `tests/test_image_saver.py` (새로)
  - `ros_ws/src/Hoteasik/scan_grasp/grasp_point_server_v2.py` (수정), `tests/test_grasp_point_server_v2.py` (새로)
  - `ros_ws/src/Hoteasik/isaac/strawberry_plants_world.py` (`PLANT_X`, `PLANT_Z`)
  - `ros_ws/src/Hoteasik/scan_grasp/README.md`, 루트 `.gitignore` (`scan_grasp/images/`)
- 로그: `logs/scan_grasp_plants.log`, `logs/scan_grasp_all_plants.log`, `logs/plants_world.log`
- 이미지: `scan_grasp/images/<시작 시각>/` (git 에 올리지 않음)

---

## 1. 촬영이 매번 `CAPTURE_FAILED: timeout`

**문제**
트리거가 와도 촬영이 실패해서 탐지 이미지가 아예 나오지 않았다 (10:22, 11:15 실행 모두).
```
[capture_synced]: 촬영 실패: CAPTURE_FAILED: timeout
[grasp_point_server]: 결과 | CAPTURE_FAILED: service timeout 2.0 s | 파지점 0 개 | 2002 ms
```

**확인한 것**
- 실패 이유가 `no camera_info` 가 아니라 `timeout` → camera_info 는 받았지만 **요청 이후 stamp 의 rgb·depth 프레임**이 1 s 안에 오지 않았다.
- 원인 후보 1 — **Isaac Stop → Play**: 실패한 두 실행 모두 Isaac 로그에서 Stop → Play(`world.reset()`) 재시작이 보이고, 그 뒤 트리거가 전부 실패했다. 성공한 12-13 v2 실행에는 Stop → Play 가 없었다. 재시작하면 sim 시각이 0 으로 돌아가 노드 시계와 이미지 stamp 가 어긋났을 수 있다.
- 원인 후보 2 — **노드가 두 벌**: launch 와 별도로 다른 터미널 3개에서 띄운 `capture_synced`·`detect_objects`·`grasp_point_server_v2` 가 살아 있었다 (같은 이름). 트리거 하나에 촬영 요청이 두 번씩 나갔다 (로그에 실패가 2번씩).

**해결**
따로 띄운 노드를 끄고, launch 를 먼저 띄운 뒤 Isaac 을 실행했다. 다시 트리거할 때는 Stop/Play 대신 `ros2 topic pub --once /arm/scan_pose_reached std_msgs/msg/Bool "{data: true}"`.

**확인**
11:30 이후 실행 6 회 모두 촬영 성공 (탐지 이미지 72 장 저장). 마지막으로 남은 `logs/scan_grasp_all_plants.log` 에서 `촬영 OK` 8 회, `촬영 실패` 0 회.
두 후보 중 어느 쪽이 원인인지는 따로 재현하지 않았다 (Stop → Play 뒤 `/clock` 과 `/rgb` stamp 비교가 남은 확인 방법).

---

## 2. `'launch/scan_grasp_all.launch.py' is not a valid package name`

**문제**
```
ValueError: 'launch/scan_grasp_all.launch.py' is not a valid package name
```

**원인**
상대 경로 `launch/...` 는 scan_grasp 폴더에서만 파일로 인식된다. 다른 폴더에서 실행하면 `ros2 launch` 가 이 문자열을 패키지 이름으로 읽는다.

**해결**
`cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/scan_grasp` 후 실행하거나 절대 경로로 실행한다.

---

## 3. `LaunchConfigurationEquals` deprecated 경고

**문제**
통합 launch 에서 v1/v2 서버를 고르는 조건에 경고가 나왔다.
```
UserWarning: The 'LaunchConfigurationEquals' and 'LaunchConfigurationNotEquals' Conditions are deprecated.
```

**해결**
`IfCondition(EqualsSubstitution(LaunchConfiguration('version'), 'v2'))` 로 바꿨다.

**확인**
`ros2 launch -p launch/scan_grasp_all.launch.py` 출력에 경고·오류 0 건.

---

## 4. rqt 창으로는 탐지·파지 이미지를 보기 어려움

**문제**
`*_service_image` 는 트리거마다 **한 번만** 발행된다. rqt 창이 늦게 뜨거나 다른 토픽을 보고 있으면 놓친다.

**해결 (사용자 결정: 저장 전용 노드)**
`image_saver.py` 를 새로 만들어 launch 에 넣었다. 기존 노드는 고치지 않았다.
- `/detect_service_image`, `/grasp_service_image` 구독 → `scan_grasp/images/<시작 시각>/detect_<stamp>.png`, `grasp_<stamp>.png`
- 같은 트리거의 두 장은 이름 뒤쪽 (촬영 stamp) 이 같다. 같은 이름이 있으면 `_1`, `_2` 를 붙인다 (Stop/Play 로 sim 시각이 되돌아가도 덮어쓰지 않게).
- rqt 창은 기본 끔 (`rqt:=true` 로 켬)

**확인**
- 단위 테스트 3개 (경로·덮어쓰기 방지·PNG 픽셀)
- 별도 ROS 도메인에서 실제 토픽으로 보내 두 PNG 저장 확인
- 실제 실행: 6 회 실행에서 detect 72 장, grasp 26 장 저장

---

## 5. `image_saver` 종료 시 `ExternalShutdownException` traceback

**문제**
SIGTERM 으로 끝낼 때 traceback 이 출력됐다.
```
rclpy.executors.ExternalShutdownException
```

**원인**
rclpy 가 시그널을 받아 종료하면 `spin()` 이 `KeyboardInterrupt` 가 아니라 `ExternalShutdownException` 을 낸다.

**해결**
`except (KeyboardInterrupt, ExternalShutdownException)` 로 함께 받는다.

**확인**
`timeout 3` 으로 실행 → traceback 없이 종료.

---

## 6. 모종을 멀리 두면 탐지 0 개

**문제**
모종이 너무 가까워 보여 0.3 m 뒤로 (`PLANT_X` 0.85 → 1.15 m) 옮겼더니 탐지가 0 개가 됐다.

**원인**
저장된 이미지 비교:

| 배치 (`PLANT_X` / `PLANT_Z`) | 딸기 크기 | 결과 |
|---|---|---|
| 0.85 / 0.55 | 큼, 화면 아래쪽이라 **그리퍼에 일부 가려짐** | 1 개 (ripe 0.68) |
| 1.15 / 0.55 | 15 ~ 20 px | 0 개 |
| 1.0 / 0.6 | 20 ~ 40 px | 0 개 (낮은 conf 로 다시 돌려도 0.10 ~ 0.16) |

딸기가 작아지면 신뢰도가 탐지 기준 `conf_threshold` 0.25 아래로 떨어진다.

**해결**
거리는 다시 **0.85 m**, 딸기가 그리퍼에 가려지지 않게 높이는 0.55 → **0.6 m** 로 올렸다.

**확인**
11:44 실행 (0.85 / 0.6 으로 추정) 에서 트리거마다 딸기 1 ~ 2 개 탐지, 파지점 계산 성공 (7번 참고).

---

## 7. 탐지는 되는데 파지점이 0 개

**문제**
탐지 이미지는 저장되는데 `grasp_*.png` 가 없거나 파지점이 0 개였다.

**원인 (세 단계)**
1. **가짜 TF 꺼짐**: 결과가 전부 `TF_FAILED: "m0609_base" ... does not exist`. 터미널 2 의 `static_transform_publisher` 가 떠 있지 않았다. TF 가 없으면 파지 이미지도 발행되지 않는다.
2. **숙도 기준 0.8**: 숙도 점수 = ripe 신뢰도인데, 이 씬에서는 0.3 ~ 0.6 → 전부 `NO_TARGET`.
3. **탐지 0 개**: 6번 (배치 문제).

**해결**
가짜 TF 를 켜고, 숙도 기준을 낮춰 실행했다.
```bash
ros2 launch launch/scan_grasp_all.launch.py min_ripeness:=0.3
# 실행 중: ros2 param set /grasp_point_server min_ripeness 0.3
```
탐지 기준 `conf_threshold` 는 시작할 때만 읽어서 `ros2 param set` 으로 바뀌지 않는다 (launch 인자에도 없음).

**확인**
```
탐지 2 개 → 파지점 2 개 (min_ripeness 0.30)
결과 | OK | 파지점 2 개 | 261 ms
  [0] 118_333339504_0 conf 0.63 | m0609_base x 0.945 y -0.010 z 0.595 m
  [1] 118_333339504_1 conf 0.47 | m0609_base x 0.733 y 0.043 z 0.601 m
```
남은 점: `y -0.47` 처럼 **옆 모종 (0.5 m 간격)** 의 딸기도 파지점으로 나온다.

---

## 8. 파지 이미지에 파지점 근거가 안 보임

**문제**
파지 이미지에는 주황 원과 좌표만 있어서, 파지점을 어떤 두 점으로 계산했는지 알 수 없었다.

**해결 (사용자 결정: 줄기 점–꼭지, v2 만)**
`grasp_point_server_v2.py` 에서 `add_grasps` 처럼 `_draw` 도 바꿔 끼웠다 (v1 파일은 그대로).
응답 딸기마다 줄기 점 초록 `S`, 꼭지 분홍 `C`, 그 사이 노란 선을 먼저 그리고 그 위에 v1 의 주황 원·좌표를 그린다.

**확인**
- 단위 테스트 3개 추가, 전체 36 passed
- 저장된 이미지에 그려 확대 확인: 두 점이 딸기 위 제자리에 찍힘
- 실제 실행 이미지로는 아직 확인 못 함 (11:44 실행은 수정 전, 11:52 실행은 파지점 0 개)
- 지금 배치에서는 두 점 사이가 약 20 px 라 주황 원 (반지름 9 px) 이 선을 대부분 덮는다
