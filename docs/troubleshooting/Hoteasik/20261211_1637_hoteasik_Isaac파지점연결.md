# 트러블슈팅: Isaac Sim 손목 카메라 → 딸기 상세 탐지 → 파지점 x, y, z 연결 (2026-12-11)

- 작성자: hoteasik
- 작업: M0609 손목 D455 카메라 영상으로 딸기를 탐지해 `m0609_base` 기준 파지점 x, y, z를 TF2로 구하고 `GetGraspPoint` 서비스로 보내기. Isaac Sim 5.1 + ROS 2 Jazzy, rqt에 파지점 주황색 원 표시
- 작업 폴더: `ros_ws/src/Hoteasik/` (`isaac/`, `perception/`, `strawberry_msgs/`, `models/best.pt`)
- 관련 문서: `docs/flowchart/strawberry_robot_flowchart_main_1.md` 4.2·5.3 ①, `docs/report/딸기_Isaac_파지점_작업히스토리_자료/`

---

## 1. rqt에서 카메라 이미지가 안 보임 (가장 큰 문제)

**문제**
`strawberry_view_world.py`로 Isaac을 띄운 뒤 rqt_image_view를 열었는데, 이미지가 하나도 나오지 않았다.

**원인**
Isaac 로그에 `ROS2 Bridge startup failed`가 찍혀 있었다. ROS 2 브리지 라이브러리 경로가 `LD_LIBRARY_PATH`에 없어서 브리지가 뜨지 않았고, 카메라 토픽 발행자가 0개였다.

**해결**
`isaac/run_view_world.sh`가 `ROS_DISTRO`, `RMW_IMPLEMENTATION`, `LD_LIBRARY_PATH`를 **이 프로세스에만** 설정한 뒤 `strawberry_view_world.py`를 실행한다. `~/.bashrc`는 건드리지 않는다(Claude 스킬 `no-bashrc-edit`로 금지).

**확인**
`ros2 topic info -v /rgb`의 Publisher count가 0에서 발행 중으로 바뀌었고, rqt에 영상이 나왔다.

**교훈**
Isaac 터미널은 `/opt/ros/jazzy`를 source하지 않은 새 터미널에서 `run_view_world.sh`로 띄운다.

---

## 2. `sim_scene_1m.usd`에서 카메라가 안 뜸

**문제**
딸기가 있는 `sim_scene_1m.usd`를 쓰려고 했는데 카메라가 뜨지 않았다.

**원인**
- D455 payload 경로(`isaac_ws/.../rsd455/rsd455.usd`)가 없는 파일을 가리켰다.
- `camera_info` 발행이 없었다.
- rgb와 depth를 서로 다른 카메라가 내보내고 있었다(약 1 cm 어긋남).

**해결**
원본은 수정하지 않았다. 카메라 그래프가 정상인 `pick_place_cube_ros.usd`를 복사해 `isaac/world/strawberry_view_world.usd`를 만들고, 딸기 모종만 추출해(`strawberry_plant.usd`, 열매 10개) 넣었다. 외부 참조는 모두 cobot3 안으로 바꿨다.

**확인**
`UsdUtils.ComputeAllDependencies`로 외부 참조가 모두 `~/Desktop/cobot3` 안인 것을 확인했다. MDL 미해결 경고는 원본 씬에도 똑같이 있다.

---

## 3. 딸기 재질 복사 시 `Sdf.CopySpec: unknown spec Looks/Strawberry`

**문제**
딸기 모종을 새 월드로 옮기면서 재질을 복사하다가 오류가 났다.

**원인**
재질이 루트 레이어에 직접 있지 않고, 여러 레이어를 합성한 결과에만 있었다. `Sdf.CopySpec`은 레이어 단위로만 복사한다.

**해결**
`Usd.Stage.OpenMasked(...).Flatten()`으로 합성 결과를 한 레이어로 만든 뒤 복사했다.

**확인**
`build_world.py` 재실행 성공.

---

## 4. 딸기 위치 지정 시 `AddTranslateOp`: 이미 있음

**문제**
참조한 딸기 prim에 위치를 넣으려고 `AddTranslateOp()`을 부르자 오류가 났다.

**원인**
참조한 딸기 USD에 translate op가 이미 있었다.

**해결**
op가 있으면 기존 속성에 `Set`하고, 없을 때만 추가한다.

**확인**
`build_world.py` 재실행 성공.

---

## 5. Isaac kit python 밖에서 `import pxr` 실패

**문제**
USD 구조를 덤프하려고 Python에서 `pxr`을 import했는데 실패했다.

**원인**
`python.sh` 밖에서 실행하면 USD 라이브러리 경로가 잡히지 않는다.

**해결**
`omni.usd.libs` 경로를 `PYTHONPATH`와 `LD_LIBRARY_PATH`에 지정해서 읽기 전용으로 덤프했다.

**확인**
씬 구성 덤프 성공(카메라 그래프 `sim_camera` 640×640, TF 발행 없음 확인).

---

## 6. 영상이 90° 누워 있음

**문제**
rqt에 나온 손목 카메라 영상이 90° 돌아가 있었다.

**원인**
D455가 브래킷에 `rotateZYX (-90, 0, -90)`으로 장착돼 있다. joint_6 = 0이면 영상의 오른쪽이 베이스 +z(위)를 향해 누운 상태가 된다. 이 자세에서 joint_6 축은 카메라 시선축(베이스 +x)과 평행하다.

**해결**
관절을 `[0, 0, 90, 0, 0, 90]`으로 바꿨다. joint_6 = 90°에서 영상 오른쪽 = 로봇 오른쪽(−y), 영상 아래 = −z가 되어 영상이 바로 선다.

**확인**
URDF FK(Lula)로 광학 프레임 축을 계산해 확인했다. 실제 rqt 영상도 바로 섰다. 이 계산은 USD link_6(q = 0) 위치 (0.0001, 0.0064, 1.0345) m가 URDF FK 값과 일치하는 것을 먼저 확인한 뒤에 했다.

---

## 7. cv_bridge 사용 시 numpy 버전 충돌 우려

**문제**
탐지 노드는 `~/strawberry_ml/.venv`(ultralytics 포함)에서 돌아가는데, 시스템 cv_bridge를 쓰면 충돌할 수 있었다.

**원인**
`.venv`의 numpy는 2.5.4이고, 시스템 cv_bridge는 numpy 1로 빌드돼 있다.

**해결**
cv_bridge를 쓰지 않고 `np.frombuffer`로 `rgb8`·`32FC1` 메시지를 직접 변환한다.

**확인**
메시지 → 배열 → 메시지 왕복 결과가 일치했다.

---

## 8. flake8 `I100` (grasp import 순서)

**문제**
`ament_flake8` 검사에서 `grasp_point_detector.py`의 `import grasp`가 `I100`으로 걸렸다.

**원인**
flake8이 같은 폴더의 모듈 `grasp`를 서드파티 모듈로 판단했다.

**해결**
팀 양식(우리 코드 import를 맨 뒤에)을 유지하고 해당 줄에 `# noqa: I100`을 붙였다.

**확인**
`ament_flake8`, 120자 검사, `py_compile` 모두 통과.

---

## 9. Claude 보고 오류 — "실제 딸기 사진에서 5개 탐지"

**문제**
Claude가 실제 딸기 사진에서 5개를 탐지했다고 보고했다.

**원인**
확인에 쓴 이미지가 딸기 사진이 아니라 COCO 사진이었다. 분홍 파라솔이 ripe로 오탐된 것을 그대로 보고했다.

**해결**
보고를 정정했다. imanlab 실사 이미지로 다시 확인했고, ripe 0.92로 탐지됐다.

**확인**
이미지를 직접 열어 내용을 확인했다.

**교훈**
검증 이미지는 경로만 보지 말고 직접 열어 본다. Isaac 없이 한 오프라인 확인과 Isaac 실측 결과는 구분해서 보고한다.

---

## 10. 서비스 테스트에서 주황색 원 이미지를 못 받음

**문제**
`GetGraspPoint` 응답 때만 발행하는 주황색 원 이미지를 테스트 코드가 받지 못했다.

**원인**
테스트 구독을 이미지 발행 뒤에 만들었다. 토픽이 VOLATILE이라 구독 전에 발행된 메시지는 받을 수 없다.

**해결**
테스트에서 발행 함수를 가로채 발행 내용을 직접 확인하도록 바꿨다.

**확인**
이미지 2장 수신을 확인했다. 응답은 `OK`, 2개, conf 0.95·0.93이었다.

---

## 11. 파지점이 꼭지에 너무 가까움

**문제**
확인 이미지에서 주황색 원(파지점)이 꼭지와 줄기 사이가 아니라 꼭지에 거의 붙어 있었다.

**원인**
옛 정의는 끝점 → 꼭지 축을 꼭지에서 1 cm 연장한 점이었다(`G = C + 0.01·(C − T)/‖C − T‖`). 그래서 파지점이 꼭지 바로 위에 찍혔다.

**해결**
파지점을 꼭지와 줄기 점의 가운데로 바꿨다(`G = C + 0.5·(S − C)`, 2D는 `g = c + 0.5·(s − c)`). 줄기 점의 깊이가 배경으로 튀면 꼭지 깊이로 대신 쓴다. 바꾼 파일은 아래와 같다.
- `~/strawberry_ml/inference/grasp.py`(원본), `Hoteasik/perception/grasp.py`(복사본)
- `~/strawberry_ml/evaluation/visualize.py`
- `~/strawberry_ml/tests/test_grasp.py`, `tests/test_visualize.py`

**확인**
같은 이미지(`imanlab_00224`, 판 깊이 0.35 m)에서 파지점 z가 0.743 → 0.768 m, 0.664 → 0.688 m로 약 2.5 cm 위(줄기 쪽)로 옮겨졌다. `strawberry_ml` 테스트는 PASS 35, FAIL 0이었다.

---

## 12. 탐지 노드 로그 파일에 첫 줄만 남음 (미해결)

**문제**
탐지 노드 출력을 `tee`로 파일에 남겼는데 첫 줄만 기록됐다.

**원인**
`tee` 파이프에서 ROS 2 로그가 버퍼링된 것으로 추정한다. 확인하지는 않았다.

**해결**
아직 적용하지 않았다. 필요하면 `RCUTILS_LOGGING_BUFFERED_STREAM=0`을 설정해 본다.

---

## 13. 남은 것

- **파지점 정의 충돌**: 흐름도 4.2.1·5장은 "열매 중심 (⚠ 문혁 합의)"인데, 코드는 "꼭지와 줄기 점 가운데"다. 흐름도, 설계 문서 `2026-12-11-strawberry-pose-keypoint-design.md`, 학습 평가 지표 `kpt_metrics.py`는 아직 옛 정의다.
- **`strawberry_msgs` 위치**: 팀 공용 패키지(D9)인데 지금은 `Hoteasik/strawberry_msgs`에 있다. 팀과 위치·이름을 정해야 한다.
- **가짜 TF**: 팀 TF가 완성되면 `static_transform_publisher` 터미널만 빼면 된다. 프레임 이름(`m0609_base`, `sim_camera` 또는 `camera_color_optical_frame`)을 합의해야 한다.
- **Isaac 실측**: `/rgb` 발행까지만 확인했다. test 이미지 판 텍스처와 서비스 응답은 Isaac 안에서 아직 확인하지 않았다.
- **3D 오차 평가**: test 이미지 판은 평면이라 파지점 3D 오차(mm)를 잴 수 없다. 정답 위치가 있는 3D 딸기 모델로 측정할지 정해야 한다.
