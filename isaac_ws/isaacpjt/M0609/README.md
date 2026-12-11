# M0609 Isaac Sim 예제

두산 M0609 로봇팔 + OnRobot RG2 그리퍼로 Isaac Sim을 연습하는 코드입니다.
레포를 어느 폴더에 clone해도 그대로 실행되도록, 파일 경로는 모두 **스크립트 위치 기준**으로 계산합니다.

## 폴더 구성

```
M0609/
├── basic/                         # 강의 단계별 예제 (L3 ~ L11), 파일명 뒤는 작성자
├── descriptor/
│   └── m0609_robot_description.yaml   # Lula(IK·trajectory·RRT)용 로봇 설명
└── robot/
    ├── m0609_rg2.urdf.xacro       # 조립 설명서 (사람이 고치는 파일)
    ├── m0609_rg2.urdf             # xacro로 만든 완성본 (코드가 읽는 파일, 직접 수정 X)
    ├── m0609_rg2/m0609_rg2.usd    # URDF를 Isaac Sim으로 import한 USD
    ├── m0609/                     # M0609 팔 URDF + 메쉬(.dae)
    ├── rg2/                       # RG2 그리퍼 xacro + 메쉬(.stl)
    └── convert_mesh_units.py      # 메쉬 단위 변환(mm → m) 도구
```

## 실행 방법

Isaac Sim에 들어 있는 Python으로 실행합니다. `~/isaacsim`은 각자 Isaac Sim을 설치한 위치로 바꿔 주세요.

```bash
~/isaacsim/python.sh isaac_ws/isaacpjt/M0609/basic/L8_ik_taewon.py
```

- 어느 폴더에서 실행해도 됩니다. 스크립트가 `Path(__file__)`로 자기 위치를 찾아 `robot/`, `descriptor/` 경로를 만듭니다.
- 매번 경로를 치기 번거로우면 `~/.bashrc`에 별칭을 등록해 두세요. 예제 주석의 `isaac_python`이 이 별칭입니다.
  ```bash
  alias isaac_python=~/isaacsim/python.sh
  ```
- 창을 닫으면 프로그램이 종료됩니다.

## 예제 목록

| 단계 | 파일 | 내용 | 필요한 파일 |
|---|---|---|---|
| L3 | `L3_scene_objects.py`, `L3_example.py`, `L3_scene_objects_follow.py` | 장면에 큐브·콘 추가, 조회, 이동 | 없음 |
| L4 | `L4_robot_joints_*.py` | 관절 각도로 로봇 움직이기 | 로봇 USD |
| L5 | `L5_main_loop_*.py` | 메인 루프, Stop → Play 시 처음부터 다시 시작 | 로봇 USD |
| L6 | `L6_task_controller_*.py` | Task·Controller 구조, 큐브를 바라보는 로봇 | 로봇 USD |
| L7 | `L7_gripper_steps_*.py` | 그리퍼로 큐브 pick and place | 로봇 USD |
| L8 | `L8_ik_*.py` | IK로 관절 각도 구해서 pick and place | 로봇 USD, URDF, description yaml |
| L9 | `L9_follow_target_taewon.py`, `L9_ik_munhyok.py` | 뷰포트에서 움직인 타겟 따라가기 | 로봇 USD, URDF, description yaml |
| L10 | `L10_trajectory_*.py` | trajectory로 직선 상승·하강 | 로봇 USD, URDF, description yaml |
| L11 | `L11_rrt_*.py` | RRT로 벽을 피해 pick and place | 로봇 USD, URDF, description yaml, RRT yaml |
| - | `m0609_color_detector_hoteasik.py` | ROS 2 노드: `/rgb` 카메라 이미지에서 색 검출 | ROS 2 (Isaac Sim 아님) |

### ⚠️ 아직 레포에 없는 파일
아래 파일은 코드가 참조하지만 레포에 올라와 있지 않습니다. 가진 사람이 아래 위치에 커밋해 주세요.

| 파일 | 넣을 위치 | 쓰는 예제 |
|---|---|---|
| `m0609_rg2_d455.usd` (RG2 + D455 카메라 달린 로봇) | `robot/` | L4 ~ L11 |
| `m0609_rrt_planner.yaml` | `descriptor/` | `L11_rrt_taewon.py` |
| `m0609_rrt_config.yaml` | `descriptor/` | `L11_rrt_munhyok.py` |

