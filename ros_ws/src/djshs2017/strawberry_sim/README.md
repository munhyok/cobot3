## 로봇 URDF / xacro

### URDF를 Isaac Sim GUI로 가져오기
`File > Import` → `robot/m0609_rg2.urdf` 선택.
메쉬 경로가 `robot/` 폴더 기준 상대 경로(`m0609/meshes/...`, `rg2/meshes/...`)라서 자동으로 찾습니다.

### 로봇 구조를 바꿨을 때 (xacro 수정 후)
`.xacro`만 고치고, URDF는 명령으로 다시 만듭니다. **꼭 `robot/` 폴더 안에서** 실행하세요.

```bash
source /opt/ros/jazzy/setup.bash
cd isaac_ws/isaacpjt/M0609/robot
xacro m0609_rg2.urdf.xacro -o m0609_rg2.urdf
```

- 인자를 바꾸려면: `xacro m0609_rg2.urdf.xacro tcp_offset_z:=0.2 -o m0609_rg2.urdf`
- `.xacro`와 새로 만든 `.urdf`를 같이 커밋하세요.

### 경로 규칙 (새 파일 추가할 때)
- **절대 경로(`/home/이름/...`)를 코드·URDF에 쓰지 마세요.** 다른 사람 PC에서 깨집니다.
- Python: `Path(__file__).resolve().parents[1] / "robot" / "파일이름"` 형태로 씁니다.
- URDF·xacro 메쉬: `robot/` 폴더 기준 상대 경로로 씁니다. 예: `rg2/meshes/visual/gripper_body.stl`

## 이 폴더의 파일

딸기 수확 시뮬레이터의 본체(씬 생성기, 생육 모델, 주행 유틸 등)는 [`ws/src/djshs2017/strawberry_sim/`](../../../../ws/src/djshs2017/strawberry_sim/README.md)로 옮겼다.
여기에는 아래 파일만 남아 있다. 두 스크립트는 `scene_paths`, `nav_utils` 같은 모듈을 import 하므로, 실행하려면 그 폴더가 파이썬 경로에 있어야 한다.

| 파일 | 내용 | 상태 |
|---|---|---|
| `nova_carter_drive.py` | Isaac Sim: 딸기 하우스 씬에 Nova Carter 를 불러와 통로를 주행시킨다 | ⚠️ Isaac Sim 에서 미실행 |
| `isaac_harvest_demo.py` | Isaac Sim 단독 데모: 로봇 없이 가상 그리퍼(proxy)로 수확 흐름 전체를 확인 | ⚠️ 이전 씬 기준이라 현재 씬과 맞지 않음 |
| `strawberry_sim_설계.md` | 로봇·그리퍼·센서 선정, 손상 없는 수확 방법, Isaac Sim 적용 방법, 2주 일정 | |
| `strawberry_growth_분석.md` | 딸기 생육 알고리즘(GDD, 엽 출현, thyrse 분기, 과실 비대) 문헌 분석과 적용 내용 | |
| `docs_img/` | 문서용 그림 9장 (하우스 단면·통로 시점, 포기, 생육 곡선·타임랩스, 착색 단계 등) | |
| `.gitignore` | 생성물 제외 규칙 | |
