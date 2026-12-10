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
