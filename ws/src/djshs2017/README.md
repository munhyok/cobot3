# djshs2017 (민관) 개인 작업 공간

Isaac Sim + Doosan M0609 수업 과제와 개인 프로젝트를 모아 두는 폴더입니다.

## 폴더 구성

| 경로 | 내용 |
|---|---|
| [`strawberry_sim/`](strawberry_sim/README.md) | 딸기 수확 시뮬레이터 (고설재배 하우스 procedural 생성, 생육 모델, Nova Carter 통로 주행) |
| `L5_main_loop_minkwan .py` | L5 연습: 메인 루프. Stop → Play 를 다시 눌러도 홈 자세부터 처음부터 다시 시작 |
| `L6_task_controller_minkwan.py` | L6 연습: Task / Controller 구조로 큐브를 바라보는 로봇 |
| `L7_gripper_steps.py` | L7 예제: RG2 그리퍼로 큐브 집어 들기 → -45° 회전 → 내려놓기 (pick and place) |
| `L7_gripper_steps_minkwan.py` | 위 L7 파일과 같은 코드 (주석의 `[추가]` 표시만 없음) |
| `hellow A 4.txt` | 처음 만든 확인용 파일 |

## 과제 파일 실행

과제 파일은 로봇 USD 를 `<파일이 있는 폴더>/../robot/m0609_rg2_d455.usd` 에서 찾습니다.
그래서 팀 과제 폴더 `ws/isaacpjt/M0609/basic/` 에 복사해서 실행해야 합니다 (`ws/isaacpjt/M0609/robot/` 에 `m0609_rg2_d455.usd` 가 있어야 함).

```bash
cd ws/isaacpjt/M0609/basic
~/isaacsim/python.sh L6_task_controller_minkwan.py
```

## 참고

- 팀 규칙([docs/git-workflow.md](../../../docs/git-workflow.md))상 과제 제출본은 `ws/isaacpjt/M0609/basic/` 에 `_이름` 을 붙여 올립니다. 이 폴더의 L 파일은 개인 사본입니다.
- `L5_main_loop_minkwan .py` 는 파일 이름에 공백이 들어 있습니다 (팀 폴더의 파일도 같은 이름).
