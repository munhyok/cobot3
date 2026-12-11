# djshs2017 — 딸기 수확 시뮬레이터

Isaac Sim에서 딸기 고설재배 하우스를 자동으로 만들고, 수확 로봇(Nova Carter)과 적재 로봇(MiR250 A·B)이 통로를 주행하는 시뮬레이션입니다.
코드는 [`strawberry_sim/`](strawberry_sim/README.md)에 있습니다. 옵션·파일별 설명은 그 폴더의 README를 보세요.

이 문서는 **다른 사람 컴퓨터에서 처음부터 실행하는 순서**만 정리합니다.

## 준비물

| 하려는 것 | 필요한 것 |
|---|---|
| 테스트 실행 | Python 3 + numpy (`pip install numpy`) |
| 하우스 씬(USD) 만들기 | Isaac Sim **또는** `pip install usd-core numpy` |
| 로봇 주행 (창이 뜨는 시뮬레이션) | Isaac Sim 5.x |

아래 명령의 `~/isaacsim`은 Isaac Sim을 설치한 폴더입니다. 다른 곳에 설치했다면 그 경로로 바꾸세요.

## 1. 코드 받기 (처음 한 번)

```bash
git clone https://github.com/munhyok/cobot3.git
cd cobot3
git checkout djshs2017_strawberry-sim
```

이미 받아 둔 경우에는 최신으로 갱신만 합니다.

```bash
git checkout djshs2017_strawberry-sim && git pull
```

## 2. 코드 폴더로 이동

**아래 3~6번 명령은 모두 이 폴더 안에서 실행해야 합니다.** 결과 파일을 지금 폴더 기준 `out/`에 만들고 읽기 때문입니다.

```bash
cd ws/src/djshs2017/strawberry_sim
```

## 3. 테스트 (Isaac Sim 없이)

코드가 제대로 받아졌는지 확인합니다. 각각 마지막에 `PASS`가 찍히고 오류 없이 끝나면 정상입니다.

```bash
python3 test_strawberry_sim.py
python3 test_mir250.py
python3 test_robot_a_conveyor.py
python3 test_crate_fill_monitor.py
```

- usd-core(pxr)가 없으면 USD를 만드는 테스트는 `(pxr 없음 → ... 건너뜀)`이라고 나오고 넘어갑니다. 정상입니다.

## 4. 하우스 씬 만들기

```bash
~/isaacsim/python.sh build_scene.py --out out/house_dev.usd --x-range 0 10
```

- `out/house_dev.usd`(하우스)와 `out/house_dev_gt.json`(딸기 위치·수확 가능 여부)이 생깁니다.
- `--x-range 0 10`: 딸기 포기를 0~10 m 구간에만 심는 개발용 옵션입니다. 빼면 하우스 1동 전체(약 600 MB)를 만듭니다.
- Isaac Sim 없이 `pip install usd-core numpy`를 했다면 `~/isaacsim/python.sh` 대신 `python3`로 실행해도 됩니다.
- `out/`은 `.gitignore`에 들어 있어서 커밋되지 않습니다. 각자 컴퓨터에서 한 번 만들어야 합니다.

## 5. 로봇 주행 (Isaac Sim 필요)

4번에서 만든 하우스를 불러와서 주행합니다. Isaac Sim 창이 뜨고, 창을 닫으면 끝납니다.

**수확 로봇(Nova Carter) 혼자 통로 주행**

```bash
~/isaacsim/python.sh nova_carter_drive.py --house out/house_dev.usd
```

**대형 주행: 적재 B(MiR250) — 수확 H(Nova Carter) — 적재 A(MiR250)**

```bash
~/isaacsim/python.sh formation_drive.py --house out/house_dev.usd
```

- 모든 통로를 지그재그로 돌게 하려면 맨 뒤에 `--serpentine`을 붙입니다.
- MiR250 USD(`out/mir250.usd`)는 없으면 자동으로 만듭니다.
- Nova Carter 모델은 Isaac Sim 기본 에셋(인터넷)에서 자동으로 찾습니다. MiR250은 레포 안의 URDF로 만들어서 인터넷이 필요 없습니다. **인터넷 연결이 필요합니다.** 다른 Nova Carter USD를 쓰려면 `--asset <USD 경로>`로 넘깁니다.
- 창 없이 돌리려면 `--headless`를 붙입니다.

## 6. 그 밖의 씬 만들기 (선택)

```bash
# MiR250 로봇 USD만 따로 만들기 (pxr 필요)
~/isaacsim/python.sh mir250_asset.py usd --out out/mir250.usd

# 적재 로봇 A·B + 수거 스테이션 테스트 씬 (pxr 필요, --mir 를 붙이면 차체가 MiR250)
~/isaacsim/python.sh robot_a_conveyor.py --out out/robot_a_station.usd --mir
```

만든 USD는 Isaac Sim GUI의 `File > Open`으로 열어 볼 수 있습니다.

## 현재 동작 확인 상태

| 단계 | 상태 |
|---|---|
| 3. 테스트 4개 | ✅ Isaac Sim 없이 실행해 모두 통과 확인 (다른 폴더에서 실행해도 통과) |
| 4. 하우스 씬 만들기 | ✅ 테스트에서 확인 (pxr 있을 때) |
| 5. `nova_carter_drive.py`, `formation_drive.py` | ⚠️ 아직 Isaac Sim에서 직접 실행해 보지 않음 |
| `robot_a_conveyor.py`의 Isaac 런타임 부분 | ⚠️ 아직 Isaac Sim에서 직접 실행해 보지 않음 |
| `isaac_harvest_demo.py` | ⚠️ 이전 씬 기준이라 현재 씬과 맞지 않음 |

Isaac Sim에서 처음 돌려 보고 문제가 생기면 `strawberry_sim/README.md`의 "다음 할 일"을 같이 확인하세요.

## 폴더 구성

| 경로 | 내용 |
|---|---|
| [`strawberry_sim/`](strawberry_sim/README.md) | 딸기 수확 시뮬레이터 코드 전체 |
| `Nova_carter.usd` | Nova Carter 참조용 USD (7 KB, 실제 모델은 인터넷 에셋을 참조). 위 코드에서는 쓰지 않음 |
| `hellow A 4.txt` | 처음 만든 확인용 파일 |
