# djshs2017 — 딸기 수확 시뮬레이터

Isaac Sim에서 딸기 고설재배 하우스를 자동으로 만들고, 수확 로봇(Nova Carter)과 적재 로봇(MiR250 A·B)이 통로를 주행하는 시뮬레이션입니다.
코드는 [`strawberry_sim/`](strawberry_sim/README.md)에 있습니다. 옵션·파일별 설명은 그 폴더의 README를 보세요.

이 문서는 **다른 사람 컴퓨터에서 처음부터 실행하는 순서**만 정리합니다.

## 준비물

| 하려는 것 | 필요한 것 |
|---|---|
| 테스트 실행·하우스 씬(USD) 만들기 | Python 3.12 가상환경 + `strawberry_sim/requirements.txt`, 또는 Isaac Sim Python |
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

아래 예제는 이 폴더에서 실행하는 형식입니다. 다른 폴더에서 스크립트의 전체 경로를 지정해 실행해도 됩니다. **상대 입력·출력 경로는 항상 `strawberry_sim` 코드 폴더 기준**이며, 절대경로와 외부 에셋 URL도 지원합니다. 기본 결과는 코드 폴더의 `out/`에 저장됩니다.

```bash
cd ws/src/djshs2017/strawberry_sim
```

일반 Python으로 테스트·USD 생성을 할 때는 이 폴더에서 환경을 준비합니다. 아래는 Linux/Bash 기준이며, 검증 환경은 Python 3.12.3, numpy 2.5.5, usd-core 26.11입니다.

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

Isaac Sim의 `python.sh`를 사용한다면 위 가상환경 설치는 생략합니다. Isaac Sim에 포함된 numpy/pxr를 사용하므로 해당 Python에 `requirements.txt`를 설치하지 않습니다. `.venv/`는 Git에 포함하지 않습니다.

## 3. 테스트 (Isaac Sim 없이)

코드가 제대로 받아졌는지 확인합니다. 각각 마지막에 `PASS`가 찍히고 오류 없이 끝나면 정상입니다.

```bash
python3 test_strawberry_sim.py
python3 test_d4_shapes.py
python3 test_scene_paths.py
python3 test_mir250.py
python3 test_robot_a_conveyor.py
python3 test_crate_fill_monitor.py
```

- usd-core(pxr)가 없으면 USD를 만드는 테스트는 `(pxr 없음 → ... 건너뜀)`이라고 나오고 넘어갑니다. 위 `requirements.txt`로 설치하면 USD 테스트도 실행할 수 있습니다.
- `test_d4_shapes.py`는 `Ran 7 tests ... OK`로 끝나면 정상입니다.
- `test_scene_paths.py`는 원래 복사본을 삭제하고 한글·공백 경로로 옮긴 코드/씬을 새 Python 프로세스에서 여는 검사까지 실행합니다.

## 4. 하우스 씬 만들기

처음 실행할 때는 작은 예제를 한 번에 준비할 수 있습니다. USD·GT·베드가 함께 생성되며, `--with-mir`는 동봉 URDF로 MiR250 USD도 만듭니다(ROS 불필요).

```bash
~/isaacsim/python.sh prepare_scene.py --with-mir
```

기본 출력은 `out/strawberry_house.usd`, `out/strawberry_house_gt.json`, `out/strawberry_house_beds/`입니다. 일반 Python 가상환경에서는 `python3 prepare_scene.py --with-mir`로 실행합니다. 주행 스크립트는 `--house`를 생략하면 이 하우스를 사용합니다.

하우스 옵션을 직접 지정할 때는 기존 생성기를 사용합니다.

```bash
~/isaacsim/python.sh build_scene.py --out out/house_dev.usd --x-range 0 10
```

- `out/house_dev.usd`(하우스)와 `out/house_dev_gt.json`(딸기 위치·수확 가능 여부)이 생깁니다.
- `--x-range 0 10`: 딸기 포기를 0~10 m 구간에만 심는 개발용 옵션입니다. 빼면 하우스 1동 전체(약 600 MB)를 만듭니다.
- Isaac Sim 없이 `pip install usd-core numpy`를 했다면 `~/isaacsim/python.sh` 대신 `python3`로 실행해도 됩니다.
- `out/`은 `.gitignore`에 들어 있어서 커밋되지 않습니다. 각자 컴퓨터에서 한 번 만들어야 합니다.

D4 형상 199개와 출처 문서는 `strawberry_sim/third_party/d4_profiles/`에 포함되어 있습니다. Git으로 이 폴더를 받으면 원본 ZIP을 다시 내려받거나 이전 컴퓨터의 Codex 작업 폴더를 복사할 필요 없이 사용할 수 있습니다. 프로파일은 코드 파일 위치를 기준으로 읽습니다.

생육에 따른 크기·중량·충돌체를 확인하는 작은 씬은 다음 명령으로 생성합니다.

```bash
# 가상환경 Python; Isaac Sim에서는 python3 대신 설치 폴더의 python.sh 사용
python3 build_scene.py --out out/d4_growth.usd --rows 1 --length 2 --shape-source d4 --fruit-mode growth --day 65 --physics all
```

기본 형상은 `d4`이며, 기존 무작위 형상은 `--shape-source procedural`로 선택합니다. `--fruit-mode growth --day N`은 날짜별 생육, 기본 `mature`는 성숙과/미숙과 혼합입니다. 밀도는 `--fruit-density`로 설정합니다. D4 파생 형상에는 원본의 비상업 조건이 적용됩니다. 자세한 내용은 [형상 출처](strawberry_sim/third_party/d4_profiles/SOURCE.md)를 보세요.

생성한 씬을 다른 곳으로 옮길 때는 `.usd`, `_gt.json`, `_beds/` 폴더를 함께 복사합니다. 원본 코드만 Git으로 공유할 경우에는 `out/` 없이 새 컴퓨터에서 다시 생성하면 됩니다.

USD 또는 GT가 없으면 주행 스크립트가 Isaac 앱 시작 전에 누락 파일을 알려줍니다. 저장소에 올라간 `house_dev_1m_02.usd`에는 대응 GT가 포함되어 있지 않으므로, 위 준비 명령으로 새 USD와 GT를 함께 만든 후 사용하세요.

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

### 저장한 주행 씬을 다른 PC로 이동

```bash
~/isaacsim/python.sh formation_drive.py --save out/share/formation.usd
# Nova Carter 단독 주행도 같은 방식
~/isaacsim/python.sh nova_carter_drive.py --save out/share/nova.usd
```

`--save`는 루트 USD와 함께 하우스·베드·로컬 로봇·텍스처를 재귀적으로 복사하고, 복사본 사이의 참조를 상대경로로 바꿉니다. GT와 파일 목록도 함께 저장합니다. 실행 중인 씬과 원본 에셋은 수정하지 않습니다.

예를 들어 `formation.usd`, `formation_assets/`, `formation_gt.json`, `formation_bundle.json`이 생깁니다. **`share/` 폴더 전체**를 옮기면 원래 저장 위치 없이 열 수 있습니다. 두 씬을 같은 폴더에 저장하면 각각의 동명 assets/GT/bundle 파일도 함께 보존하세요.

NVIDIA의 HTTP/Omniverse 에셋 URL은 변경하거나 다운로드하지 않습니다. 이런 외부 에셋은 대상 PC에서도 해당 서버에 접근할 수 있어야 합니다. 외부 URL 목록은 `_bundle.json`에서 확인할 수 있습니다.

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
| 3. 테스트 스크립트 6개 | D4 형상·생육·물리 속성 및 폴더 이동 테스트 포함. 실제 PhysX 실행은 별도 확인 필요 |
| 4. 하우스 씬 만들기 | ✅ 테스트에서 확인 (pxr 있을 때) |
| 5. `nova_carter_drive.py`, `formation_drive.py` | ⚠️ 아직 Isaac Sim에서 직접 실행해 보지 않음 |
| `robot_a_conveyor.py`의 Isaac 런타임 부분 | ⚠️ 아직 Isaac Sim에서 직접 실행해 보지 않음 |
| `isaac_harvest_demo.py` | ⚠️ 이전 씬 기준이라 현재 씬과 맞지 않음 |

Isaac Sim에서 처음 돌려 보고 문제가 생기면 `strawberry_sim/README.md`의 "다음 할 일"을 같이 확인하세요.

## 폴더 구성

| 경로 | 내용 |
|---|---|
| [`strawberry_sim/`](strawberry_sim/README.md) | 딸기 수확 시뮬레이터 코드 전체 |
| [`strawberry_crate/`](strawberry_crate/README.md) | 적재 판단: 손목 카메라 높이맵, 구역 선택·예약, 적재 확인 (ROS 2 패키지) |
| [`strawberry_crate_msgs/`](strawberry_crate_msgs/README.md) | 위 패키지의 메시지·서비스 정의 (임시) |
| [`strawberry_place/`](strawberry_place/README.md) | 팔 놓기 동작: 기구학, 도달 표, 충돌 검사, 놓기 경로·순서 |
| [`strawberry_transport/`](strawberry_transport/README.md) | 적재 로봇 운반 주행: 도로 지도, 경로 계획, 구간 예약, 길 따라가기 |
| [`docs/`](docs/README.md) | 작업 문서 (발표 자료, Isaac 확인 목록) |
| `strawberry_y_conveyor/` | 비어 있음. Y자 교환대 코드는 [`world/y_station/`](../../../world/y_station/README.md)으로 옮겼다 |

이 폴더 밖에 있는 우리 코드:

| 경로 | 내용 |
|---|---|
| [`world/y_station/`](../../../world/y_station/README.md) | Y자 상자 교환대(피벗 벨트), 덱 컨베이어, 도킹 제어, Isaac 구동 스크립트 |
| [`ros_ws/src/djshs2017/strawberry_sim/`](../../../ros_ws/src/djshs2017/strawberry_sim/README.md) | 이전 위치에 남아 있는 파일: `nova_carter_drive.py`, `isaac_harvest_demo.py`, 설계·생육 분석 문서, 그림 |

## Git에 올릴 때

저장소 루트(`cobot3`)에서 새 형상 모듈·JSON·출처 문서·설치 목록까지 함께 추가합니다.

```bash
git add ws/src/djshs2017/README.md ws/src/djshs2017/strawberry_sim
git status --short
```

`third_party/d4_profiles/profiles.json`, `SOURCE.md`, `shape_library.py`, `test_d4_shapes.py`, `requirements.txt`가 포함되어 있어야 합니다. `.venv/`, `out/`, 원본 D4 ZIP은 올릴 필요가 없습니다. 변경 목록을 확인한 뒤 평소 방식으로 commit/push합니다.

## 적재 관련 패키지

| 폴더 | 내용 | 테스트 |
|---|---|---|
| [`strawberry_crate/`](strawberry_crate/README.md) | 손목 카메라 높이맵, 구역 선택(채움 비율), 구역 예약 장부, 적재 확인 | `cd strawberry_crate && python3 -m pytest test -q --ignore=test/test_launch_plan.py` |
| [`strawberry_place/`](strawberry_place/README.md) | 팔 기구학, 도달 표, 충돌 검사, 촬영 자세·놓기 경로, 놓기 순서 제어 | `cd strawberry_place && python3 -m pytest test -q` |
| [`strawberry_transport/`](strawberry_transport/README.md) | 도로 지도, A\* 경로 계획, 구간 예약, 길 따라가기, 운반 주행 제어 | `cd strawberry_transport && for t in test/test_*.py; do python3 $t; done` |
| [`world/y_station/`](../../../world/y_station/README.md) | Y자 상자 교환대, 덱 컨베이어, 도킹 제어 | `cd ../../../world/y_station && python3 test_y_station.py` |

`strawberry_crate`·`strawberry_place`·`strawberry_transport`는 기능마다 `python3 test/test_<기능>.py`로 따로 돌릴 수 있다 (ROS·Isaac 불필요).
