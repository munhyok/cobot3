# y_station — Y자 상자 교환대 (피벗 벨트)

통로 끝에 고정된 Y자 컨베이어. 적재 로봇이 줄기 끝에 도킹하면 **찬 상자를 받아 가지 A 에 쌓고, 가지 B 의 빈 상자를 로봇에 올려 준다.**
듀얼 컨베이어(상단 모듈 URDF 를 구하지 못함) 대신 쓰는 구조이며, 벨트는 URDF 없이 NVIDIA 컨베이어 에셋 + 표면 속도로 만든다.

> **처음 받았다면**: 장면을 만들기 전에 NVIDIA 벨트 에셋을 한 번 만들어야 한다 → [NVIDIA 벨트](#nvidia-벨트-2026-12-15)

![교환 1회 (위에서 본 모습)](docs_img/y_station_topview.png)

움직이는 모습: [docs_img/y_station_exchange.gif](docs_img/y_station_exchange.gif) (순수 numpy 모델로 그린 것. Isaac Sim 화면이 아니다. `python3 plot_y_station.py` 로 다시 만든다)

- 분기는 **피벗 벨트**(턴테이블 위의 0.625 m 직선 벨트)가 한다. 상자를 피벗 가운데에 세우고 → 벨트를 멈춘 채 피벗을 ±30° 돌리고 → 다시 벨트를 돌려 가지로 보낸다. 식품·포장 라인의 1→2 분배에 쓰는 방식이다.
- 상자는 농장 공통 수확상자(화성 멀티박스 525 × 330 × 80, 팀 모델 `world/box/`와 같은 바깥 치수)다. 긴 변이 벨트 진행 방향이고, 로봇 위에는 세로(긴 변이 로봇 길이 방향)로 실린다. 벽이 기운 모양은 무시하고 직육면체로 다룬다.
- 상자는 언제나 직선 벨트 위에 있고 벨트 방향과 나란하다. 모든 벨트 폭은 0.37 m (상자 330 + 양쪽 20).
- 벨트와 벨트 사이를 상자가 건너는 길이는 0.092 m 로, 허용값(벨트에 닿는 바닥 길이 455 의 1/3 = 0.152 m)보다 짧다.
- 상자 모양은 팀 USD 를 참조만 하고, 강체·질량과 충돌체 15조각(바닥, 기운 벽, 테두리, 손잡이 막대, 경첩 클립)은 `crate_asset.py` 가 만든다. 팀 USD 가 없으면 충돌 조각을 보이게 해서 대신한다.
- 가이드·스토퍼 높이는 85 mm 다. 가이드는 상자의 경첩 클립 끝(폭 330)을, 스토퍼는 손잡이 막대 끝(길이 525)을 받는다.
- 적재 로봇은 MiR250(팀 URDF USD, `--mir box` 면 치수만 맞춘 상자) 위에 덱 컨베이어 모듈(`mir_deck_conveyor.py`)을 올린 것이다. 벨트 윗면 0.50 m = MiR 윗면 0.30 + 모듈 0.20. 상자는 덱 가운데에 서고 덱 벨트에 잠긴다.
- **덱 모듈은 MiR250 차체에 붙어 같이 움직인다** (2026-12-14). 모듈(프레임·가이드·스토퍼)과 덱 벨트는 동적 강체 2개이고, 각각 고정 관절(`/World/Robot/Mount`, `DeckMount`)로 MiR250 `base_link` 에 붙는다. M0609 를 Nova Carter 에 올린 것과 같은 방식이다 (차체 아래에 넣지 않고 형제 prim + 고정 관절). 아래 "적재 로봇 주행" 참고.
- 피벗은 가운데(P)를 축으로 돈다. 회전 원(반경 0.386 m) 밖 8 mm 에서 고정 구조물이 시작하고, 벨트 끝과 원 사이는 데드플레이트로 메운다.
- 기본 크기: 깊이 3.08 m × 폭 2.26 m, 벨트 높이 0.50 m, 찬 상자 자리 2, 빈 상자 자리 3, 교환 1회 약 31.5 초 (numpy 모델, 0.25 m/s, 피벗 20°/s).
- ROS 통신은 아직 없다 (2차). `ExchangeController` 가 그대로 `conveyor_controller.py` 의 `ControlConveyor` 액션 서버 로직이 되고, `docking.DockingController` 가 `docking_controller.py` 로직이 된다.

## 적재 로봇 주행 (2026-12-14)

```bash
~/isaacsim/python.sh isaac_y_station_demo.py --build --drive 1.0            # 1 m 후진 → 도킹 → 교환 → 빈 상자 싣고 후진
~/isaacsim/python.sh isaac_y_station_demo.py --drive 1.0 --cycles 2 --headless
~/isaacsim/python.sh isaac_y_station_demo.py --usd ../1m_test_v2_ystation.usd --drive 1.0
```

- 도킹은 `docking.py` 의 `DockingController` 가 한다 (flowchart LE10 ~ LE15): 접근 → 정지 → 오차 판정(±3 mm, ±0.5°) → 벗어나면 0.3 m 물러났다 다시 접근, 3회를 다 쓰면 `DOCKING_FAILED`. 도킹에 실패하면 교환을 시작하지 않는다.
- 입력은 도킹 오차(교환대 좌표에서 본 로봇 덱 좌표계)와 로봇 속도, 출력은 (v, w) 뿐이다. ROS 로 옮기면 TF · odom · cmd_vel 이 된다.
- `--drive` 는 교환대 축을 따라 앞뒤로만 한다 (`docking.line_cmd`). 온실 통로 → 교환대 주행은 `--route X Y YAW` 로 한다: `ws/src/djshs2017/strawberry_transport` 가 도로 지도에서 경로를 짜고 접근점까지 온 뒤 같은 도킹 → 교환으로 이어진다 (그 패키지의 README 참고, 12-14 팀 월드에서 통로2 → 교환대 51.1 s + 도킹 + 교환 완료).
- 교환이 끝나면 통로로 돌아간다 (`--no-return` 으로 끔): 출발 전 확인 → 후진으로 도킹 해제 → 복귀 자리까지 주행. `--harvester X Y [YAW]` 를 주면 수확 로봇 모델(`world/robot/novacarter_m0609_mounted.usd`)을 그 자리에 세우고, 그 로봇의 실제 좌표 옆 자리로 돌아온다. 12-14 실측: 가는 길 50.8 s → 도킹 7.0 s → 교환 29.5 s → 복귀 57.5 s, 복귀 자리 오차 2.7 mm.

  ```bash
  ~/isaacsim/python.sh isaac_y_station_demo.py --usd ../1m_test_v2_ystation.usd --route 1.0 -0.06 0 --harvester 0 -0.06
  ```

### 전체 흐름: 수확 → 적재 → 이동 → 교환 → 복귀 (2026-12-14)

```bash
cd ws/src/djshs2017/strawberry_sim
~/isaacsim/python.sh full_cycle_demo.py            # = isaac_y_station_demo.py --usd ../1m_test_v2_ystation.usd --harvester 0 -0.06 --harvest 3
```

`--harvest N` 을 주면 출발 전에 수확 로봇 팔이 딸기 N개를 잘라 적재 로봇의 상자에 놓고, 복귀한 뒤 새 빈 상자에 `--harvest-after M` (기본 1) 개를 더 놓는다.

- 수확·놓기는 `strawberry_place/isaac/place_isaac.py` (놓기 시험 `place_demo.py` 에서 떼어 낸 부품) 를 그대로 쓴다. 딸기는 문혁 지그다 (베드의 식물에서 따는 것이 아니다).
- 적재 로봇은 수확 로봇을 **마주 보고** 5 cm 앞에 선다 (덱의 열린 끝이 수확 로봇 쪽). 그래서 통로를 후진으로 나가고 전진으로 들어온다.
- 수확 로봇 차체는 세워 둔다 (키네마틱). 팔은 월드에 묶은 고정 베이스 팔이다 (놓기 시험과 같은 물리). 상자는 잠금 관절로 덱에 물린 동적 강체다.
- 터미널의 `[harvest]`, `[berries]`, `[전체]` 줄로 결과를 본다. 종료 코드는 `app.close()` 때문에 남지 않는다.

headless 실측 (12-14):

| 단계 | 결과 |
|---|---|
| 수확·적재 | 3개 절단 성공, 2/3개가 상자 안 (구역 3, 8). 셋째는 상자 밖 바닥에 떨어짐. 50.1 s (아래 수정 전) |
| 이동 | 후진으로 통로를 나가 52.2 s 에 접근점, 오차 4.6 mm. 상자 안 딸기 2/2 유지 |
| 도킹·교환 | 재도킹 0회, 교환 29.5 s. 교환대 가지 A 의 상자 안 딸기 2/2 유지 |
| 복귀 | 59.1 s, 자리 오차 3.3 mm, 두 차체 사이 틈 53 mm |
| 복귀 뒤 새 상자 | 절단 성공, 0/1개 (상자 밖에 떨어짐) |

- 상자에 들어간 딸기는 주행·회전·벨트 이송·피벗 회전 동안 하나도 빠지지 않았다.
- **놓치던 딸기 (2026-12-14 해결)**: 자른 뒤 촬영 자세로 가다 손가락이 지그의 가지 막대와 베드 거터를 쳐서 딸기가 빠졌다. 막대는 없애고(`hide_anchor`), 이동 경로는 식물 쪽 금지 영역을 피해 1번 관절을 먼저 돌리도록 고쳤다 (`strawberry_place` README). 수정 뒤 `--harvest 4 --harvest-after 2`: 출발 전 4/4, 교환 뒤 4/4 유지, 복귀 뒤 2/2 → `[전체] 성공`.
- **딸 수 있는 만큼 따기 (2026-12-14)**: `--harvest all` (`full_cycle_demo.py` 의 기본값). 베드를 따라 7 cm 간격 15곳(`--harvest-row`)을 미리 살펴 수확 자세와 자른 뒤 길이 되는 자리에만 딸기를 달고 전부 딴다. 출발 조건은 "딸 딸기를 다 땀" 또는 "상자 가득 참"(상자 장부 FULL). 닿는 딸기의 1/3 은 복귀 뒤 새 상자용으로 남긴다(`--harvest-after`). 결과: 닿는 곳 10/15 (팔 뒤쪽 x ≤ −0.21 m 5곳은 식물 쪽 금지 영역에 걸려 제외), 출발 전 7/7 (111.8 s), 교환 뒤 7/7 유지, 복귀 뒤 3/3 → `[전체] 성공`. ⚠ "상자 가득 참" 으로 출발하는 분기는 실행으로 확인하지 못했다 (채움 비율 0.040).
- **적재 로봇 2대 교대 (2026-12-14)**: `--loaders 2` (`full_cycle_demo.py --loaders 2`). 둘째 MiR250(`/World/RobotB`)과 상자 `full_1` 을 이 실행에서만 장면에 넣는다. A 는 수확 로봇 앞, B 는 뒤에 서고 둘 다 덱의 열린 끝이 수확 로봇을 향한다 (후진으로 나가 A 는 동쪽 E2, B 는 서쪽 W2 로). 순서: A 상자에 놓기 → A 출발, 그동안 B 상자에 놓기 → A 복귀하면 B 출발, 그동안 A 의 새 상자에 놓기 → B 복귀. 주행·도킹·교환·복귀는 물리 한 칸마다 한 걸음씩 도는 임무(`trip`, 제너레이터)라 팔과 동시에 움직인다. 임무는 한 번에 한 대만 돈다 (교환대 1곳). 복귀 정지점 id 는 로봇마다 다르다 (`G.loader_A`, `G.loader_B` — 같으면 서 있는 로봇의 예약 때문에 `TRAFFIC_CONFLICT`). 결과: A 4/4 → B 3/3 → A 새 상자 3/3, 교환대까지 4/4 · 3/3 유지, A 왕복 52.2 + 59.1 s, B 왕복 37.4 + 44.6 s, 복귀 자리 오차 3.3 / 3.7 mm, 도킹 재시도 0회, 팔 ↔ 차체 접촉 없음 → `[전체] 성공`. 달리는 로봇의 기록은 줄 앞에 `<A>` · `<B>` 가 붙는다. ⚠ 가지 A 에 찬 상자가 2개까지라 교환은 2번이 한도다.
- **4베드 5 m 하우스 (2026-12-15)**: `full_cycle_demo.py --scene 4bed [--loaders 2]`. 장면 = `world/longbed_4bed_ystation.usd`,
  도로 지도 = `strawberry_transport/config/roads_longbed_4bed.yaml`. 둘 다 `strawberry_sim/build_longbed.py` 가 만든다
  (기준 = 문혁님 통합 월드 베이스. 자세한 것은 `strawberry_sim/README.md`). 수확 로봇은 통합 구역 aisle1_z3 정지점 (2.117, 1.92) 에서 동쪽을 본다.
  12-14 에 태원님 장면 위에 직접 얹었던 장면·손으로 쓴 지도는 이것으로 바꿨다.
  - 결과 (headless, 2대, 무광 블랙): 딸 수 있는 줄기 11/15 (못 따는 4곳은 줄기 x −0.28 ~ −0.49, 손끝이 모종에 2 ~ 10 mm 까지 닿음),
    수확·적재 A 5/5 → B 3/3 → A(새 상자) 3/3, 교환 뒤 상자 안 5/5 · 3/3, 교환대 가는 길 A 89.6 s · B 40.3 s,
    복귀 A 94.9 s · B 45.6 s, 중심선에서 최대 4.8 mm, 통로 옆 여유 201 mm → `[전체] 성공`.
  - 가는 길과 복귀 모두 수확 로봇이 통로를 막고 있으면 기다리지 않고 바로 돌아간다 (`detour_patience_s=0`. 서 있는 수확 로봇은 비켜 주지 않는다).
  - 그림: `docs_img/longbed_4bed_top.png` (위에서, 검정 = 수확 로봇 길, 파랑 = 적재 로봇만 쓰는 길, 노랑 = 수확 구역), `docs_img/longbed_4bed_persp.png`.
- **겉모습 테마 (2026-12-14)**: `--style matte-black` — 팔·MiR250·Nova Carter 를 무광 블랙으로, 덱 컨베이어 틀·가이드는 알루미늄 은색, 칼날은 금색, 팔 어깨·손목 끝과 적재 로봇 A 의 덱 입구 가이드는 주황, B 는 청록 (`robot_style.py`). 이 실행에서만 재질을 덮어쓰고 모델 파일은 그대로다. 벨트(교환대 + 로봇 덱)는 검은 고무에 얕은 가로줄 (기존 벨트일 때). 손목 카메라·패드·스토퍼·상자·딸기는 그대로 둔다. `--shot PNG` 는 준비된 장면을 그림으로 저장하고 끝낸다 (`--shot-eye` 로 카메라). 테마를 켠 채 전체 흐름(1대)이 같은 숫자로 통과한다. 예: `docs_img/style_matte_black.png`, `docs_img/style_matte_black_station.png`
- `--harvest-debug`: 팔이 딸기를 옮기는 동안 팔·딸기가 닿은 것을 `[touch]` 줄로 찍는다 (원인 찾기용).
- 상자가 '가득 참' 이 되어 출발하는 것이 아니라 정한 개수를 놓으면 출발한다.

  `--route` 를 빼고 `--harvester 0 -0.06` 만 주면 두 로봇이 붙은 대형(차체 사이 틈 `--formation-gap`, 기본 0.10 m)에서 출발해 같은 자리로 돌아온다.

Isaac Sim 5.1 headless 실측 (12-14, 525 × 330 상자):

| 장면 | 도킹 오차 (x, y, yaw) | 재도킹 | 교환 | 주행 중 상자 ↔ 덱, 모듈 ↔ 차체 |
|---|---|---|---|---|
| 단독 씬 1회차 | −0.4 mm, +0.5 mm, −0.02° | 0 | 29.5 s, 로봇 위 상자 x −1.5 mm | 0.01 mm 이하, 0.00 mm |
| 단독 씬 2회차 | −0.4 mm, +0.3 mm, −0.05° | 0 | 27.2 s, x −1.3 mm | 같음 |
| 팀 월드 (`1m_test_v2_ystation.usd`) | −0.6 mm, −0.1 mm, −0.01° | 0 | 29.5 s, x −1.2 mm | 같음 |

연결하면서 알게 된 것 (Isaac Sim 5.1 실측):

1. **표면 속도는 동적 강체에서도 먹는다.** 키네마틱과 똑같이 0.25 m/s 명령 → 상자 0.250 m/s.
2. **articulation 링크에 건 표면 속도는 방향이 반대다.** 명령 +0.25 → 상자 −0.250 m/s. 덱 벨트가 MiR250 articulation 의 링크라서, 벨트 정보의 `sv_sign = −1` (`mir_deck_conveyor.DECK_SV_SIGN`) 을 속도에 곱해 넣는다. 교환 2회(상자 3개)에서 방향이 일정했다.
3. 덱 벨트 관절을 articulation 밖 관절로 두면 이 장면에서 상자가 움직이지 않았다 → 쓰지 않는다.
4. **MiR250 구동 바퀴 충돌체가 원통이면 주행이 되지 않는다.** 두 바퀴에 같은 속도를 줘도 1 s 에 12° 돌고, 바퀴를 세운 뒤에도 0.14 m/s 로 흘러간다 (차체만 둔 장면에서도 같다). `strawberry_sim/mir250_asset.py` 에서 구동 바퀴 충돌체도 구로 바꿨다 (`DriveConfig.drive_sphere`). `assets/mir250.usd` 를 다시 만들었다.
5. 잠금 관절(덱 벨트 ↔ 상자)은 articulation 밖 관절이어야 한다. 아니면 상자까지 articulation 링크가 된다.

## 예전 분기 패드가 직진했던 이유

예전에는 분기 패드의 `physxSurfaceVelocity:surfaceAngularVelocity` 로 상자를 원호로 돌렸다. 이 속성의 단위는 **deg/s** 인데 rad/s 값(0.25)을 넣어서 각속도가 1/57 이 됐고, 상자는 돌지 않고 직진해 쐐기에 부딪혔다. 지금은 각속도 속성을 쓰지 않는다. 피벗은 키네마틱 강체의 자세(`xformOp:rotateZ`)를 직접 바꾸고, 표면 속도는 선속도만 쓴다.

## 실행

```bash
cd world/y_station

# 1) 단독 검증 (numpy 만)
python3 test_y_station.py
python3 test_y_station.py test_interlock            # 이름에 이 글자가 들어간 테스트만
~/isaacsim/python.sh test_y_station.py --isaac      # USD 테스트까지 (pxr 는 Isaac 앱이 켜져야 import 된다)

# 2) Isaac Sim 에서 교환 구동 (씬이 없으면 자동으로 만든다. --build 는 다시 만들기)
~/isaacsim/python.sh isaac_y_station_demo.py --build              # 표면 속도(물리)
~/isaacsim/python.sh isaac_y_station_demo.py --cycles 2           # 2회 연속
~/isaacsim/python.sh isaac_y_station_demo.py --mode scripted      # 상자를 직접 옮김 (흐름 확인용)
~/isaacsim/python.sh isaac_y_station_demo.py --headless           # 화면 없이 물리만 (결과는 터미널 출력)

# 3) USD 만 생성 (usd-core 가 설치된 파이썬에서. 없으면 아래 'NVIDIA 벨트' 의 PYTHONPATH 방법)
python3 y_station_usd.py --out out/y_station.usd                  # --dock X Y Z --dock-yaw DEG --angle 30 --n-empty 3
```

## NVIDIA 벨트 (2026-12-15)

로봇 덱 벨트와 교환대 벨트 5개는 NVIDIA `ConveyorBelt_A06` 의 겉모습과 충돌체를 쓴다 (`nvidia_conveyor.py`). 장면을 새로 만들 때의 기본값이다.

### 처음 한 번: 에셋 만들기

**에셋 파일은 저장소에 없다** (NVIDIA 에셋은 라이선스가 재배포를 제한한다. `assets/nvidia_conveyor/` 를 커밋하지 않는다).
각자 NVIDIA 서버에서 원본(약 19 MB)을 받아 만든다. 없는 채로 장면을 만들면 `FileNotFoundError: ... deck_belt_a06.usd 가 없다` 로 멈춘다.

```bash
cd world/y_station

# 1) 원본 받기 (out/ 은 git 에서 제외된다)
URL=https://omniverse-content-production.s3-us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac/Props/Conveyors
for f in ConveyorBelt_A06.usd Textures/T_ConveyorBelt_A01_Belt_{Albedo,Normal,ORM}.png; do
  curl -f --create-dirs -o out/nv_a06/$f $URL/$f
done

# 2) 변환 → assets/nvidia_conveyor/ (ISAAC = Isaac Sim 5.1 설치 폴더)
ISAAC=~/isaacsim
LIBS=$(ls -d $ISAAC/extscache/omni.usd.libs-* | head -1)
PYTHONPATH=$LIBS LD_LIBRARY_PATH=$LIBS/bin $ISAAC/python.sh nvidia_conveyor.py --src out/nv_a06/ConveyorBelt_A06.usd
```

끝나면 `assets/nvidia_conveyor/` 에 `deck_belt_a06.usd`, `deck_belt_a06_collision.usd`, `textures/` (그림 3장)가 생긴다.

### 쓰기

```bash
# 교환대 장면을 다시 만들어 교환 (예전에 만든 out/y_station.usd 가 있으면 --build 를 줘야 새 벨트로 바뀐다)
~/isaacsim/python.sh isaac_y_station_demo.py --build

# 장면 파일만 만들기 (ISAAC, LIBS 는 위와 같다)
PYTHONPATH=$LIBS LD_LIBRARY_PATH=$LIBS/bin $ISAAC/python.sh y_station_usd.py --out out/y_station.usd

# 기존 자체 제작 벨트로 만들기 (비교용, 에셋이 없어도 된다)
PYTHONPATH=$LIBS LD_LIBRARY_PATH=$LIBS/bin $ISAAC/python.sh y_station_usd.py --out out/y_station_legacy.usd \
    --deck legacy --station legacy --belt-physics legacy
```

- `build_into_world`·`build_demo_stage`·`build_robot` 을 부르는 코드(`build_longbed.py`, `place_isaac.py`, `integration_v2/tools/build_mir250_world.py`, 데모의 `--loaders 2`)도 같은 기본값을 쓴다 → **이 코드들도 에셋이 필요하다.**
- 이미 저장된 장면 파일(`1m_test_v2_ystation.usd`, `longbed_4bed_ystation.usd` 등)은 다시 만들 때까지 기존 벨트이고, 에셋 없이 열린다.

### 기존 벨트와 다른 점

| | 기존 (`legacy`) | NVIDIA (`nvidia`, 기본) |
|---|---|---|
| 벨트 충돌체 | 벨트마다 상자 하나 (`Surface`) | 에셋마다 볼록 충돌체 하나. 가지 A·가지 B 저장 벨트는 에셋 2개이고 **합치지 않는다** (이음매의 실제 충돌을 보려는 것). `Surface` 충돌은 끈다 |
| 마찰 | 정지 1.0 / 운동 0.9, 상자와 평균 | 0.9 / 0.9, 상자와 비교해 큰 값 (원본 `ConveyorBelt_Mat`) |
| 옆 프레임·밑판 | 충돌체 없음 | 있음. 교환대 고정 프레임은 `meshSimplification`, 덱과 피벗은 조각마다 볼록 충돌체 |
| 겉모습 | 벨트 + 가로줄 (벨트가 돌면 흐른다) | A06 벨트·옆 프레임·밑판. 가로줄이 없어 벨트가 돌아도 무늬는 멈춰 보인다 |

- 그대로인 것: 벨트 속도 제어(표면 속도. 원본 A06 에는 구동 설정이 없다), 강체 종류, 질량, 관절, 가이드·스토퍼·데드플레이트·잠금, MiR250 차체. 벨트를 움직이는 코드는 고칠 것이 없다.
- 크기: A06 원본(벨트 2.00 × 0.90 m)을 벨트마다 맞춰 줄인다 (덱은 길이 0.400배, 폭 0.407배). 벨트·옆 프레임·밑판만 쓰고 원본 다리·볼트는 뺐다. 에셋 하나가 약 4.2만 면이다.
- 벨트 끝은 원본처럼 둥글어서 이음매와 벨트 사이에 얕은 골이 있다.
- 프레임 충돌체는 벨트 강체에 넣지 않는다 (넣으면 프레임 면에도 벨트 속도가 걸린다). 피벗 프레임의 강체는 `Visual/pivot` 이다. **피벗을 돌릴 때는 `Belts/pivot` 과 `Visual/pivot` 에 같은 `rotateZ` 를 넣는다** (데모와 `integration_v2` 는 이미 그렇게 한다).

### 확인한 것 (Isaac Sim 5.1 GUI, 2026-12-15)

- 벨트 하나 위에서 상자 오가기 20초: 상자 속도 ÷ 벨트 속도 0.998 ~ 1.000, 높이 흔들림 0.2 mm 아래 (에셋 8개 모두).
- 벨트 사이를 0.12 m 로 벌린 시험 배치에서 교환 1회: 31.7초에 완료, 높이 변화 0.15 mm 아래, 기울기 0.05°, 걸림 없음.
- ⚠ 위 시험 뒤 피벗 프레임의 강체를 `Visual/pivot` 으로 옮겼다. 그 뒤의 교환과, NVIDIA 벨트로 만든 팀 월드·통합 장면은 아직 Isaac 에서 돌려 보지 않았다.

## 팀 월드에 올리기

`world/1m_test_v2_ystation.usd` = `1m_test_v2.usd`(하위 레이어, 원본 그대로) + 교환대. 온실 서쪽 입구 바깥에 바닥판을 깔고 그 위에 놓았다.

```bash
cd world/y_station
# 다시 만들기 (pxr 필요). 원본 월드는 읽기만 한다
python3 y_station_usd.py --into ../1m_test_v2.usd --out ../1m_test_v2_ystation.usd \
    --dock -4.8 1.5 0 --dock-yaw -90 --pad -6.5 -3.5 -3.0 3.5
# 그 월드에서 교환 구동
~/isaacsim/python.sh isaac_y_station_demo.py --usd ../1m_test_v2_ystation.usd
```

| 항목 | 값 (월드 좌표) |
|---|---|
| 바닥판 `/World/YStationPad` | x −6.5 ~ −3.0, y −3.5 ~ 3.5, 윗면 z = 0 (온실 바닥과 같은 높이, 두께 20 mm) |
| 도킹 지점 | (−4.8, 1.5, 0), yaw −90° → 적재 로봇은 북쪽에서 남쪽(−Y)을 보고 들어온다 |
| 교환대 범위 | x −5.80 ~ −3.46, y −1.61 ~ 1.5. 가지 A(찬 상자)가 바깥쪽(−X), 가지 B(빈 상자)가 온실 쪽 |

- 물리 씬·조명·바닥은 월드 것을 쓴다. 재질은 `/World/YStationLooks`, MiR250 USD 는 `assets/mir250.usd` (git 에 올린다. `out/` 은 안 올라간다).
- `1m_test_v2_ystation_info.json` 이 같이 나온다 (데모가 읽는다). 옮길 때는 `1m_test_v2.usd`, `box/`, `y_station/assets/` 와의 상대 위치를 유지한다.
- 다른 월드(`1m_test.usd` 등)는 이랑 배치가 달라 `--dock`·`--pad` 를 다시 잡아야 한다. Nav2 지도에는 아직 교환대가 없다.

## 파일

| 파일 | 역할 | 검증 |
|---|---|---|
| `y_station_layout.py` | 치수·벨트·피벗·가이드·데드플레이트·대기 위치 (`YStationConfig` 만 바꾸면 전체가 따라 바뀜) | ✅ 테스트 |
| `y_station_sim.py` | 인계 제어 `ExchangeController`, 상위 조정 `TransferCoordinator`, Isaac 없이 돌려 보는 `BeltFieldSim` | ✅ 테스트 |
| `y_station_usd.py` | USD 생성 (교환대, 피벗, 재질·가로줄·드럼·턴테이블 받침, 로봇 자리표시자, 상자, 잠금 관절) + `_info.json` | ✅ Isaac Sim 5.1 에서 생성·구조 확인 |
| `isaac_y_station_demo.py` | Isaac Sim 구동 스크립트 (`--drive` = 로봇 주행·도킹 포함) | ✅ Isaac Sim 5.1 headless: surface 2회 연속, `--drive` 2회 연속, scripted 1회 완료 (12-14) |
| `crate_asset.py` | 팀 수확상자 감싸기: 치수(`box.json`), 충돌 조각, 강체·질량, 모양 참조 | ✅ 테스트 (USD 는 pxr 로 확인, Isaac 물리는 확인 전) |
| `mir_deck_conveyor.py` | MiR250 위 덱 컨베이어 모듈: 차체 맞춤 확인, 프레임 조각, 로봇 USD(모듈·덱 벨트를 `base_link` 에 고정 관절로 연결), 덱 좌표계, 잠금 기준점 | ✅ 테스트 + Isaac Sim 5.1 headless 주행 |
| `nvidia_conveyor.py` | NVIDIA A06 원본 → 경량 에셋 만들기, 덱·교환대 벨트의 겉모습과 벨트 물리 붙이기 (기존 ↔ NVIDIA) | ✅ Isaac Sim 5.1 GUI (위 '확인한 것') |
| `docking.py` | 도킹 제어 `DockingController` (접근·정지·판정·재도킹), 도킹 오차 계산, Isaac 없이 돌려 보는 `DiffDriveModel` | ✅ 테스트 + Isaac Sim 5.1 headless |
| `test_y_station.py` | 검증 23개 (형상 3, 상자·모듈·도킹 7, 순서 6, 고장 3, 다른 치수 1, 제어 주기 1, USD 2: 단독 씬·팀 월드 합치기) | numpy 21개 통과. USD 2개(pxr 필요) 중 `test_usd_scene` 은 기존 벨트의 가로줄을 검사하므로 NVIDIA 기본값에서는 실패한다 |
| `plot_y_station.py` | `docs_img` 의 그림·GIF 생성 | 실행 확인 |
| `assets/nvidia_conveyor/` | NVIDIA 벨트 에셋. **git 에 없다**, 각자 만든다 ('NVIDIA 벨트' 참고) | |
| `assets/mir250.usd` | 교환대 씬이 불러 쓰는 MiR250 로봇 USD (`strawberry_sim/mir250_asset.py` 로 만든 것) | |
| `docs_img/` | 위에서 본 그림 `y_station_topview.png`, 교환 1회 GIF `y_station_exchange.gif` | |
| `out/` | 생성 결과 (`y_station.usd`, `y_station_info.json` 등). `.gitignore` 로 git 에서 제외 | |

## flowchart 와의 대응

기준: `docs/flowchart/strawberry_robot_flowchart_main_1.md` 4.4 (상자 교환), 5.5.4 (듀얼 컨베이어·잠금 제어), `ConveyorStatus.msg`, `ControlConveyor.action`.

| flowchart | 이 패키지 |
|---|---|
| LE16 `ControlConveyor.action` `UNLOAD_FULL → LOAD_EMPTY` | `ExchangeController.send_goal(Op, crate_id, command_id, timeout_sec)`. 수락은 완료가 아니고, 끝나면 `result`(success, error_code, final_status) |
| "상위 조정기는 UNLOAD_FULL 의 센서 완료 후 LOAD_EMPTY 요청" | `TransferCoordinator` (찬 상자 수신 + 로봇 측 부재를 본 뒤 요청) |
| `ConveyorStatus.msg` 필드, `transfer_phase` 6종 | `ConveyorStatus`, `Phase` (`IDLE / UNLOADING / FULL_RECEIVED / LOADING_EMPTY / EMPTY_LOCKED / FAULT`) |
| 5.5.4 찬 상자 배출 (OUT / IN, 잠금 해제) | `UNLOCK → OUT_TO_PIVOT → PIVOT_TO_A → OUT_TO_A` |
| 5.5.4 찬 상자 수신 확인 (정지 / 정지, 로봇 측 부재 + 스테이션 수신 + ID) | `VERIFY_FULL` → `FULL_RECEIVED` |
| 5.5.4 빈 상자 수령 (IN / OUT, 예약된 빈 상자 ID, 앞 단계 완료) | `PIVOT_TO_B → IN_TO_PIVOT → PIVOT_TO_STEM → IN_TO_ROBOT → SEATING` |
| LE20 / 5.5.4 고정·종료 (빈 상자 존재, 잠금, 벨트 정지) | `VERIFY_LOCK` → `EMPTY_LOCKED` |
| LE9 빈 상자 없으면 찬 상자를 먼저 배출하지 않음 | `EMPTY_CRATE_NONE` 으로 Goal 거절, 찬 상자는 잠긴 채 |
| LE17~LE19 잼 복구 최대 1회, 역회전 최대 1초, 기본 비활성 | `RECOVER_ONCE` (`recover_enabled=False`, `recover_reverse_s=1.0`). 역회전 뒤 멈춘 단계부터 이어서 끝낸다 |
| `CONVEYOR_JAM`, `CRATE_LOCK_FAILED`: 양측 벨트 정지, 부분 인계 보존 | 단계 시간 초과·수신 확인 실패 / 정위치 오차·잠금 확인 실패 → `FAULT`, 벨트·피벗 정지, 잠금 상태 유지 |
| "명령 0 만으로 정지를 대체하지 않음" | `stopped` = 명령 0 이 0.15 초 지났고 상자 속도도 0.01 m/s 미만 |
| 같은 `command_id` 의 끝낸 명령은 재실행하지 않음 | 저장된 결과를 그대로 돌려준다 |

피벗 때문에 더한 인터록: 피벗은 벨트가 멈추고 상자가 피벗 가운데(±30 mm)에 섰거나 피벗이 비었을 때만 돈다. 피벗이 도는 동안 모든 벨트 정지.

`REFILL`(가지 B 의 다음 빈 상자를 공급 위치로 당김)은 `EMPTY_LOCKED` 결과를 낸 뒤 스테이션이 혼자 한다. 인계 경계 밖이라 로봇은 기다리지 않고 떠나도 된다.

### flowchart 에 없어서 팀 확인이 필요한 것

1. `GOAL_REJECTED`: 상자 ID 불일치, 순서 위반(수신 확인 전 `LOAD_EMPTY`), 실행 중 새 Goal, 복구 불가에 쓴 오류 코드. flowchart 오류 표에 없다.
2. 찬 상자 놓을 자리가 없을 때 `WAIT_STATION` 을 썼다. flowchart 에서는 스테이션 예약(`station_manager.py`)이 먼저 걸러 주는 상황이다.
3. `ConveyorStatus` 에 피벗 각도·정위치 신호가 없다. 지금은 `step(..., pivot_yaw_deg)` 로 따로 받는다. 메시지에 넣을지, 스테이션 내부 신호로 둘지 정해야 한다.
4. flowchart 는 로봇 측 / 스테이션 측 벨트 2개를 가정한다. 여기서는 스테이션 측이 줄기·피벗·가지 벨트 5개로 나뉘지만 `ControlConveyor` 서버 안에서만 다룬다.

## 남은 문제: 로봇 위 상자를 정확한 위치에 두기

지금 형태에 들어 있는 것 (기계적 기준):
- **X**: 덱 벨트가 상자를 스토퍼(빨간 벽)에 밀어붙인다 → `crate_rest_x` 로 위치 지정.
- **Y·yaw**: 덱 가이드(폭 0.37 m, 상자와 한쪽 20 mm 여유) + 입구 깔때기.
- **확인**: `SEATING` 에서 오차가 ±5 mm, ±1° 를 넘으면 잠그지 않고 `CRATE_LOCK_FAILED`.

아직 정해야 하는 것:
1. 가이드 여유 20 mm 가 그대로 Y 오차가 될 수 있다. 줄이려면 (a) 가이드 폭을 좁히거나 (b) 한쪽으로 밀어붙이는 측면 푸셔를 넣거나 (c) 카메라로 잰 상자 자세(`strawberry_crate` 의 crate_pose)를 높이맵 좌표 보정에 쓴다.
2. 스토퍼 위치(`crate_rest_x`)는 암 도달 거리(약 0.71 m)에 맞춰 로봇 앞쪽으로 옮겨야 할 수 있다. 값만 바꾸면 되고 테스트에 -0.31 경우가 들어 있다.
3. 로봇 도킹 오차(MiR ±3 mm, ±0.5°)는 깔때기 입구 여유만 계산한다 (`dock_entry_margin`, 가장 나쁜 경우 6 mm 남음). 장면의 로봇은 정확히 도킹한 상태다.
4. ~~덱 벨트·가이드는 도킹 자세에 고정돼 있고 MiR250 차체의 자식이 아니다.~~ → 12-14 에 고정 관절로 차체에 붙였다 (위 "적재 로봇 주행"). 모듈 12 kg, 덱 벨트 4 kg 은 ⚠ 가정값이다.
5. 로봇이 도킹 허용 오차(±3 mm) 안에서 어긋난 만큼 로봇 위 상자 자리도 교환대 좌표에서 어긋난다. 정위치 판정(±5 mm)은 교환대 좌표로 하므로 두 오차가 더해진다 (실측 x −1.2 ~ −1.5 mm).

## Isaac Sim 에서 확인한 것과 안 한 것

⚠ 아래는 예전 상자(600 × 400 × 100) 때의 결과다. 525 × 330 × 80 상자의 결과는 위 "적재 로봇 주행" 표를 본다 (12-14 에 다시 돌림. `--mir box` 장면도 교환 1회 29.5 s 완료, 로봇 위 상자 오차 0.0 mm).

확인함 (Isaac Sim 5.1, headless, `--mode surface`):
- 상자가 피벗과 같이 돈다: 피벗 −30.0° 일 때 상자 yaw −30.1°, 중심 이탈 4 mm.
- 교환 2회 연속 완료 (31.2 초, 28.6 초). 가지 A 에 선 상자 yaw −30.0° / −29.9°.
- 로봇 위 빈 상자: 스토퍼에 닿을 때 x +3 mm, y 0 mm, yaw −0.1° → 0.3 초 밀어붙인 뒤 정위치 판정(±5 mm, ±1°) 통과, 잠금.

확인 안 함:
- **화면에 보이는 모습**(재질, 가로줄 흐름, 턴테이블 받침)은 headless 로만 돌려서 눈으로 보지 않았다. GUI 로 한 번 열어 봐야 한다.
- 찬 상자 무게(6.5 kg)는 들어 있지만 딸기가 든 상태(내용물 흔들림)는 넣지 않았다.
- 잠금 관절을 걸 때 PhysX 가 "disjointed body transforms" 경고를 낸다. 상자가 정위치에서 수 mm 떨어진 채 잠그기 때문이고, 상자가 그만큼 끌려가 붙는다.
- 고정 데드플레이트(초승달 판)는 시각용이다. 틈이 가장 넓은 곳도 7 cm 라 상자는 판 없이 건넌다. 각도를 25° 로 줄이면 피벗 벨트 끝 ~ 가지 벨트 사이가 18 cm 로 늘어나므로 그때는 충돌체로 바꾸는 것이 좋다.
