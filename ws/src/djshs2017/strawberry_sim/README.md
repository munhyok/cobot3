# strawberry_sim — 딸기 수확 시뮬레이터

Isaac Sim 에서 한국형 고설재배 딸기 하우스를 procedural 로 만들고, 로봇이 딸기를 **과실을 만지지 않고**(과경 절단 + 과경 파지) 수확하는 흐름을 검증하는 프로젝트입니다.

![통로 시점](docs_img/house_aisle_view.png)

- 하우스: 농진청 단동 6벤치형 (폭 7.6 m × 길이 70 m, 베드 높이 1.0 m, 통로 1.0 m)
- 딸기: 적산온도(GDD) 생육 모델로 **정식 후 N일째** 의 잎·화방·꽃·과실 상태를 계산해 3D mesh 로 생성
- 출력: USD 씬 + 딸기별 절단점·착색률·수확 가능 여부가 담긴 GT json
- 같은 `--seed` 는 항상 같은 농장, `--day` 만 바꾸면 같은 포기가 자라는 타임랩스

## 빠른 시작

```bash
cd ws/src/djshs2017/strawberry_sim

# 1) 테스트 (Isaac Sim 없이 numpy 만으로 실행, pxr 가 없으면 씬 빌드 테스트는 건너뜀)
python3 test_strawberry_sim.py

# 2) 씬 생성 (usd-core 만 있어도 됨: pip install usd-core numpy)
~/isaacsim/python.sh build_scene.py --out out/strawberry_house.usd --seed 0 --day 75      # 하우스 1동 전체
~/isaacsim/python.sh build_scene.py --out out/house_dev.usd --x-range 0 5 --detail high   # 개발용 0~5 m 구간

# 3) Nova Carter 통로 주행 (Isaac Sim 필요)
~/isaacsim/python.sh nova_carter_drive.py --house out/house_dev.usd --serpentine

# 4) 대형 주행: 후방 적재 B(MiR250) — 수확 로봇 H(Nova Carter) — 전방 적재 A(MiR250) (Isaac Sim 필요)
python3 test_mir250.py                                   # MiR250 URDF·USD·대형 제어 검증 (Isaac 없이)
~/isaacsim/python.sh formation_drive.py --house out/house_dev.usd --serpentine   # out/mir250.usd 는 자동 생성
```

`out/` 는 `.gitignore` 에 들어 있어 생성 결과는 커밋되지 않습니다 (하우스 1동 전체는 약 600 MB).

### `build_scene.py` 주요 옵션

| 옵션 | 기본값 | 설명 |
|---|---|---|
| `--out` | `out/strawberry_house.usd` | 출력 USD. 베드별 파일은 `<이름>_beds/bed_XX.usd` 로 payload 연결 |
| `--seed` | `0` | 농장 난수 시드 |
| `--fruit-mode` | `mature` | `mature`: 다 자란 과실 + 비교용 살짝 덜 자란 과실 (봉오리·꽃 없음) / `growth`: 생육 모델 그대로 |
| `--unripe-fraction` | `0.3` | `mature` 모드에서 살짝 덜 자란 과실 비율 |
| `--day` | `75` | 정식 후 일수 (생육 단계) |
| `--tmax` / `--tmin` | 설정값 | 온실 일 최고/최저 기온 [°C] |
| `--x-range X0 X1` | 전체 | 포기를 이 구간만 생성 (구조물은 전체) |
| `--rows` / `--length` | `6` / `30` | 베드 줄 수 / 베드 길이 [m] |
| `--detail` | `low` | 잎·과실 mesh 해상도 (`low` / `high`) |
| `--physics` | `ripe` | 물리 적용 대상 (`ripe`: 성숙도 0.6 이상, `all`, `none`) |
| `--cover` | 꺼짐 | 반투명 비닐 피복 mesh 추가 |

## 파일 구성

| 파일 | 역할 | 상태 |
|---|---|---|
| `build_scene.py` | USD 씬 생성 (하우스 골조, 베드별 payload, 포기 mesh, 과실 물리·절단 관절) + GT json | ✅ |
| `farm_layout.py` | 하우스·베드·정식 규격 (`FarmConfig`), 통로 웨이포인트 | ✅ |
| `growth_model.py` | 적산온도 생육 모델: 잎 출현, 화방·꽃 개화, 과실 비대·착색, 수확 | ✅ |
| `plant_model.py` | 생육 상태 → 형상 (잎 배치, 화방 신장, thyrse 분기, 과경, 절단점) | ✅ |
| `plant_mesh.py` | 줄기 관·톱니 소엽·3출엽·크라운 mesh, mesh 합치기 | ✅ |
| `strawberry_mesh.py` | 과실·꽃받침 mesh, 성숙도별 색, 착색률 계산 | ✅ |
| `harvest_utils.py` | 성숙도 판정(착색률 80 % 이상 수확), 수확 경로, 상자 슬롯, 손상 판정 | ✅ |
| `nav_utils.py` | 통로 주행 경로(한 통로 / 지그재그), 차동구동 추종, 진행 거리 기준 대형 주행(`FormationCoordinator`) | ✅ |
| `nova_carter_drive.py` | Isaac Sim: 하우스 + Nova Carter + 필요한 베드만 로드 후 통로 주행 | ⚠️ Isaac Sim 에서 미실행 |
| `robot_usd_utils.py` | 차동구동 로봇 USD 에서 articulation 루트·바퀴 관절·바퀴 치수 찾기, Isaac 에셋 찾기 (Nova Carter·MiR 공용) | ✅ |
| `mir250_asset.py` | MiR250 URDF(xacro) 생성, URDF → USD articulation 변환 (pxr 만 필요) | ✅ |
| `mir250_isaac_import.py` | (대안) Isaac URDF Importer 로 MiR250 USD 변환 | ⚠️ Isaac Sim 에서 미실행 |
| `formation_drive.py` | Isaac Sim: 하우스 + Nova Carter + MiR250 적재 로봇 A·B 대형 주행 | ⚠️ Isaac Sim 에서 미실행 (가짜 Isaac 모듈로 흐름만 확인) |
| `third_party/mir_description/` | DFKI MiR URDF·메시 (BSD-3, 출처 `SOURCE.md`) | |
| `test_mir250.py` | MiR250 에셋·MiR 적재 로봇 씬·대형 주행 검증 | ✅ |
| `isaac_harvest_demo.py` | 가상 그리퍼 수확 데모 | ⚠️ 이전 씬 기준이라 현재 씬과 맞지 않음 |
| `test_strawberry_sim.py` | 위 모듈 검증 모음 | ✅ |
| `docs_img/` | 문서용 그림 | |

## 문서

- [strawberry_sim_설계.md](strawberry_sim_설계.md) — 로봇·그리퍼·센서 선정, 손상 없는 수확 방법, Isaac Sim 적용 방법, 2주 일정
- [strawberry_growth_분석.md](strawberry_growth_분석.md) — 딸기 생육 알고리즘(GDD, 엽 출현, thyrse 분기, 과실 비대) 문헌 분석과 적용 내용

## 다음 할 일

1. Isaac Sim 에서 `nova_carter_drive.py` 첫 실행 확인 (에셋 경로, 앞 방향, 중심선 이탈)
2. Isaac Sim 에서 `formation_drive.py` 첫 실행 확인 (MiR250 이 바퀴로 굴러가는지, 모듈·상자가 같이 움직이는지, 간격 10 ± 2 cm)
3. 상자 교환대·카트를 씬에 다시 넣고 `isaac_harvest_demo.py` 를 현재 씬에 맞게 수정
4. 수확 암(UR5e 또는 M0609 + 레일·리프트) 연결 → GT 기반 수확
5. 카메라 + Replicator 합성 데이터 → YOLO 성숙도 인식
