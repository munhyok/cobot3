# strawberry_asset — 실사형 딸기 과육 + 모종 배치 변형

실사 사진(s1·s2)으로 학습한 탐지 모델을 Isaac Sim 에서 그대로 시험하려고, 실제처럼 보이는 딸기 과육 USD 와 그 딸기를 모종에 여러 방식으로 배치한 변형 USD 를 만든다.

## 명령 (모두 `cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/isaac` 기준)

```bash
# 1) 딸기 20개 → ~/Desktop/cobot3/world/strawberries
strawberry_asset/isaac_py.sh strawberry_asset/make_berries.py
#    옵션: --count 20 --ripe-fraction 0.7 --seed 0 --tex-size 1024 --out <폴더>

# 2) 배치 변형 12개 → ~/Desktop/cobot3/world/variants
strawberry_asset/isaac_py.sh strawberry_asset/place_berries.py
#    옵션: --slots 9 10 11 --layouts spread cluster --per-combo 2 --seed 0 --plant <모종.usd> --berries <폴더> --out <폴더>

# 테스트
cd strawberry_asset && python3 -m pytest tests -q
./isaac_py.sh tests/check_berry_usd.py /tmp/chk_usd
./isaac_py.sh tests/check_make_berries.py /tmp/chk_make
./isaac_py.sh tests/check_plant_slots.py
./isaac_py.sh tests/check_variants.py /tmp/chk_var
```

`isaac_py.sh` 는 Isaac Sim python 에 USD 라이브러리 경로를 **이 프로세스에만** 넣는다 (`~/.bashrc` 수정 없음).

## 출력

```text
cobot3/world/
├── strawberries/
│   ├── berry_000.usd … berry_019.usd     # /Berry (Body + OmniPBR_ClearCoat 재질)
│   ├── textures/berry_XXX_{albedo,normal,rough}.png
│   └── berries.json                      # 분류·익음·길이·mean/max 반경·씨 수
└── variants/
    ├── strawberry_plant_s{9,10,11}_{spread,cluster}_{00,01}.usd
    └── variants.json                     # 숨긴 자리·배치한 딸기·새 자리·seed
```

- 변형은 원본 `isaac/world/strawberry_plant.usd` 를 **상대경로로 참조**만 한다 (원본 수정 없음). 원래 과육은 숨기고, `/Strawberry/Plant/Variant/<자리>` 에 새 딸기를 참조한다.
- `cluster`: 한 화방(anchor 줄기 끝)에 3–5개를 뭉쳐 매단다. 새 자리에는 꽃받침·꼭지(원래 자리 복제)와 새 과경(관 메시, 반지름 1.3 mm)이 줄기 끝에 연결된다.
- `s9` 는 자리 하나를 숨기고, `s11` 은 새 자리 하나를 더한다.
- 폴더(`world/`, `ros_ws/`)의 상대 위치를 유지하면 cobot3 를 통째로 옮겨도 경로가 깨지지 않는다.

## 월드에서 쓰기

`strawberry_view_world.usd` 의 `/World/Strawberry` 는 원본 모종을 참조한다. 파일은 고치지 말고, Isaac Sim 에서 연 뒤 `/World/Strawberry` 의 Reference 를 `~/Desktop/cobot3/world/variants/strawberry_plant_s11_cluster_00.usd` 등으로 바꿔 본다. 변형 USD 하나만 열어서 볼 수도 있다.

## 눈으로 맞출 값

| 값 | 위치 |
|---|---|
| 광택 (clearcoat 세기·거칠기) | `usd_berry.MATERIAL_DEFAULTS` |
| 과육·씨 거칠기, 씨 홈 깊이 | `berry_texture.ROUGH_FLESH`, `ROUGH_SEED`, `PIT_DEPTH`, `SEED_BUMP` |
| 색 팔레트 | `berry_shape.GREEN … DEEP_RED` (`calibrate_colors.py` 로 사진과 비교) |
| 큰 딸기 단면 찌그러짐 | `berry_shape.XS_WEIGHT_MAX`, `XS_SIZE_RANGE` |
| 배치 (기울기, 화방 수, 과경 길이, 간격, 재시도) — 크기는 생성 크기 그대로 | `placement_math.TILT_DEG`, `ORIG_TRIES`, `RESTARTS`, `CLUSTER_RANGE`, `PEDICEL_RANGE`, `GAP_RANGE` |

## 근거·라이선스

기능별 논문·오픈소스·자료: [REFERENCES.md](REFERENCES.md). 회전체·관 메시 코드는 팀원 `strawberry_sim` (브랜치 `djshs2017_strawberry-sim`, `6f096ed`)에서 이식했다. 모양 기준 그림과 단면 예시 그림은 저작권 때문에 저장소에 넣지 않았다 (`fit_shape_classes.py`, `fit_cross_sections.py` 로 다시 잴 때 로컬 경로를 인자로 준다). s1·s2 사진(imanlab)은 CC-BY-NC-SA.
