# strawberry_asset — 실사형 딸기 과육 + 모종 배치 변형

실사 사진(s1·s2)으로 학습한 탐지 모델을 Isaac Sim 에서 그대로 시험하려고, 실제처럼 보이는 딸기 과육 USD 와 그 딸기를 모종에 여러 방식으로 배치한 변형 USD 를 만든다.

## 명령 (모두 `cd ~/Desktop/cobot3/ros_ws/src/Hoteasik/isaac` 기준)

```bash
# 1) 딸기 20개 → ~/Desktop/cobot3/world/strawberries
strawberry_asset/isaac_py.sh strawberry_asset/make_berries.py
#    옵션: --count 20 --ripe-fraction 0.7 --seed 0 --tex-size 1024 --out <폴더>

# 2) 모종 변형 32개 → ~/Desktop/cobot3/world/variants (딸기 수에 맞는 화방 줄기를 변형마다 새로 만듦)
strawberry_asset/isaac_py.sh strawberry_asset/place_berries.py
#    옵션: --counts 1 2 3 4 5 9 10 11 --per-count 4 --seed 0 --merge --plant <모종.usd> --berries <폴더> --out <폴더>
#    --merge 없이 실행하면 variants.json 이 그 실행분으로 덮어써진다 (USD 파일은 남음).

# 테스트
cd strawberry_asset && python3 -m pytest tests -q
./isaac_py.sh tests/check_berry_usd.py /tmp/chk_usd
./isaac_py.sh tests/check_make_berries.py /tmp/chk_make
./isaac_py.sh tests/check_plant_slots.py
./isaac_py.sh tests/check_variants.py /tmp/chk_var                                  # 임시로 만들어 검사
./isaac_py.sh tests/check_variants.py /tmp/chk_var ~/Desktop/cobot3/world/variants   # 있는 변형만 검사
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
    ├── strawberry_plant_s{n}_t{k}_{00..03}.usd   # n = 딸기 수 (1–5, 9–11), k = 화방 수
    └── variants.json                     # 화방별 딸기·차수·꽃받침 원본 자리·seed
```

- 변형은 원본 `isaac/world/strawberry_plant.usd` 를 **상대경로로 참조**만 한다 (원본 수정 없음). 잎(`Foliage`)만 원본 그대로 두고, 원본 줄기(`Stems`, 떨어진 조각 19개)와 원래 딸기 10자리는 모두 숨긴다.
- 화방 줄기 (`truss_math.py` → `usd_truss.py`): 크라운(잎자루가 모이는 곳, `truss_math.CROWN`)에서 화방대가 앞쪽으로 휘며 내려오고, closed thyrse 로 갈라진다 (1차 1 · 2차 2 · 3차 최대 4 → 화방당 딸기 1–7개). 딸기가 달리는 자리만 분지를 만들어 딸기 없는 줄기 끝이 없다.
- 화방 수 k = `ceil(n/7) ~ min(n, 3)` 무작위. 화방대 방향(앞쪽 ±70° 를 k 칸으로 나눔)·길이·높이·분지 각·과경 길이가 seed 마다 달라 같은 딸기 수라도 모양이 다르다. 1차 자리에는 그 화방에서 가장 큰 익은 딸기.
- prim: `/Strawberry/Plant/Variant/Truss_{t}/Stalk` (화방대·분지·과경 관 메시, 굵기 2.0/1.6/1.3 mm), `/Strawberry/Plant/Variant/Truss_{t}/Fruit_{j}/{Berry, Calyx, Stub}` (꽃받침·꼭지는 원래 자리 복제, 꼭지 먼 끝 = 과경 끝).
- 딸기끼리·줄기와 딸기·다른 화방 줄기끼리 겹치지 않게 뽑는다 (크라운 15 mm 안은 화방대가 모이는 곳이라 제외). 못 찾으면 화방 30번 → 처음부터 40번 → seed 바꿔 5번.
- 예전 방식(원래 자리에 딸기를 바꿔 끼우는 `placement_math.plan_variant` + `usd_variant.py`)은 CLI 에서 더 쓰지 않는다. `usd_variant.py` 의 USD 도우미는 `usd_truss.py` 가 다시 쓴다.
- 폴더(`world/`, `ros_ws/`)의 상대 위치를 유지하면 cobot3 를 통째로 옮겨도 경로가 깨지지 않는다.

## 월드에서 쓰기

`strawberry_view_world.usd` 의 `/World/Strawberry` 는 원본 모종을 참조한다. 파일은 고치지 말고, Isaac Sim 에서 연 뒤 `/World/Strawberry` 의 Reference 를 `~/Desktop/cobot3/world/variants/strawberry_plant_s11_t2_00.usd` 등으로 바꿔 본다. 변형 USD 하나만 열어서 볼 수도 있다.

## 눈으로 맞출 값

| 값 | 위치 |
|---|---|
| 광택 (clearcoat 세기·거칠기) | `usd_berry.MATERIAL_DEFAULTS` |
| 과육·씨 거칠기, 씨 홈 깊이 | `berry_texture.ROUGH_FLESH`, `ROUGH_SEED`, `PIT_DEPTH`, `SEED_BUMP` |
| 색 팔레트 | `berry_shape.GREEN … DEEP_RED` (`calibrate_colors.py` 로 사진과 비교) |
| 큰 딸기 단면 찌그러짐 | `berry_shape.XS_WEIGHT_MAX`, `XS_SIZE_RANGE` |
| 화방 (크라운, 화방대 방향·길이·높이, 분지 길이·각, 과경 길이, 딸기 기울기, 줄기 굵기) — 크기는 생성 크기 그대로 | `truss_math.CROWN`, `HEADING_SPREAD_DEG`, `STALK_REACH`, `STALK_END_Z`, `BRANCH_RANGE`, `BRANCH_SIDE_DEG`, `BRANCH_DROP_DEG`, `FRUIT_TILT_DEG`, `RADIUS`, `placement_math.PEDICEL_RANGE` |

## 근거·라이선스

기능별 논문·오픈소스·자료: [REFERENCES.md](REFERENCES.md). 회전체·관 메시 코드는 팀원 `strawberry_sim` (브랜치 `djshs2017_strawberry-sim`, `6f096ed`)에서 이식했다. 모양 기준 그림과 단면 예시 그림은 저작권 때문에 저장소에 넣지 않았다 (`fit_shape_classes.py`, `fit_cross_sections.py` 로 다시 잴 때 로컬 경로를 인자로 준다). s1·s2 사진(imanlab)은 CC-BY-NC-SA.
