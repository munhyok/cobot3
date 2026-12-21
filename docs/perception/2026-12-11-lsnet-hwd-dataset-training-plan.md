# 딸기 상세 탐지 모델(LS-Net + HWD) 데이터셋 확보 · 학습 · 평가 계획

- 작성일: 2026-12-11 (같은 날 실행 결과 반영: 4.2.1, 4.3.1, 4.4, 5.1.1, 5.3, 6.2, 7.3, 9, 10)
- 담당: 호태식 (7단계 상세 탐지, 흐름도 `docs/flowchart/strawberry_robot_flowchart_main_1.md` 4.2 H12)
- 성격: 구현은 사람이 직접 한다. 이 문서는 **무엇을, 어떤 순서로, 무엇으로 판단하며** 할지를 정한다.
- 표기: `(제안값)` = 검증 전 수치, `⚠` = 확인·합의 필요, `[내 판단]` = 문서 작성자가 정한 것(바꿔도 됨)

---

## 0. 한눈에 보기

```
1. 학습 환경 구축 (venv + PyTorch cu128)            → 2장
2. 공개 실사 데이터셋 다운로드 · 라이선스 확인        → 3장
3. 클래스 통일 · YOLO 형식 변환 · 분할               → 4장
4. 기준 모델(YOLOv8s) 학습 → LS-Net → LS-Net+HWD    → 5장
5. 평가 지표로 판정 (실사 테스트셋)                  → 6장
6. 데이터 통계로 Isaac Sim 딸기 모델 제작 → 시뮬레이션 테스트셋으로 재평가 → 7장
7. ONNX 내보내기 · model_registry 등록 (흐름도 4.5)  → 8장
```

## 1. 목적과 범위

### 1.1 왜 하는가

흐름도 D13에 따라 7단계는 **파지점 x, y, z**(`m0609_base`)만 보낸다. 파지점은 상세 탐지 박스의 중심과 그 안쪽 깊이로 계산하므로(4.2 H21~H23), 이 모델이 할 일은 다음 두 가지다.

1. 640×640 RGB(손목 D455 컬러 카메라, 화각 약 90°)에서 딸기 박스를 **촘촘하게** 찾는다. 박스 중심이 곧 파지점 픽셀이다.
2. 박스마다 **익음 / 안 익음**을 판정한다(CP3: 익음 AND conf ≥ 0.5).

### 1.2 목표 · 비목표 · 실패 조건

| 구분 | 내용 |
|---|---|
| 목표 | 공개 실사 데이터로 학습한 LS-Net + HWD 탐지기가 기준 모델(YOLOv8s)보다 박스 정확도(mAP@0.5:0.95)와 익음 판정에서 같거나 낫다 |
| 목표 | 학습 데이터 통계로 만든 Isaac Sim 딸기에서도 같은 모델이 기준치를 넘는다 |
| 비목표 | 6D 자세. **줄기 점·꼭지·끝점 키포인트는 2026-12-11 목표로 바뀜** (파지점 = 끝점→꼭지 축을 꼭지에서 1 cm 연장한 점, 포즈 모델, `docs/superpowers/specs/2026-12-11-strawberry-pose-keypoint-design.md`). ⚠ 흐름도 D13(파지점 = 열매 중심)과 다름 → 문혁 합의 필요 |
| 비목표 | LAMP 프루닝 (7단계는 정지 상태 1회 추론, 속도 여유가 큼 — 필요해지면 5.5) |
| 비목표 | 팀의 절차적 딸기 생성기(`ros_ws/src/djshs2017/strawberry_sim`) 사용 (사용자 결정) |
| 실패 조건 | mAP는 높은데 **안 익은 딸기를 익음으로** 자주 판정 → 미숙과를 따게 됨. 6장의 "오수확률"로 따로 본다 |
| 실패 조건 | 실사 테스트셋에서만 좋고 Isaac Sim 딸기에서 무너짐 → 7장 루프로 잡는다 |

### 1.3 접근 방식 (검토한 것)

| 방식 | 내용 | 판단 |
|---|---|---|
| A. 실사 데이터 → 학습 → 그 통계로 Isaac Sim 딸기 제작 | 사용자가 정한 방식 | **채택** |
| B. Isaac Sim 합성 데이터로 사전 학습 → 실사로 미세 조정 | 라벨은 공짜지만 딸기 에셋이 아직 없음 | 7장 이후 데이터 보강 수단으로만 남김 |
| C. 팀 절차적 생성기 메쉬로 합성 | 정답 라벨 자동 | 사용자 결정으로 제외 |

---

## 2. 학습 환경 구축 (직접 실행)

### 2.1 현재 PC 상태 (2026-12-11 확인)

| 항목 | 값 | 의미 |
|---|---|---|
| GPU | RTX 5080 Laptop, 16 GB | Blackwell(sm_120). **CUDA 12.8 이상으로 빌드된 PyTorch만 동작** |
| 드라이버 | 580.196.07 (CUDA 13.0) | cu128 휠 실행 가능 (드라이버가 런타임보다 새것이면 됨) |
| Python | 3.12.3 (시스템) | PyTorch 2.7+ 요구(3.9 이상) 충족 |
| PyTorch | 시스템 Python에 없음 | 새로 설치 |
| conda | 없음 | venv 사용 [내 판단] |
| 디스크 / RAM | 여유 832 GB / 62 GB | 데이터셋 전부 받아도 충분 |

### 2.2 원칙

- **Isaac Sim의 Python(`~/isaacsim/python.sh`)이나 ROS 2 시스템 Python에 설치하지 않는다.** 버전이 꼬이면 시뮬레이터가 깨진다. 학습 전용 venv를 따로 만든다.
- 데이터와 결과물은 저장소 밖에 둔다(라이선스상 재배포 금지 데이터 포함, 3.3). 예: `~/strawberry_ml/`.

### 2.3 설치 순서

```bash
# 1) 작업 폴더와 venv
sudo apt install -y python3.12-venv            # venv 모듈이 없으면
mkdir -p ~/strawberry_ml && cd ~/strawberry_ml
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -U pip wheel

# 2) PyTorch (Blackwell용 cu128 휠). 반드시 다른 패키지보다 먼저
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu128

# 3) 확인: True, 그리고 목록에 sm_120이 있어야 함
python -c "import torch; print(torch.__version__, torch.cuda.is_available(), torch.cuda.get_arch_list())"

# 4) 학습 프레임워크와 모듈
pip install ultralytics            # YOLO 학습·검증·내보내기
pip install timm                   # LSNet 백본이 사용
pip install pytorch_wavelets       # HWD (Haar DWT). 안 되면: pip install git+https://github.com/fbcotter/pytorch_wavelets
pip install onnx onnxruntime-gpu onnxslim
pip install pycocotools tidecv     # COCO 지표, TIDE 오류 분석 (6장)
pip install pandas matplotlib opencv-python

# 5) torch가 다른 버전으로 바뀌지 않았는지 다시 확인 (3번 명령 재실행)
```

- 4번에서 `ultralytics`가 CPU용 torch를 다시 깔면 3번 결과가 `False`가 된다. 그러면 2번을 `--force-reinstall`로 다시 실행한다.
- 소스 코드: LSNet `git clone https://github.com/THU-MIG/lsnet` (논문에는 `jameslahm/lsnet`로 표기), HWD `git clone https://github.com/apple1986/HWD`. 둘 다 `~/strawberry_ml/third_party/`에 둔다.
- 사전 학습 가중치: Hugging Face `jameslahm/lsnet_t`, `jameslahm/lsnet_s` (ImageNet, MIT). 처음에는 `lsnet_t`(가장 작은 것) [내 판단].
- **timm에는 LSNet이 등록되어 있지 않다** (`timm.list_models('*lsnet*')` → `[]`, timm 1.0.32 확인). lsnet 저장소의 `model/` 코드를 먼저 import해 모델을 등록한 뒤 `timm.create_model('hf_hub:jameslahm/lsnet_t', pretrained=True)`로 불러온다.
- 추가 설치(선택): `pip install fiftyone` (4.5의 중복·라벨 감사).

### 2.4 동작 확인 (한 번)

```bash
yolo detect train model=yolov8s.pt data=coco8.yaml epochs=1 imgsz=640 device=0
```

몇 초 안에 끝나고 `runs/detect/train/`이 생기면 환경은 정상이다.

### 2.5 기존 도구 조사 결과 (2026-12-11)

설치된 것: `ultralytics 8.4.233`, `torch 2.11+cu128`, `timm 1.0.32`, `pytorch-wavelets 1.3.0`, `tidecv`, `imagehash`, `gdown`. **E0는 Ultralytics만으로 바로 돌릴 수 있다.**

| 단계 | 기존 도구 | 판단 |
|---|---|---|
| E0 학습·평가 | Ultralytics `yolo train/val` | 그대로 사용 |
| LSNet 백본 | 공식 `THU-MIG/lsnet` (ImageNet 분류 + MMDetection `detection/`) | **Ultralytics·YOLO 연결 공개 구현 없음** → 래퍼 직접 작성 (5.1). 이름 비슷한 LSKNet(CVPR 2023)의 YOLO 적용 글과 혼동 주의 |
| Ultralytics 외부 백본 | 내장 `TorchVision` 모듈 | torchvision 모델만 불러와 LSNet(timm)에는 못 씀. 여러 출력 선택은 내장 `Index` 모듈 방식 참고 |
| HWD | 공식 `apple1986/HWD`의 `HWD.py` → `Down_wt(in_ch, out_ch)` (22줄) | 그대로 가져다 씀 |
| D1 변환 | 원래 YOLO txt | 클래스 번호 변경·peduncle 삭제 스크립트만 |
| D2 마스크 → 박스 | supervision `mask_to_xyxy`, segment-toolkit | 마스크 한 장에 번호 1~N이라 numpy로 직접(10줄 내외)이 간단 |
| D4 JSON 변환 | 없음 | JSON 구조 확인 후 직접 작성 |
| 중복·누수 (4.3) | `imagehash`, FiftyOne Brain(중복 검출, 분할 간 누수 분석) | 처음은 imagehash |
| 라벨 감사 (4.5의 3번) | FiftyOne `compute_mistakenness` | 정답·예측 필드를 넣으면 틀렸을 가능성 순으로 정렬 |
| 의사 라벨 검수 (4.5의 5번) | X-AnyLabeling, Label Studio, CVAT | ⚠ 조사로 확인하지 않음. 직접 비교 후 선택 |
| 혼동 행렬 (6.2.1) | Ultralytics `yolo val conf=0.5` | 직접 셀 필요 없음 (6.2.1) |
| TIDE (6.5) | `tidecv` | COCO JSON(정답·예측) 필요 → YOLO→COCO 변환 단계 추가 |

**직접 짤 것:** ① 데이터셋별 변환·중복 점검 스크립트, ② LSNet 래퍼 + HWD의 Ultralytics 등록 코드와 모델 yaml, ③ 오수확률·누락률·박스 중심 오차 평가 스크립트(conf 0.5 혼동 행렬 결과 이용).

---

## 3. 데이터셋 확보

### 3.1 쓸 데이터셋 (출처 확인함)

| #   | 데이터셋                                                                                    | 규모                             | 라벨                                | 형식                     | 라이선스                                  | 역할                                    |
| --- | --------------------------------------------------------------------------------------- | ------------------------------ | --------------------------------- | ---------------------- | ------------------------------------- | ------------------------------------- |
| D1  | **Luke Strawberry dataset for object detection** (핀란드 Luke, Zenodo 6126677)             | 813장, 4,568개                   | ripe, unripe, peduncle 박스         | YOLO txt, zip 1.5 GB | **CC BY 4.0** (확인함, 출처 표시) | **주 학습·검증 데이터 (익음 2클래스)**             |
| D2  | **StrawDI_Db1** (스페인 Huelva대, strawdi.github.io / Zenodo 14648986)                      | 3,100장(1008×756), 17,938개. **공식 분할 train 2800 / val 100 / test 200** | 인스턴스 마스크 (숙도 구분 없음)               | PNG + 마스크 PNG(0=배경, 1~N=딸기 번호)              | 비상업 전용, **재배포 금지**, 인용 필수 (학습한 모델 배포는 허용) (확인함)          | 1단계 "딸기" 단일 클래스 사전 학습                 |
| D3  | **Yurdakul 외 2026 딸기 숙도 데이터** (arXiv 2602.15656)                         | 566장, 1,201개 (초록 기준) | full ripe / semi-ripe / unripe 박스 | ⚠ 다운로드 후 확인            | ⚠ 확인 (arXiv의 CC BY 4.0은 논문 라이선스)                                  | **교차 데이터 테스트셋** (6.4) + 반숙 사례 보강      |
| D4  | **imanlab Strawberry PP-W-R** (github.com/imanlab/strawberry-pp-w-r-dataset, ICRA 2022) | 1,588장, D435i RGB-D            | 이미지마다 JSON 1개: 박스, 키포인트, `ripe`/`unripe` (+ 무게 `_label.npy`)    | RGB + 원본 깊이 `_rdepth.npy` + 점군 `.ply`       | **CC-BY-NC-SA** (비상업) (확인함)                            | **실제 깊이로 파지점 3D 오차 검증** (6.3) + 추가 학습 |
| D5  | **In-Field 6D Pose + Isaac Sim 합성 데이터** (arXiv 2606.11381)                              | 실사 12,040장 + Isaac Sim 렌더      | 6D 자세, 3D·2D 박스                   | ⚠                      | ⚠                                     | Isaac Sim 딸기 제작 기준과 시뮬레이션 테스트 (7장)    |
| D6  | **Straw6D** (Hugging Face `lishoulun/Straw6D`, IROS 2024)                               | 합성(Gazebo)                     | 6DoF, 3D 크기(w, h, l 0.01~0.05 m)  | Parquet                | ⚠                                     | 딸기 크기 분포 참고 (7.1)                     |

출처는 문서 끝 "참고 자료"에 있다.

### 3.2 앞 문서에서 뺀 것

- **AI-Hub 수직농장 데이터**: 국내 사용자 인증과 신청 절차가 필요하고 규모(10만 건)가 첫 실험에 과하다. 2차 보강용 후보로만 둔다.
- **"Kaggle Multi-Class Strawberry Ripeness (mahyeks)"**: 검색으로 확인되지 않았다. D3가 같은 역할을 한다.
- **Lightwheel SimReady 딸기 에셋, HuggingFace `barszot/3d-models-for-isaac-sim-dataset`**: 이번 조사에서 확인하지 않았다. 7장에서 직접 만드는 것을 기본으로 한다.

### 3.3 다운로드와 보관 규칙

```
~/strawberry_ml/
├── raw/            # 받은 원본 그대로 (손대지 않음)
│   ├── luke/  strawdi/  yurdakul/  imanlab/  infield6d/  straw6d/
├── datasets/       # 4장 변환 결과 (YOLO 형식)
├── third_party/    # lsnet, HWD 소스
├── runs/           # 학습 결과
└── LICENSES.md     # 데이터셋별 라이선스·인용 문구 기록
```

- 데이터셋마다 받은 날짜, URL, 버전, 파일 해시(`sha256sum`)를 `LICENSES.md`에 적는다.
- **StrawDI는 재배포 금지다.** cobot3 저장소, 팀 MongoDB GridFS(흐름도 1.5) 같은 공유 공간에 원본을 올리지 않는다. 팀에 공유할 때는 다운로드 방법만 알린다.
- 체크리스트: 각 데이터셋의 상업적 이용 여부, 재배포 여부, 인용 문구.

---

## 4. 데이터 다운
```bash
pip install gdown # 구글 드라이브 다운 할 수 있는 명령어
pip install imagehash   # 4.5 중복 점검용

cd ~/strawberry_ml && mkdir -p raw/{luke,strawdi,yurdakul,imanlab}

# D1 Luke (Zenodo, CC BY 4.0) — md5 db8d5dcb4b8adebf1621788373fd3031
wget -O raw/luke/strawberries.zip "https://zenodo.org/records/6126677/files/strawberries.zip?download=1"
md5sum raw/luke/strawberries.zip

# D2 StrawDI_Db1 (Google Drive, 비상업·재배포 금지)
gdown 1elFB-q9dgPbfnleA7qIrTb96Qsli8PZl -O raw/strawdi/

# D4 imanlab — 이미지: Google Drive 폴더(하위 폴더 4개), 라벨: 저장소 annotations/
gdown --folder 1meEKYLgdQpUgkpeqM6VgzHmJg0gNTCx0 -O raw/imanlab/
git clone https://github.com/imanlab/strawberry-pp-w-r-dataset raw/imanlab/repo

# D3 Yurdakul — 다운로드 주소 미확인 ⚠ (논문 PDF의 Data Availability 절 확인)

sha256sum raw/*/* >> LICENSES.md   # 받은 날짜·URL과 함께 기록
```

- Google Drive가 "할당량 초과"로 막히면 브라우저로 받아 `raw/<이름>/`에 넣는다.
- imanlab 저장소의 `SDI_annotations/`는 **StrawDI 이미지에 단 라벨**이다. D2와 같은 사진이 겹치므로 4.3·4.5의 중복 점검을 반드시 한다.


### 4.1 클래스 정의 [내 판단]

| ID | 이름 | 의미 | 로봇 동작 |
|---|---|---|---|
| 0 | `ripe` | 수확 대상 (완숙) | CP3 통과 → 파지점 계산 |
| 1 | `unripe` | 수확 안 함 (미숙·반숙 포함) | 응답에서 제외 |

반숙(semi-ripe)을 `unripe`로 합친 이유: 로봇의 결정은 "딸 것인가" 하나뿐이고, D1(주 데이터)에 반숙 클래스가 없다. 반숙을 따로 보고 싶어지면 3클래스로 바꾸고 D1을 다시 라벨링해야 한다.

### 4.2 데이터셋별 변환

| 데이터셋        | 변환                                                                                                                                                                           |
| ----------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| D1 Luke     | `ripe`→0, `unripe`→1, **`peduncle` 박스는 삭제** (D13으로 줄기 불필요)                                                                                                                   |
| D2 StrawDI  | 마스크마다 외접 박스 계산 → 단일 클래스 `strawberry`(0). 1단계 사전 학습 전용                                                                                                                        |
| D3 Yurdakul | `full ripe`→0, `semi-ripe`·`unripe`→1                                                                                                                                        |
| D4 imanlab  | JSON의 `category_id` 0→`ripe`, 1→`unripe` (README에는 이름만 있고 번호 대응은 없어서 박스를 그려 확인: 0=빨강, 1=흰·연두). 박스 `bbox`는 `[x1,y1,x2,y2]`, 라벨 파일은 `..._<번호>_keypoint.json` ↔ 이미지 `..._<번호>_rgb.png`. `pluckable`이라는 라벨은 없음. **키포인트** 0 = 꼭지 위 줄기 점, 1 = 꼭지, 2 = 끝점, 3·4 = 좌우 폭 (보임 2 보임 / 1 가려짐 / -1 없음) → 0·1·2를 S2 포즈 라벨로 저장. 깊이(`_rdepth.npy`)·점군은 6.3용으로 따로 보관. `SDI_annotations`(StrawDI 이미지)에 숙도 라벨이 있으면 D2 일부를 2클래스로 쓸 수 있다 |

변환 스크립트를 직접 짤 때 확인할 것:

1. YOLO 좌표는 0~1 정규화 `class cx cy w h`인지
2. 변환 후 무작위 50장에 박스를 그려 눈으로 확인 (`datasets/<이름>/_check/`)
3. 클래스별 박스 수와 박스 크기 분포(픽셀)를 표로 남긴다 → 4.4 판단과 7장 제작 기준에 씀
4. **데이터셋별 `ripe` 박스 안쪽 색(HSV) 분포**를 비교한다 → 데이터셋마다 "익음" 기준이 다른지 확인 (4.5의 라벨 노이즈)

#### 4.2.1 변환 결과 (2026-12-11, `data/stats.py` → `metrics/data_stats.csv`)

| 데이터셋 | 이미지 | 클래스 | 박스 | 박스 크기 side640 p10 / p50 / p90 (px) | 빨강 비율 | 색상 평균(°) |
|---|---|---|---|---|---|---|
| D1 Luke | 813 | ripe | 1,962 | 28 / 67 / 115 | 0.54 | 17 |
| | | unripe | 747 | 14 / 42 / 79 | 0.05 | 50 |
| D2 StrawDI | 3,100 | strawberry | 17,938 | 18 / 52 / 106 | 0.18 | 51 |
| D4 imanlab (Dyson) | 1,588 | ripe | 1,875 | 64 / 107 / 155 | 0.69 | 15 |
| | | unripe | 656 | 31 / 79 / 129 | 0.18 | 40 |

- side640 = 640 레터박스 기준 √(w·h). 우리 카메라는 0.3 m에서 약 30~40 px, 0.15~1.0 m에서 약 70~10 px.
- `ripe`:`unripe` 박스 비율은 Luke 2.6:1, imanlab 2.9:1 (4.5의 4번 기준 3배 미만).
- imanlab에는 라벨이 빠진 딸기가 있다(가려진 `ripe`, 화면 가장자리 `unripe`). 맞게 찾아도 헛탐지로 계산되므로 4.5의 3번(라벨 감사) 대상이다.
- D3 Yurdakul은 아직 받지 못했다(10장 2번). `SDI_annotations`는 풀어 두기만 했고 쓸지는 정하지 않았다.

### 4.3 분할

- 비율: train 70 / val 15 / test 15 (제안값). **D2 StrawDI는 공식 분할(2800/100/200)을 그대로 쓴다** (다른 논문과 비교 가능).
- **같은 촬영 세션·같은 식물에서 나온 사진은 같은 쪽에 둔다** (흐름도 4.5 TR3의 누수 방지 원칙). 파일 이름이나 촬영 시각으로 묶을 수 있으면 묶어서 나눈다.
- **데이터셋 사이 중복을 먼저 지운다.** 모든 이미지에 지각 해시(`imagehash.phash`)를 계산해 거의 같은 사진(해밍 거리 ≤ 5, 제안값)을 찾고, 같은 사진은 같은 쪽에 둔다. 특히 D4의 SDI 부분과 D2가 겹친다. 그대로 두면 D2 train 사진이 D4 test로 들어가 점수가 부풀려진다.
- test는 끝까지 보지 않는다. 하이퍼파라미터는 val로만 고른다.
- D3는 학습에 넣지 않은 버전(`test_cross`)을 따로 남겨 교차 데이터 평가에 쓴다(6.4).

#### 4.3.1 분할 결과 (2026-12-11, `data/build_splits.py`)

| | train | val | test |
|---|---|---|---|
| S1 (1클래스, D1+D2+D4) | 4,481 | 460 | 560 |
| S2 (2클래스, D1+D4) | 1,681 | 360 | 360 |

- 지각 해시로 거의 같은 사진 쌍 733개를 찾았고 데이터셋 사이 중복은 0개다. 모두 같은 분할로 묶었다(imanlab은 같은 샘플을 여러 각도로 찍은 `__<샘플>_1/2/3`을 한 그룹으로 묶음).

### 4.4 해상도 맞추기

실제 카메라는 640×640, 화각 약 90°라서 0.3 m 거리에서 딸기가 약 30~40 px다(흐름도 4.2.2). 공개 데이터의 딸기 픽셀 크기 분포(4.2의 3번)를 보고 이 범위와 크게 다르면 `scale` 증강 범위를 조정한다.

- StrawDI는 스마트폰으로 약 20 cm 거리에서 찍었다(원본 4032×3024를 1008×756으로 축소). 우리 카메라보다 딸기가 크게 나올 가능성이 높으므로 **크기 차이가 가장 큰 도메인 차이**로 본다.
- 박스가 30~40 px보다 훨씬 크면 `scale`의 축소 쪽을 넓히거나, 학습 전에 이미지를 미리 줄여 둔다.

**결정 (2026-12-11):**
- S2 학습 박스 중앙값이 81 px로 목표(약 35 px)의 두 배 이상이다. S1은 57 px.
- `scale`은 키우기·줄이기가 대칭(1±s)이라 크기 차이를 메우지 못한다. 학습 박스에 무작위 배율을 적용해 본 결과, S2에서 10~70 px 비율은 증강 없음 38.8 % → scale 0.5 44.8 % → 0.6 46.4 % → 0.8 47.6 %로 거의 늘지 않고, 150 px 넘는 박스만 9.6 → 13.7 %로 늘었다.
- 그래서 **`scale` = 0.6**으로 정하고, 크기 차이는 **평가를 목적에 맞춰** 다룬다: 6.2의 크기 구간 지표(10~70 px)를 함께 본다.
- **학습 데이터를 줄여 만드는 방법(미리 축소한 사본 섞기)은 최후의 수단**으로 둔다. 크기 구간 지표에서 작은 박스 성능이 실제로 낮을 때만 검토한다.

### 4.5 데이터 품질 · 보강 [내 판단]

효과가 큰 순서다.

| 순서 | 기법 | 방법 | 언제 |
|---|---|---|---|
| 1 | **중복·누수 점검** | 4.3의 지각 해시 점검 | 분할 전, 반드시 |
| 2 | **라벨 노이즈 점검** | 4.2의 4번(데이터셋별 `ripe` 색 분포) + S2에서 데이터셋을 하나씩 빼고 학습해 오수확률 변화 확인. 기준이 어긋난 데이터셋은 경계 사례를 다시 라벨링하거나 뺀다 | E0 전후 |
| 3 | **라벨 품질 감사** | E0 학습 후, 예측과 정답의 IoU가 낮은 박스를 모아 헐거운 라벨을 고친다 (FiftyOne `compute_mistakenness` 등). mAP@0.5:0.95와 박스 중심 오차가 정답 박스 품질에 직접 좌우되기 때문 | E0 후 |
| 4 | **클래스 불균형 보정** | 4.2의 3번에서 `ripe`:`unripe` 비율 확인. 3배 이상 차이 나면 적은 클래스가 든 이미지를 더 자주 뽑는다. 오수확률이 목적이므로 `unripe` 재현율이 오르는 방향으로 맞춘다 | E0 후 |
| 5 | **의사 라벨링 + 사람 검수** | S2 모델로 D2 StrawDI 딸기(17,938개)에 숙도를 예측. 박스는 마스크에서 만든 정답을 그대로 쓰고, conf 0.3~0.7 구간만 사람이 확인한다 (반숙은 `unripe` 기준으로 통일). 2클래스 데이터가 약 2만 개로 늘어난다 | E0 후, E1·E2 전 |
| 6 | **배경 이미지·하드 네거티브** | 딸기 없이 잎·꽃·줄기·빨간 물체만 있는 이미지를 전체의 5~10 %, 라벨 파일 없이 넣는다 (공개 데이터의 딸기 없는 부분 크롭, Isaac Sim 배경 렌더) | 헛탐지·오수확률이 높을 때 |
| 7 | **D455 실촬영 테스트셋** | 실물 딸기나 모형을 손목 D455로 100~200장 찍어 라벨링. **학습에 쓰지 않고 최종 테스트셋으로만** 쓴다 (6.4) | 실물이 준비되면 |

넣지 않는 것:

| 기법 | 이유 |
|---|---|
| SAHI 같은 타일 추론 | 640에서 30~40 px 딸기는 충분히 탐지되는 크기 |
| Copy-paste 합성 | 5번으로 숙도 라벨이 생긴 뒤라면 해볼 만하지만, 지금은 우선순위가 낮음 |
| GAN·확산 모델 이미지 생성 | 숙도 색이 왜곡될 위험이 있고, 7장 Isaac Sim 루프가 같은 역할을 함 |
| Mixup | 색이 섞이면 숙도 경계가 흐려짐 |

---

## 5. 학습 계획

### 5.1 모델 구성

> **2026-12-11 변경:** S2부터 E0·E1·E2 모두 마지막 층을 `Pose [nc, kpt_shape]`(키포인트 3개: 줄기 점, 꼭지, 끝점)로 바꾼 포즈 모델이다. S1은 아래 표대로 1클래스 탐지. 상세는 `docs/superpowers/specs/2026-12-11-strawberry-pose-keypoint-design.md` 5.3, yaml은 `models/yolov8s_pose_strawberry.yaml`, `lsnet_pose_yolov8s.yaml`, `lsnet_hwd_pose_yolov8s.yaml`.

| 실험 | 백본 | 다운샘플 | 넥·헤드 | 목적 |
|---|---|---|---|---|
| **E0 기준** | YOLOv8s (Ultralytics 기본) | strided conv | YOLOv8 PAN + Detect | 비교 기준. 이것보다 못하면 ③은 쓸 이유가 없음 |
| E1 | LSNet-T (ImageNet 사전 학습) | LSNet 기본 | YOLOv8 PAN + Detect | 백본 교체 효과 |
| **E2 목표** | LSNet-T | 넥의 stride-2 conv를 **HWD**로 교체 | YOLOv8 PAN + Detect | 경계 보존 효과 (박스가 촘촘해지는지) |
| E3 (선택) | E2 | E2 | E2 + LAMP 프루닝 + 재학습 | 속도가 필요해질 때만 |

구현 방법 (직접):

1. Ultralytics에 커스텀 모듈을 등록한다. LSNet 백본에서 stride 8/16/32 특징(P3/P4/P5)을 꺼내는 래퍼 모듈을 만들고, `ultralytics/nn/tasks.py`의 `parse_model`이 인식하도록 추가한다. 내장 `TorchVision`은 쓸 수 없고(2.5), 출력 선택은 `Index` 모듈 방식을 참고한다. LSNet은 lsnet 저장소 코드를 import해야 timm으로 만들 수 있다(2.3).
2. HWD 모듈: Haar DWT(`pytorch_wavelets.DWTForward(J=1, wave='haar')`)로 LL, LH, HL, HH를 채널 방향으로 이어 붙인 뒤 1×1 Conv + BN + 활성화를 둔다. 입력 C는 출력 C'이고, 크기는 H/2 × W/2가 된다. 공식 구현 `apple1986/HWD`의 `HWD.py`에 있는 `Down_wt(in_ch, out_ch)`를 그대로 쓴다 (DWT `mode='zero'`, 활성화 ReLU. Ultralytics의 다른 층과 맞추려면 SiLU로 바꿀지 결정 [내 판단: 처음엔 원본대로]).
3. 모델 yaml(`lsnet_hwd_yolo.yaml`)에서 넥의 하향 경로 `Conv(k=3, s=2)` 두 곳을 `HWD`로 바꾼다.
4. **ONNX 내보내기를 먼저 시험한다** (학습 전, 무작위 가중치로). `pytorch_wavelets`의 연산이 ONNX로 안 나가면, Haar 필터를 고정 가중치 depthwise `Conv2d(stride=2)`로 직접 구현해 바꾼다(수식은 같다).

#### 5.1.1 구현 결과와 내린 판단 (2026-12-11, `~/strawberry_ml`)

| 항목 | 내용 |
|---|---|
| LSNet 단계 | 3단계까지만 사용 (P3/8, P4/16, P5/32). 마지막 `blocks4`의 Attention 위치 편향이 224 입력에 고정되어 640에서 깨짐 |
| SKA | 원본은 Triton 커널(ONNX 불가). GPU 학습은 원본, CPU·ONNX·트레이싱은 같은 계산의 순수 PyTorch 버전으로 자동 전환. 두 결과 차이: 출력 0, 기울기 2.9e-06 |
| timm 호환 | 공식 `lsnet.py`의 `_cfg(hf_hub=...)`를 timm 1.0.32가 받지 않음 → 원본 파일은 두고 불러올 때만 `hf_hub_id`로 바꿈 |
| HWD | 공식 `Down_wt` 그대로(ReLU). `pytorch_wavelets` 역전파가 AMP(half)에서 dtype 충돌 → HWD 층만 AMP를 끄고 층 자신의 dtype으로 계산 (학습 float32, 검증 half) |
| ONNX | 무작위 가중치 E2 내보내기 성공, ONNX Runtime ↔ PyTorch 최대 차이 1.8e-04. 4번의 depthwise Conv 대체는 필요 없음 |
| 크기 | E1 9.18 M / 19.4 GFLOPs, E2 8.77 M / 18.9 GFLOPs |
| optimizer | SGD 고정 (Ultralytics `auto`는 lr0를 무시) |
| 파이프라인 점검 | `evaluation/check.py` 7단계 모두 통과 (환경, 소스, SKA 일치, ImageNet 가중치, 모델 생성·순전파, ONNX, 가짜 데이터로 학습→평가→내보내기) |

### 5.2 단계별 학습

| 단계 | 데이터 | 클래스 | 설정 (제안값) | 끝나는 조건 |
|---|---|---|---|---|
| S1 사전 학습 | D2 StrawDI (+ D1·D4를 단일 클래스로) | `strawberry` 1개 | imgsz 640, epochs 100, batch 16, lr0 0.01 | val mAP@0.5:0.95가 10 epoch 동안 안 오름 (patience) |
| S2 미세 조정 | D1 + D4 (+ D3 학습분) | `ripe`, `unripe` + 키포인트 3개 (D1은 키포인트 없음 = 보임 0) | 포즈 yaml에 S1 가중치를 옮겨 시작, epochs 150, lr0 0.002 | 같음 |

- E0, E1, E2 모두 **같은 데이터, 같은 분할, 같은 epoch, 같은 증강**으로 돌린다. 그래야 비교가 된다.
- 무작위 시드 3개로 돌려 평균과 편차를 본다(최소한 E0과 E2). 데이터가 작아(수백~수천 장) 시드에 따라 mAP가 1~2 %p 흔들릴 수 있다.

### 5.3 증강 [내 판단]

| 증강 | 값 | 이유 |
|---|---|---|
| HSV hue | **0.005 (작게)** | 색이 곧 숙도다. 색조를 크게 돌리면 익은 딸기가 안 익은 색이 됨 |
| HSV sat / val | **0.3** / 0.4 | 조명·노출 변화. 채도를 크게 올리면 분홍빛 반숙과가 "빨갛게" 보여 **오수확률이 커진다** (반숙을 `unripe`로 합쳤기 때문) |
| scale | **0.6** (4.4 결정) | 크기가 가장 큰 도메인 차이. 대칭 증강이라 0.6 이상은 효과보다 극단 크기만 늘어남 |
| degrees | **±10°** | 손목 카메라는 접근 자세에 따라 롤 방향으로 기울어짐 |
| mosaic | 1.0, 마지막 10 epoch 끔 | Ultralytics 기본 |
| fliplr | 0.5 | 좌우 대칭 |
| flipud | 0 | 딸기는 매달린 방향이 있음 |
| copy-paste / mixup | 0 | 4.5 "넣지 않는 것" |
| blur / 노이즈 | **Ultralytics 기본값만** (`pip install albumentations`: Blur·MedianBlur·ToGray·CLAHE 각 p=0.01) | 데이터셋마다 압축 품질이 달라서 약하게만 넣음 |

증강이 필요한 이유: 2클래스 실사가 수천 장 수준이라 과적합 위험이 크고, 공개 데이터의 촬영 조건(거리, 카메라, 노지·온실)이 우리 카메라와 다르다.

이미지 노이즈를 강하게 넣지 않는 이유:
- 7단계는 정지 상태에서 1회 추론하므로 모션 블러가 거의 없다.
- 실사 학습 데이터에는 센서 노이즈가 이미 들어 있다.
- Isaac Sim 렌더는 오히려 노이즈가 없는 깨끗한 이미지라서, 노이즈를 세게 넣어도 시뮬레이션 쪽 차이는 줄지 않는다.
- 6.4에서 시뮬레이션 성능이 크게 떨어지고 TIDE(6.5)에서 원인이 노이즈·텍스처로 보일 때만 강도를 올려 다시 실험한다.

**점검:** 학습 시작 후 `train_batch*.jpg`를 본다. 익음 딸기가 안 익은 색으로, 또는 반대로 바뀐 경우가 보이면 hsv_s를 더 낮춘다.

### 5.3.1 추론 시 증강(TTA) (선택)

7단계는 정지 상태에서 1회 추론하고 응답 예산이 1 s라서 좌우 반전 + 크기 2종 추론을 감당할 수 있다. 박스 중심이 안정되는 효과를 기대할 수 있다. ONNX에는 들어가지 않으므로 `detect_objects.py`에 직접 구현해야 한다. **E2의 박스 중심 오차가 목표(중앙값 ≤ 3 px)에 못 미칠 때만** 고려한다.

### 5.4 학습 중 볼 것

- `results.csv`의 train/val box loss, cls loss, DFL loss 곡선
- val loss가 오르는데 train loss만 내려가면 과적합이다. epoch를 줄이거나 증강을 늘린다.
- GPU 메모리: 16 GB에서 640, batch 16은 여유가 있다. OOM이 나면 batch 8.

### 5.5 LAMP를 넣는 조건

6장의 지연 시간이 예산(`GetGraspPoint` 응답 ≤ 1 s 중 모델 몫)을 넘을 때만 E3를 진행한다. 지금 PC에서 E2는 수 ms 수준으로 예상되어 필요 없을 가능성이 높다.

---

## 6. 평가 지표 (학습이 잘 됐는지 판단하는 기준)

목표값은 모두 `(제안값)`이며 E0 결과를 보고 조정한다. 판정의 기본 원칙은 "**E2가 E0보다 나쁘지 않고, 로봇에 중요한 지표가 기준을 넘는다**"이다.

### 6.1 표준 탐지 지표 (Ultralytics `yolo val`, COCO 방식)

| 지표 | 정의 | 왜 보나 | 목표 (제안값) |
|---|---|---|---|
| Precision (P) | TP / (TP + FP) | 헛탐지 비율 | — (6.2에서 클래스별로) |
| Recall (R) | TP / (TP + FN) | 놓친 딸기 비율 | — |
| F1 | 2PR / (P + R), conf 임계값별 곡선 | 운영 임계값 고르기 | F1 최대점 conf 확인 |
| **mAP@0.5** | IoU 0.5에서 클래스별 AP 평균 | "찾았느냐" | ≥ 0.85 |
| **mAP@0.5:0.95** | IoU 0.5~0.95(0.05 간격) AP 평균 | **박스가 얼마나 촘촘한가 = 파지점 정확도와 직결** | ≥ 0.60, **E2 ≥ E0** |
| 클래스별 AP | `ripe`, `unripe` 각각 | 한 클래스만 좋은 경우를 걸러냄 | ripe AP@0.5 ≥ 0.90 |
| 크기별 AP (APs / APm / APl) | COCO 기준 면적 32², 96² px | 화면 속 딸기 크기(30~40 px)에서 성능 | APm 중심으로 봄 |
| PR 곡선 | 클래스별 정밀도-재현율 곡선 | 임계값 바꿀 때의 손익 | — |

### 6.2 로봇 기준 지표 (운영 임계값 conf = 0.5, 흐름도 CP3)

| 지표 | 정의 | 왜 보나 | 목표 (제안값) |
|---|---|---|---|
| **오수확률** | 정답이 `unripe`인데 `ripe`로 판정된 수 / `ripe` 판정 수 | 미숙과를 따는 실수. **가장 중요** | ≤ 3 % |
| 수확 누락률 | 정답 `ripe` 중 `ripe`로 못 찾은 비율 | 익은 걸 지나침 | ≤ 10 % |
| 혼동 행렬 | ripe / unripe / 배경 3×3, **`yolo val conf=0.5`** (IoU 0.5 매칭, 6.2.1) | 어느 쪽으로 틀리는지. 오수확률·누락률의 출처 | 예측 `ripe` 열에서 정답 `unripe` 비율 ≤ 3 % (= 오수확률), 정답 `ripe` 행에서 예측 `ripe` 비율 ≥ 90 % (= 1 − 누락률) |
| 박스 중심 오차 | 매칭된 박스의 예측 중심과 정답 중심 거리 (px, 박스 크기로 나눈 값도) | ~~파지점 픽셀 오차 그 자체~~ 파지점이 꼭지 + 1 cm로 바뀌어 참고용 | 기록 |
| **키포인트 지표** (imanlab test만) | Pose mAP(OKS), PCK@0.1·NME(열매 길이로 정규화, 꼭지·끝점), 축 각도 오차, 2D 파지점 오차(박스 중심 방식과 같은 정답으로 비교). 정의는 `docs/superpowers/specs/2026-12-11-strawberry-pose-keypoint-design.md` 5.4 | 파지점 정확도 | 꼭지 PCK@0.1 ≥ 90 %, NME ≤ 0.08, 축 각도 중앙값 ≤ 5° (제안값) |
| 임계값 민감도 | conf 0.3~0.7에서 오수확률·누락률 변화 | 임계값을 바꿔도 안정적인지 | 급변 없음 |
| **크기 구간별 지표** | 위 오수확률·누락률·중심 오차를 정답 박스 크기(side640) `<10` / `10~70` / `>70` px로 나눠 계산. 매칭 쌍·놓친 정답은 정답 크기, 짝 없는 예측은 예측 크기로 구간을 정함 | 공개 데이터 박스가 우리 카메라보다 커서(4.4) 전체 수치가 실제 작업 크기의 성능을 대표하지 않음 | **10~70 px 구간**에서도 위 목표를 만족 |

### 6.2.1 혼동 행렬 읽는 법

```
                 예측 ripe   예측 unripe   예측 배경(못 찾음)
정답 ripe          a            b              c
정답 unripe        d            e              f
정답 배경(없음)     g            h              —
```

| 값 | 계산 | 의미 |
|---|---|---|
| **오수확률** | d / (a + d + g) | 예측 `ripe` 열 중 정답이 `unripe`(d) 또는 배경(g)인 것. 로봇이 따러 갔는데 미숙과이거나 딸기가 아닌 경우. 6.2 정의(`unripe`→`ripe` / `ripe` 판정 수)는 d만 센다. g도 함께 기록한다 |
| **수확 누락률** | (b + c) / (a + b + c) | 정답 `ripe` 행 중 `ripe`로 못 찾은 것. b는 숙도 오판, c는 아예 못 찾음 |
| 헛탐지 | g, h (정답 배경 행) | 딸기가 아닌 것을 딸기로 본 경우. 4.5의 6번(배경 이미지 추가) 효과는 이 칸으로 판단 |
| 놓침 | c, f (예측 배경 열) | 딸기를 못 찾은 경우. 크기(4.4)나 가림 문제 |

- **conf를 0.5로 지정해 val을 따로 돌린다.** 설치된 `ultralytics 8.4.233` 코드에서 확인한 사실:
  - `detect/val.py:322`는 혼동 행렬에 `self.args.conf`를 그대로 넘긴다. `yolo val`의 conf 기본값은 **0.001**(`engine/validator.py:146`)이라 기본 `confusion_matrix.png`는 헛탐지가 아주 많게 나온다.
  - 매칭 IoU는 0.5 고정이고, conf가 큰 예측부터 1:1로 매칭한다(클래스 무관 매칭이라 숙도 혼동도 센다).
  - 따라서 **mAP용(기본 conf)과 혼동 행렬용(`conf=0.5`)으로 val을 두 번** 돌린다. conf 0.5에서 잰 mAP는 실제보다 낮으므로 쓰지 않는다.
  - 차이 두 가지: 필터가 `conf > 0.5`라서 CP3의 `≥`와 경계값 하나가 다르다. 행렬 방향이 [예측, 정답]이라 위 표(행 = 정답)와 가로세로가 반대다.
- 행 정규화(정답 기준, 재현율 쪽)와 열 정규화(예측 기준, 정밀도 쪽)를 둘 다 저장한다. 오수확률은 열 기준, 누락률은 행 기준이다.
- 임계값 민감도(6.2 마지막 행)는 conf 0.3, 0.4, 0.5, 0.6, 0.7에서 이 행렬을 다시 계산해 d, b + c의 변화를 본다.

### 6.3 3D 파지점 지표 (D4 imanlab RGB-D, 7장 Isaac Sim 정답)

| 지표 | 정의 | 목표 (제안값) |
|---|---|---|
| 파지점 3D 오차 | 흐름도 H21~H23 방식(박스 가운데 50% 깊이 median + 반지름 보정)으로 구한 점 vs 정답 열매 중심 (mm) | 중앙값 ≤ 5 mm (흐름도 4.2.6) |
| 유효 깊이 비율 | H22 통과 비율 | ≥ 95 % |

D4에서는 정답 열매 중심을 마스크와 깊이로 근사한다(⚠ 근사 방법은 데이터 구조 확인 후 결정). Isaac Sim에서는 딸기 prim의 월드 좌표가 정확한 정답이다.

### 6.4 일반화 지표

| 지표 | 방법 | 판단 |
|---|---|---|
| 교차 데이터 성능 | D1+D4로 학습한 모델을 D3 `test_cross`(다른 나라·온실)로 평가 | 같은 데이터 test 대비 mAP@0.5 하락폭 ≤ 15 %p |
| 시뮬레이션 성능 | 7장에서 렌더한 Isaac Sim 테스트셋으로 평가 | 실사 test 대비 하락폭 기록 → 7장 루프의 입력 |
| 실카메라 성능 | 4.5의 7번 D455 실촬영 테스트셋으로 평가 (준비되면) | 실제 배포 성능에 가장 가까운 값. 하락폭 기록 |
| 시드 편차 | 시드 3개의 mAP 표준편차 | E2와 E0의 차이가 편차보다 커야 "개선"으로 인정 |

### 6.5 오류 원인 분석 (mAP가 낮을 때)

| 도구 | 보는 것 |
|---|---|
| **TIDE** (`tidecv`, COCO JSON 정답·예측 필요) | AP 손실을 분류 오류, 위치 오류, 분류+위치, 중복, 배경 오탐, 놓침의 6종으로 나눠 보여 줌. 예: "위치 오류"가 크면 HWD·박스 품질 문제, "분류 오류"가 크면 숙도 데이터 문제 |
| 오탐·미탐 사진 모음 | 틀린 사진 50장을 모아 눈으로 원인 분류 (가림, 역광, 반숙 등) |

### 6.6 신뢰도 보정 (선택)

CP3는 conf ≥ 0.5라는 고정 임계값을 쓰므로, conf 값이 실제 정답 확률과 맞는지 볼 가치가 있다. 탐지용 보정 지표로 **D-ECE**(Detection Expected Calibration Error), 위치까지 반영한 **LaECE**가 있다. 연구에서는 AP와 D-ECE를 함께 쓰는 관행의 문제를 지적하며 LaECE와 LRP 조합을 제안하기도 했다. 첫 학습에서는 conf 구간별 실제 정답률 그래프(신뢰도 다이어그램)만 그려 본다.

### 6.7 배포 지표

| 지표 | 방법 | 목표 (제안값) |
|---|---|---|
| 추론 지연 | ONNX Runtime GPU, 640×640, 배치 1, 100회 평균 (ms) | ≤ 30 ms (응답 예산 1 s 대비 충분히 작게) |
| PyTorch ↔ ONNX 일치 | 같은 test로 두 형식의 mAP@0.5:0.95 비교 | 차이 ≤ 0.5 %p |
| 모델 크기 | MB, 파라미터 수, GFLOPs | 기록만 |

### 6.8 결과 기록 양식

| 실험 | 시드 | mAP@0.5 | mAP@0.5:0.95 | ripe AP | 오수확률 | 누락률 | 중심 오차(px) | 교차 mAP@0.5 | 시뮬 mAP@0.5 | ONNX ms |
|---|---|---|---|---|---|---|---|---|---|---|
| E0 | 0 | | | | | | | | | |
| E1 | 0 | | | | | | | | | |
| E2 | 0 | | | | | | | | | |

- `metrics/results.csv`에는 위 열에 더해 10~70 px 구간의 오수확률·누락률·중심 오차와 그 구간 정답 수(`*_10to70`, `n_gt_10to70`)가 기록된다.

흐름도 4.5 TR5의 "모델 평가 기준 통과?"는 위 표의 목표값을 그대로 기준으로 쓴다.

---

## 7. 데이터를 토대로 Isaac Sim 딸기 모델 만들기

학습 데이터에서 뽑은 통계로 딸기 에셋을 만들고, 그 딸기를 렌더한 이미지에서 모델을 다시 평가한다. 실사와 시뮬레이션의 차이를 줄이는 루프다.

### 7.1 데이터에서 뽑을 통계

| 항목 | 출처 | 쓰임 |
|---|---|---|
| 크기 (가로·세로·깊이, m) | D6 Straw6D 라벨(0.01~0.05 m), D4 깊이 + 마스크 | 메쉬 스케일 분포 |
| 모양 (세로/가로 비, 원뿔 정도) | D2 StrawDI 마스크 윤곽 | 메쉬 프로파일 |
| 숙도별 색 (HSV 히스토그램) | D1·D3 클래스별 박스 안쪽 픽셀 | 재질(base color) 범위. `ripe`와 `unripe` 색 분포가 렌더 결과에서도 학습 데이터와 겹치는지 확인 |
| 표면 (씨앗 패턴, 광택) | D2 고해상도 크롭 | 텍스처·roughness |
| 장면 (가림 비율, 한 화면 개수, 배경) | D1·D2 통계 | Replicator 무작위화 범위 |
| 카메라 조건 | 흐름도 4.2.2 (640×640, 약 90°, 0.15~1.0 m) | 렌더 설정 |

### 7.2 제작과 검증 루프

1. 7.1 통계로 딸기 USD 에셋(메쉬 + 재질 + 시맨틱 라벨 `ripe`/`unripe`)을 만든다. 숙도별 변형을 둔다.
2. `pick_place_cube_ros.usd` 씬의 손목 카메라 설정 그대로 Replicator로 테스트 이미지 300~500장을 렌더한다(제안값). 박스 정답은 `bounding_box_2d_tight`, 3D 정답은 prim 위치로 얻는다.
3. 학습된 E2로 6.1~6.3 지표를 잰다.
4. 실사 test 대비 크게 떨어지면 6.5로 원인을 본다. 색 문제면 재질을, 크기 문제면 스케일을 고치고 2번으로 돌아간다.
5. (선택) 그래도 차이가 남으면 렌더 이미지 일부를 학습에 섞는다(1.3 방식 B). 이때 시뮬레이션 테스트셋은 학습에 쓰지 않은 것을 따로 남긴다.

D5(In-Field 6D + Isaac Sim) 논문의 도메인 무작위화 설정과 Sim-to-Real 차이 수치를 기준점으로 참고한다.

### 7.3 앙상블 판단 (2026-12-11 결정)

- 최종 판정은 Isaac Sim 평가로 내리므로, 앙상블 여부도 **7.2의 시뮬레이션 결과를 본 뒤** 정한다.
- 실사 단계에서는 계획대로 E0·E1·E2 × 시드 3개를 학습한다. 이 9개 모델을 그대로 시뮬레이션 평가에 넣는다(앙상블 후보를 따로 학습하지 않음).
- 앙상블을 검토하는 경우: 단일 모델이 시뮬레이션 기준에 못 미치고, 모델마다 틀리는 사례가 서로 다를 때. 같은 원인(텍스처·조명)으로 다 같이 틀리면 앙상블로 풀리지 않는다.
- 비용: 추론 시간이 모델 수만큼 늘고(응답 예산 1 s, 5.5), 박스 합치기(WBF 등)를 `detect_objects.py`에 직접 구현해야 한다.

---

## 8. 배포 (흐름도 4.5 연결)

1. `yolo export model=best.pt format=onnx imgsz=640 opset=17 simplify=True`
2. 6.7 지표 확인
3. 흐름도 4.5 TR6에 따라 `model_registry`에 `model_target=DETAIL`로 등록한다. 등록할 때 `metrics`에는 6.8 표의 값을 넣는다.
4. 7단계 `perception/detect_objects.py`(H12)가 ONNX를 불러온다. 흐름도의 "YOLO + Faster R-CNN 병행"을 이 모델 하나로 바꿀지는 ⚠ 팀 합의가 필요하다.

---

## 9. 일정 제안 (순서만, 기간은 직접 조정)

| 순서 | 일 | 완료 판단 | 상태 (2026-12-11) |
|---|---|---|---|
| 1 | 2장 환경 구축 | 2.4 통과 | 완료 |
| 2 | D1, D2 다운로드·변환 (D3, D4는 이어서) + 중복 점검 (4.3) | 4.2 확인 이미지 OK, 중복 목록 정리 | D1·D2·D4 완료, D3 미확보 |
| 3 | E0 학습·평가 | 6.8 E0 행 채움 | E0 S1 학습 중 |
| 3.5 | 4.5의 2~5번 (라벨 점검·감사, 불균형, 의사 라벨링) | 보강된 데이터로 E0 재학습, 오수확률 비교 | 대기 |
| 4 | HWD·LSNet 모듈 구현 + ONNX 내보내기 시험 | 5.1의 4번 통과 | 완료 (5.1.1) |
| 5 | E1, E2 학습·평가 (시드 3개) | E2 vs E0 판정 | 대기 |
| 6 | 7장 Isaac Sim 딸기 제작·평가 루프 + 앙상블 판단(7.3) | 시뮬 지표 기록 | 대기 |
| 7 | 8장 배포 | H12에서 로드 확인 | 대기 |

## 10. 남은 확인 항목

| # | 항목 |
|---|---|
| 1 | D3, D5, D6의 라이선스 문구 (D1 CC BY 4.0, D2 비상업·재배포 금지, D4 CC-BY-NC-SA는 2026-12-11 확인) |
| 2 | D3의 다운로드 주소 (arXiv 페이지에 없음, 논문 PDF 확인) |
| 3 | D4 키포인트 5개의 의미, `SDI_annotations`(StrawDI 사진별 JSON)를 쓸지 — JSON 구조와 클래스 번호는 확인함(4.2) |
| 4 | 반숙을 `unripe`로 합칠지 (4.1) |
| 5 | H12를 "YOLO + Faster R-CNN"에서 이 모델 하나로 바꿀지 (8장) |
| 6 | 크기 구간 지표에서 10~70 px 성능이 낮으면 학습 데이터 축소 사본을 쓸지 (4.4, 최후의 수단) |
| 7 | 의사 라벨 검수 도구 (X-AnyLabeling / Label Studio / CVAT, 미조사) |

---

## 참고 자료

- LSNet 논문(CVPR 2025): https://arxiv.org/abs/2503.23135 , https://openaccess.thecvf.com/content/CVPR2025/html/Wang_LSNet_See_Large_Focus_Small_CVPR_2025_paper.html
- LSNet 가중치: https://huggingface.co/jameslahm/lsnet_t , https://huggingface.co/jameslahm/lsnet_s
- LSNet 공식 코드: https://github.com/THU-MIG/lsnet
- HWD 공식 구현: https://github.com/apple1986/HWD (`HWD.py`)
- FiftyOne Brain(중복·누수·mistakenness): https://docs.voxel51.com/brain.html , https://docs.voxel51.com/tutorials/detection_mistakes.html
- 마스크→박스 변환: https://blog.roboflow.com/convert-bboxes-masks-polygons/
- StrawDI: https://strawdi.github.io , https://zenodo.org/record/14648986
- Luke 딸기 탐지 데이터: https://zenodo.org/records/6126677
- Yurdakul 외 2026 숙도 데이터: https://arxiv.org/abs/2602.15656v1
- imanlab PP-W-R (ICRA 2022): https://re.public.polimi.it/bitstream/11311/1271683/1/paper_ICRA2022.pdf , https://arxiv.org/abs/2301.03947
- Straw6D: https://huggingface.co/datasets/lishoulun/Straw6D , https://arxiv.org/html/2410.03031v1
- In-Field 6D Pose + Isaac Sim: https://arxiv.org/pdf/2606.11381
- 탐지 보정 지표(D-ECE, LaECE, LRP): https://arxiv.org/pdf/2309.00464 , https://www.arxiv.org/pdf/2405.20459
- TIDE 오류 유형: https://ar5iv.labs.arxiv.org/html/2405.20459
- RTX 50(Blackwell) PyTorch cu128: https://discuss.pytorch.org/t/pytorch-support-for-sm120/216099 , https://discuss.pytorch.org/t/my-rtx5080-gpu-cant-work-with-pytorch/217301?page=2
