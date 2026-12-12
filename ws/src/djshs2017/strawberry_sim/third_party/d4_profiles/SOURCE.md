# D4 정규화 형상 프로파일

원본: Intelligent Manipulation Lab, https://github.com/imanlab/strawberry-pp-w-r-dataset

Tafuro, Alessandra; Adewumi, Adeayo; Parsa, Soran; Amir, Ghalamzan E.; Debnath, Bappaditya.
“Strawberry picking point localization ripeness and weight estimation.” ICRA 2022, pp. 2295–2302.

원본 README는 **CC-BY-NC-SA** 및 무료 비상업 이용을 명시합니다. 라이선스 버전 번호는 기재하지 않습니다.
이 프로파일과 이를 사용한 형상은 원본의 저자 표시·비상업·동일조건변경허락 조건을 따라 취급해야 합니다.
이 조건이 프로젝트의 독립적인 코드 전체에 적용된다고 주장하는 것은 아닙니다.

## 생성 과정과 한계

- 원본 Drive 폴더: https://drive.google.com/drive/folders/1meEKYLgdQpUgkpeqM6VgzHmJg0gNTCx0
- `2.zip`의 RGB 109장, 개체 윤곽 265개에서 영상 경계와 작은 윤곽을 제외한 238개를 피팅했습니다.
- PCA 축에 정렬한 윤곽에 기존 생성기의 `r(t)=R*t^p*(1-t)^q` 정규화 프로파일을 맞췄습니다.
- 피팅 IoU ≥ 0.85, 반경 대비 프로파일 RMSE < 0.12인 **199개**만 수록했습니다.
- 폭넓은 쪽을 어깨로 가정했습니다. p/q/종횡비는 관측 방향과 가림에 영향을 받으며, 같은 과실의 여러 관측이 포함될 수 있습니다. 실제 개체 분포를 대표한다고 보장하지 않습니다.
- 절대 길이/무게는 이 2D 표본에서 학습하지 않았습니다. 런타임 크기는 생육 모델의 최종 중량과 사용자가 정한 밀도로 결정합니다.
- 뒤쪽은 회전 대칭으로 추정합니다. 비대칭/쌍과의 정밀 3D 스캔을 대신하지 않습니다. 수정률에 따른 추가 굴곡은 기존 생육 모델의 가정입니다.
- `2.zip`과 `3.zip`에서 같은 번호가 같은 사진을 의미하지 않았으므로 번호로 서로의 라벨을 연결하지 않았습니다.
- 원본 이미지/마스크/점군은 이 디렉터리에 포함하지 않습니다.

원본 ZIP SHA-256: `de26b5d0415c165767ec6fa8df9aae842ad5e447ba88709871af40a72d306d86`.
프로파일 JSON에는 원본/피팅 결과 해시와 각 윤곽의 참조 위치를 기록했습니다.

## 물리 모델

질량은 씨 홈이 없는 고정 해상도 몸체의 부피 적분 × 밀도입니다. 최종 중량에 맞춘 뒤 생육 선형 배율 s를 적용해 질량이 s³, 관성이 s⁵에 따라 변합니다. 꽃받침과 절단 과경의 추가 질량은 생략합니다. 질량중심은 강체 원점인 절단점 기준으로 옮겨 USD에 기록합니다.

충돌체는 고정 해상도 매끈한 메시의 convex hull 근사입니다. 입력은 226 정점이며 실제 cooking의 hull 정점 한도는 64로 지정합니다. 씨 홈과 비볼록한 세부 굴곡은 충돌에 재현하지 않습니다. 접촉 여유는 현재 과실 크기에 비례합니다.

물리 속성 기준: [OpenUSD MassAPI](https://openusd.org/dev/api/class_usd_physics_mass_a_p_i.html),
[NVIDIA PhysX collision offsets](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/107.2/dev_guide/schemas/physxschema.html).
