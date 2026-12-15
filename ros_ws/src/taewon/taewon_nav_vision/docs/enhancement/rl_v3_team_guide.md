# M0609 수확·회수 강화학습(v3.2) 2-PC 병렬 진행 가이드 (팀 공유용)

> **상세 설계서**: [rl_design_v3.md](file:///home/rokey/cobot3-taewon/ros_ws/src/taewon/taewon_nav_vision/docs/enhancement/rl_design_v3.md)  
> **기준 통합 씬**: [final_test.usd](file:///home/rokey/cobot3-taewon/world/integration/final_test.usd)  
> **작성일**: 2026-12-15

---

## 1. 핵심 구조 요약 (`RL + 휴리스틱/Rule-based IK` 하이브리드)

* **로봇 & 물리 환경**: `MiR250 + 아웃리거 4개 + M0609 + 커스텀 그리퍼(스펀지/니퍼)` 결합 로봇 + 탄성 조인트가 적용된 물리 줄기·딸기 풀(매 에피소드 위치·길이·기울기·크기 랜덤 생성)
* **역할 분담**:
  1. **RL (병렬 PPO, `8~12대`)**: ① 방해 딸기·줄기 회피 접근 → ② 베드 밖 안전 구역까지 무충돌 회수
  2. **휴리스틱 Phase Coordinator**: 목표 정렬 시 팔 이동을 동결하고 스펀지로 줄기를 잡아 절단(`finger_joint >= 1.130 rad`) 및 회수 중 파지 잠금 유지
  3. **Rule-based IK 적재**: 안전 회수 완료 후 상공 경유점을 거쳐 적재로봇(`/World/Robot_Harvest/MiR250`) 위 상자(`empty_harvest_0`)에 투하

---

## 2. 2-PC 역할 분담 및 진행 순서 (PC 1: 태원 / PC 2: 태호)

### 1단계: PC 1 코드 구현 및 Git Push
1. RL 환경·학습·검증 코드 구현 (`isaac_ws/isaacpjt/taewon/rl/`):
   * `harvest_retract_env.py`, `harvest_retract_vec_env.py`, `train_v3.py`, `verify_v3.py`
2. PC 1에서 보상 단조성 · 물리 절단/회수 스모크 테스트 통과 확인
3. 작업 브랜치에 **Commit & Push**

---

### 2단계: PC 2(태호) Git Pull 및 사전 준비 (최초 1회)
1. 해당 브랜치 `git pull` 받기
2. Isaac Sim 내장 파이썬에 RL 패키지 설치 (미설치 시):
   ```bash
   ~/isaacsim/python.sh -m pip install gymnasium stable-baselines3 tensorboard scipy
   ```
3. 환경 정상 동작 확인 (스모크 테스트 1회 실행):
   ```bash
   ~/isaacsim/python.sh isaac_ws/isaacpjt/taewon/rl/verify_v3.py --smoke-only
   ```

---

### 3단계: 1차 동시 학습 및 기준선 측정 *(예상 ~20~28분)*

| 담당 | 실행 작업 | 목적 |
| :--- | :--- | :--- |
| **PC 1** | `Stage 1` (접근+절단 기본) → `Stage 2` (군집 회피+절단) | 접근·절단 핵심 정책 생성 (`stage2.zip`, `stage2_vecnorm.pkl`) |
| **PC 2 (태호)** | **동시에** `Baseline 1/2 (100시드)` 측정 + `Stage 3` (무충돌 회수 집중) | 학습 전 기준선 수치 확보 및 회수 보상/궤적 선행 검증 |

* **TensorBoard 실시간 확인 (양쪽 PC 동일)**:
  ```bash
  ~/isaacsim/python.sh -m tensorboard.main --logdir ~/cobot3-taewon/isaac_ws/isaacpjt/taewon/rl/tb_logs --port 6006
  ```

---

### 4단계: Stage 4 통합 학습 및 최종 모델 선발 *(예상 ~20~25분)*

1. **체크포인트 공유 (PC 1 → PC 2)**:
   * PC 1의 `Stage 2`가 통과 기준(`val/success_rate >= 85%`)을 넘기면 아래 **2개 파일 1세트**를 PC 2에 전달한다:
     * `isaac_ws/isaacpjt/taewon/rl/models/stage2.zip`
     * `isaac_ws/isaacpjt/taewon/rl/models/stage2_vecnorm.pkl`
2. **동시 Stage 4 학습** (`Approach → Cut → Retract` 전 주기 연결 + 도메인 랜덤화):
   * **PC 1**: `seed=0` (기본 설정)으로 `Stage 4` 학습
   * **PC 2**: `seed=1` (보상/학습률 변형 설정)으로 `Stage 4` 동시 학습
3. **최종 100 고정 시드(`seed=1000~1099`) 평가 및 선발**:
   * 두 PC 모두 동일한 테스트 시드 100회에서 `전 주기 성공률`, `접근/회수 충돌률`, `파지 낙하율`, `소요 스텝`을 측정해 **Baseline 대비 통계적 유의성(`p < 0.05`)과 성능이 가장 우수한 모델 1종을 최종 채택**한다.

---

## 3. 예상 총 소요 시간 및 주의사항

* **총 예상 소요 시간**: **약 40 ~ 55분** (1대 단독 진행 시 약 60~80분, 튜닝 포함 시 약 2시간+)
* **필수 동기화 규칙**:
  1. 두 PC는 항상 동일한 Git 커밋과 동일한 USD/URDF 에셋을 사용한다.
  2. 모델 전달 시 반드시 **`.zip`과 `_vecnorm.pkl`을 함께** 전달한다. (정규화 통계 누락 시 성능 급락)
  3. 최종 비교는 반드시 동일 시드 `seed=1000~1099` (100회)로 진행한다.
