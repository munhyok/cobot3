"""E0/E1/E2 × S1/S2 학습 스크립트 (실험 설계 5.1, 학습 단계 5.2).

실험 구성 (5.1)
  E0  YOLOv8s (COCO 사전 학습 가중치, models/yolov8s.pt)
  E1  LSNet-T 백본 + YOLOv8s 넥·헤드 (models/lsnet_yolov8s.yaml)
  E2  E1 + 넥 하향 stride-2 Conv → HWD (models/lsnet_hwd_yolov8s.yaml)

학습 단계 (5.2)
  S1  datasets/s1.yaml (단일 클래스 strawberry 탐지), epochs 100, lr0 0.01
  S2  datasets/s2.yaml (ripe/unripe 분류 + 키포인트 포즈), epochs 150, lr0 0.002
      포즈 구조(EXPS_POSE)에 동일 exp·seed의 S1 best.pt 가중치를 전이하여 시작 (설계 5.3)

산출물 경로: runs/train/<exp>_<stage>_seed<seed>/  (weights/best.pt, results.csv, 학습 그래프 등)

실행 예시:
  python train/train.py --exp E0 --stage S1 --seed 0
  python train/train.py --exp E0 --stage S2 --seed 0          # 동일 exp·seed S1 best.pt에서 자동 시작
  python train/train.py --exp E2 --stage S1 --seed 1 --batch 8
  python train/train.py --exp E0 --stage S2 --seed 0 --balance  # 클래스 균형 (train/balance.yaml) → E0_S2_seed0_bal
"""
from __future__ import annotations  # 타입 힌트 문자열 지연 평가(전방 참조 허용)

import argparse
import sys
from pathlib import Path

import yaml
from ultralytics import YOLO

# 프로젝트 공통 경로 상수(데이터셋, 모델 파일, 루트, 학습 결과 디렉터리)
from strawberry_common import DATASETS, MODELS, ROOT, RUNS, WEIGHTS

# 하이퍼파라미터 기본 설정 파일 경로
HYP = ROOT / "train" / "hyp.yaml"
# --balance 설정 (오버샘플링·복제분 강한 증강·Focal Loss·patience, S2 전용)
BALANCE = ROOT / "train" / "balance.yaml"

# S1(탐지) 실험별 시작 모델(.pt 가중치 또는 .yaml 모델 정의) 매핑
EXPS = {
    "E0": WEIGHTS / "yolov8s.pt",
    "E1": MODELS / "lsnet_yolov8s.yaml",
    "E2": MODELS / "lsnet_hwd_yolov8s.yaml",
}

# S2(포즈/키포인트) 실험별 모델 구조 yaml 매핑 (설계 5.3)
EXPS_POSE = {
    "E0": MODELS / "yolov8s_pose_strawberry.yaml",
    "E1": MODELS / "lsnet_pose_yolov8s.yaml",
    "E2": MODELS / "lsnet_hwd_pose_yolov8s.yaml",
}

# 학습 단계별 데이터셋 및 기본 학습 파라미터(에폭, 초기 학습률)
STAGES = {
    "S1": dict(data=DATASETS / "s1.yaml", epochs=100, lr0=0.01),
    "S2": dict(data=DATASETS / "s2.yaml", epochs=150, lr0=0.002),
}


def run_name(exp, stage, seed):
    """실험·단계·시드 조합으로 표준 실행 디렉터리명을 생성한다."""
    return f"{exp}_{stage}_seed{seed}"


def build_s2_model(exp: str, start: Path) -> YOLO:
    """S2 학습용 YOLO 모델을 구성한다.

    - start가 .yaml/.yml이면 구조 검증·점검용으로 해당 yaml에서 직접 모델을 생성한다.
    - start가 .pt 가중치면 EXPS_POSE[exp] 포즈 모델 구조를 만든 뒤 S1 가중치를 로드한다.
      S1은 객체 탐지 단계이므로 키포인트 예측 가지(Pose cv4 등 신규/불일치 레이어)는 초기화 상태로 남는다.
    """
    start = Path(start)
    if start.suffix in (".yaml", ".yml"):
        return YOLO(str(start))
    from ultralytics.utils.torch_utils import intersect_dicts

    # 포즈 구조 yaml로 모델 인스턴스를 만든 뒤 S1 체크포인트 가중치 이식
    model = YOLO(str(EXPS_POSE[exp])).load(str(start))
    # 실제 전이된 파라미터 개수를 집계하기 위해 S1 모델과 포즈 모델의 state_dict 비교
    src = YOLO(str(start)).model.float().state_dict()
    dst = model.model.state_dict()
    print(f"[{exp} S2] S1에서 옮긴 가중치 {len(intersect_dicts(src, dst))}/{len(dst)} (시작: {start})")
    return model


def main(a):
    """CLI 인자를 바탕으로 S1 또는 S2 학습을 검증하고 실행한다."""
    # 단계별 기본 설정 복사 후 사용자 지정 --data가 있으면 덮어씀
    if a.balance and a.stage != "S2":
        sys.exit("--balance는 S2 전용 (S1은 strawberry 1클래스라 균형 맞출 클래스가 없음)")
    st = dict(STAGES[a.stage])
    if a.data:
        st["data"] = Path(a.data)
    # 데이터셋 yaml 존재 여부 확인(없으면 분할 생성 스크립트 안내 후 종료)
    if not Path(st["data"]).exists():
        sys.exit(f"{st['data']} 없음 → data/build_splits.py 먼저 실행")

    # 결과 저장 루트 및 실행 폴더명 결정
    project = Path(a.project) if a.project else RUNS / "train"
    name = a.name or run_name(a.exp, a.stage, a.seed) + ("_bal" if a.balance else "")
    # 기존 동일 이름 폴더가 있으면 덮어쓰기 방지를 위해 종료
    if (project / name).exists():
        sys.exit(f"{project / name} 가 이미 있음. 지우거나 --name으로 다른 이름 지정")

    # 단계별 시작 가중치/모델 파일 결정 (--weights 미지정 시 기본값 사용)
    if a.stage == "S1":
        start = Path(a.weights) if a.weights else EXPS[a.exp]
    else:
        # S2 기본값: 동일한 exp와 seed로 학습된 S1의 best.pt
        start = Path(a.weights) if a.weights else project / run_name(a.exp, "S1", a.seed) / "weights" / "best.pt"
    if not start.exists():
        sys.exit(f"시작 가중치/설정 없음: {start}")
    print(f"[{name}] 시작: {start}\n          데이터: {st['data']}")

    # hyp.yaml 로드 후 단계 기본값(epochs, lr0) 및 CLI 오버라이드(--epochs, --batch) 병합
    hyp = yaml.safe_load(HYP.read_text())
    over = {k: v for k, v in dict(epochs=a.epochs, batch=a.batch).items() if v is not None}
    cfg = {**hyp, "epochs": st["epochs"], "lr0": st["lr0"], **over}
    trainer = None
    if a.balance:
        from balance import BalancedPoseTrainer  # train/ 폴더 (스크립트 위치가 sys.path에 들어감)

        bal = yaml.safe_load(BALANCE.read_text())
        cfg["patience"] = bal["patience"]
        BalancedPoseTrainer.balance = bal
        trainer = BalancedPoseTrainer
        print(f"[{name}] --balance: {BALANCE.name} {bal}")

    # 단계에 맞춰 모델 생성 후 Ultralytics 학습 실행
    model = YOLO(str(start)) if a.stage == "S1" else build_s2_model(a.exp, start)
    model.train(data=str(st["data"]), project=str(project), name=name, seed=a.seed, device=a.device,
                workers=a.workers, trainer=trainer, **cfg)


if __name__ == "__main__":
    # CLI 인자 파서 정의
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--exp", required=True, choices=list(EXPS))  # 실험군 선택 (E0, E1, E2)
    ap.add_argument("--stage", required=True, choices=list(STAGES))  # 학습 단계 선택 (S1, S2)
    ap.add_argument("--seed", type=int, default=0)  # 난수 시드
    ap.add_argument("--weights", help="시작 가중치 직접 지정 (기본: S1은 EXPS, S2는 같은 exp·seed의 S1 best.pt)")
    ap.add_argument("--epochs", type=int, help="hyp/STAGES 대신 쓸 epoch 수")
    ap.add_argument("--batch", type=int)  # 배치 크기 오버라이드
    ap.add_argument("--device", default="0")  # 학습 디바이스(GPU 인덱스 또는 cpu)
    ap.add_argument("--workers", type=int, default=8)  # 데이터 로더 워커 수
    ap.add_argument("--name", help="실행 이름 (기본 <exp>_<stage>_seed<seed>)")
    ap.add_argument("--data", help="데이터 yaml 직접 지정 (기본: S1은 datasets/s1.yaml, S2는 s2.yaml)")
    ap.add_argument("--project", help="결과 상위 폴더 (기본 runs/train)")
    ap.add_argument("--balance", action="store_true",
                    help="S2 클래스 균형: unripe 이미지 오버샘플링·복제분 강한 기하 증강·Focal Loss·patience (train/balance.yaml)")
    main(ap.parse_args())