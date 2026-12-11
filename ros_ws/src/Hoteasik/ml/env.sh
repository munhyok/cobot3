# 딸기 ML (cobot3 판) 환경: 이 터미널에만 적용한다 (~/.bashrc 는 건드리지 않는다).
#   source ~/Desktop/cobot3/ros_ws/src/Hoteasik/ml/env.sh
# - 코드: 이 폴더 (STRAWBERRY_ML)
# - 데이터·결과(raw, datasets, runs, metrics, logs, models/yolov8s.pt)와 .venv: STRAWBERRY_ML_DATA (기본 ~/strawberry_ml)
# .venv 의 strawberry_ml.pth 가 ~/strawberry_ml 을 sys.path 에 넣으므로, PYTHONPATH 로 이 폴더를 먼저 둔다.
if [ -n "${BASH_SOURCE[0]:-}" ]; then _ml_src="${BASH_SOURCE[0]}"; else _ml_src="${(%):-%x}"; fi
export STRAWBERRY_ML="$(cd "$(dirname "$_ml_src")" && pwd)"
unset _ml_src
export STRAWBERRY_ML_DATA="${STRAWBERRY_ML_DATA:-$HOME/strawberry_ml}"
export PYTHONPATH="$STRAWBERRY_ML:$STRAWBERRY_ML/models${PYTHONPATH:+:$PYTHONPATH}"
source "$STRAWBERRY_ML_DATA/.venv/bin/activate"
mkdir -p "$STRAWBERRY_ML_DATA/logs"
echo "STRAWBERRY_ML=$STRAWBERRY_ML"
echo "STRAWBERRY_ML_DATA=$STRAWBERRY_ML_DATA"
