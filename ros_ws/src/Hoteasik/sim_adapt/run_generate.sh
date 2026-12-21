#!/usr/bin/env bash
# generate_synth.py 실행기: Isaac Sim 내장 Python 으로 온실 합성 데이터 headless 생성 (ROS 2 불필요).
# 환경 변수는 이 프로세스에만 적용한다 (~/.bashrc 는 건드리지 않는다).
#
# 실행: ./run_generate.sh --mode train|val|test [--scenes N] [--views M] [--out 폴더]
set -euo pipefail

ISAAC_ROOT="${ISAAC_ROOT:-$HOME/isaacsim}"

# 시스템 ROS (Python 3.12) 가 source 돼 있으면 Isaac (Python 3.11) 과 충돌할 수 있다
if [[ -n "${AMENT_PREFIX_PATH:-}" ]]; then
    echo "경고: 이 터미널에 /opt/ros/jazzy 가 source 돼 있다. 새 터미널에서 실행하는 것을 권한다." >&2
fi

export PYTHONUNBUFFERED=1   # tee 로 넘겨도 진행 출력이 바로 나오게

cd "$(dirname "$(readlink -f "$0")")"
exec "$ISAAC_ROOT/python.sh" generate_synth.py "$@"
