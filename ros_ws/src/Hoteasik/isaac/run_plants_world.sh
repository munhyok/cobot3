#!/usr/bin/env bash
# strawberry_plants_world.py 실행기: Isaac Sim 내장 ROS 2 Jazzy 라이브러리로 ROS 2 브리지를 켠다.
# 환경 변수는 이 프로세스에만 적용한다 (~/.bashrc 는 건드리지 않는다).
#
# 실행: ./run_plants_world.sh [--seed N]   (이 터미널에서는 /opt/ros/jazzy 를 source 하지 않는다)
set -euo pipefail

ISAAC_ROOT="${ISAAC_ROOT:-$HOME/isaacsim}"
BRIDGE_LIB="$ISAAC_ROOT/exts/isaacsim.ros2.bridge/jazzy/lib"

# 시스템 ROS (Python 3.12) 가 source 돼 있으면 Isaac (Python 3.11) 과 충돌한다
if [[ -n "${AMENT_PREFIX_PATH:-}" ]]; then
    echo "경고: 이 터미널에 /opt/ros/jazzy 가 source 돼 있다. 새 터미널에서 실행하는 것을 권한다." >&2
fi

export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export PYTHONUNBUFFERED=1   # tee 로 넘겨도 print (TF 명령·트리거) 가 바로 나오게
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:-}:$BRIDGE_LIB"

cd "$(dirname "$(readlink -f "$0")")"
exec "$ISAAC_ROOT/python.sh" strawberry_plants_world.py "$@"
