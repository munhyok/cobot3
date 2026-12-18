#!/usr/bin/env bash
# 통합 Isaac 시뮬을 띄운다 (창이 뜬다. 화면 없이 돌리려면 --headless 를 붙인다). ROS 를 source 하지 않은 터미널에서 실행.
# 사용: ./run_3x5_sim.sh [--headless]     옵션 없이 띄우면 기존 통합 실행(run_full_cycle_sim.py 기본값)과 같은 월드. Isaac 위치: ISAAC_SIM_DIR
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
I="${ISAAC_SIM_DIR:-/media/djshs2017/isaacsim/isaac-sim-5.1.0}"
exec env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST LD_LIBRARY_PATH="$I/exts/isaacsim.ros2.bridge/jazzy/lib" PYTHONUNBUFFERED=1 \
  "$I/python.sh" "$HERE/run_full_cycle_sim.py" "$@"
