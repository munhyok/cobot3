#!/usr/bin/env bash
# Launcher for M0609 harvest unit tests with Isaac Sim 5.1 built-in ROS2 Jazzy libraries
set -e
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH}:/home/ubuntu/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec /home/ubuntu/isaacsim/python.sh "${SCRIPT_DIR}/run_harvest_unit_test.py" --ros2 "$@"
