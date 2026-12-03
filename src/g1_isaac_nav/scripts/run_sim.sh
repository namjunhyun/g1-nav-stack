#!/usr/bin/env bash
set -euo pipefail

ISAACLAB_ROOT="${ISAACLAB_ROOT:-/home/junhyun/IsaacLab}"
PACKAGE_ROOT="/home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav"

# Isaac Sim 5.1 bundles Jazzy for Python 3.11. Remove system ROS Python
# paths while retaining only the bridge extension shared libraries.
exec env \
  -u CONDA_PREFIX \
  -u CONDA_DEFAULT_ENV \
  -u AMENT_PREFIX_PATH \
  -u COLCON_PREFIX_PATH \
  -u CMAKE_PREFIX_PATH \
  -u PYTHONPATH \
  -u CYCLONEDDS_URI \
  TERM=xterm \
  ROS_DISTRO=jazzy \
  ROS_VERSION=2 \
  ROS_PYTHON_VERSION=3 \
  LD_LIBRARY_PATH=/home/junhyun/Downloads/isaac_sim/exts/isaacsim.ros2.bridge/jazzy/lib \
  RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  "${ISAACLAB_ROOT}/isaaclab.sh" -p "${PACKAGE_ROOT}/sim/g1_lidar_nav.py" "$@"
