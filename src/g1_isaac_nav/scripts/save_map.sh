#!/usr/bin/env bash
# Save the current slam_toolbox map in BOTH formats while a mapping session
# (mapping_real.launch.py) is running:
#   1. serialized posegraph (<name>.posegraph + <name>.data)
#      -> what navigation_frozen.launch.py / slam_toolbox localization needs
#   2. occupancy grid (<name>.pgm + <name>.yaml)
#      -> for nav2 map_server, if ever needed
#
# Usage: ./save_map.sh [/absolute/base/path/without/extension]
#        default: /home/junhyun/g1_isaac_nav_ws/maps/office
# No `-u`: ROS's setup.bash reads unset variables (AMENT_TRACE_SETUP_FILES)
# and would abort the script before it ever calls the service.
set -eo pipefail

TARGET="${1:-/home/junhyun/g1_isaac_nav_ws/maps/office}"

source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
  source "$HOME/ros2_ws/install/setup.bash"
fi
if [ -f /home/junhyun/g1_isaac_nav_ws/install/setup.bash ]; then
  source /home/junhyun/g1_isaac_nav_ws/install/setup.bash
fi
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/junhyun/g1_isaac_nav_ws/bridge/cyclonedds/cyclonedds_eth1_desktop.xml
export ROS_DOMAIN_ID=1

mkdir -p "$(dirname "$TARGET")"

echo "[save_map] Serializing posegraph to ${TARGET}.posegraph/.data ..."
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$TARGET'}"

echo "[save_map] Saving occupancy grid to ${TARGET}.pgm/.yaml ..."
ros2 run nav2_map_server map_saver_cli -f "$TARGET"

echo "[save_map] Done. Files at: $(dirname "$TARGET")"
ls -l "$TARGET".* 2>/dev/null || true
