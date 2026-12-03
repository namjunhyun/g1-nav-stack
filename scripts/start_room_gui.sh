#!/usr/bin/env bash
# Room Manager GUI: define/visualize/drive-to named rooms.
#
# Separate from start_desktop_nav.sh because it is an operator tool, not
# part of the navigation stack -- you generally want it to survive stack
# restarts while tuning.
#
# No `set -u`: ROS's setup.bash reads unset variables and would abort.
WS=/home/junhyun/g1_isaac_nav_ws
export DISPLAY="${DISPLAY:-:1}"
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "${WS}/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${WS}/bridge/cyclonedds/cyclonedds_eth1_desktop.xml"
export ROS_DOMAIN_ID=1

pkill -9 -f "room_manager_gui" 2>/dev/null
sleep 1
exec ros2 run g1_isaac_nav room_manager_gui
