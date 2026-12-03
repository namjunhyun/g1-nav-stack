#!/usr/bin/env bash
# Live window showing the camera stream with the verifier's detections drawn.
# Needs realsense_rgb_stream.py on the Jetson and object_verifier on the desktop.
WS=/home/junhyun/g1_isaac_nav_ws
export DISPLAY="${DISPLAY:-:1}"
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "${WS}/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${WS}/bridge/cyclonedds/cyclonedds_eth1_desktop.xml"
export ROS_DOMAIN_ID=1
exec /usr/bin/python3 "${WS}/bridge/desktop/object_view.py"
