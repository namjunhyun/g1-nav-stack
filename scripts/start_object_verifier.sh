#!/usr/bin/env bash
# YOLO-World object verification against the RealSense stream (UDP 5600).
# Start bridge/jetson/realsense_rgb_stream.py on the Jetson first.
#
# No `set -u`: ROS's setup.bash reads unset variables and would abort.
WS=/home/junhyun/g1_isaac_nav_ws
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "${WS}/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${WS}/bridge/cyclonedds/cyclonedds_eth1_desktop.xml"
export ROS_DOMAIN_ID=1
# Ask for something as soon as the node is up, unless the caller named a
# class themselves. The detector publishes nothing until it is told what to
# look for, and a restart silently drops the standing request: the viewer goes
# blank, every check reports absent, and it reads exactly like the detector
# broke. It cost a session (2026-09-08) -- YOLO was finding the chair at 0.84
# confidence the whole time, with nothing subscribed to say so.
WATCH="${WATCH_CLASS:-chair,backpack}"
if [ -n "$WATCH" ]; then
  (
    sleep 12
    for _ in 1 2 3; do
      ros2 topic pub -1 /g1_perception/verify_object_request \
          std_msgs/msg/String "{data: '${WATCH}'}" >/dev/null 2>&1 && break
      sleep 4
    done
    echo "  standing request: ${WATCH}  (WATCH_CLASS= to disable)"
  ) &
fi

# Measured defaults, 2026-09-11. The caller can still override either by
# passing its own --ros-args, which land after these and win.
#
#   device   cuda:0. The CPU default cost 3.1 fps against 9-10 on the GPU,
#            and inference is 15 ms there against about 320 on the CPU. The
#            device-mismatch bug that made CPU the safe default is handled:
#            _ensure_classes() moves the model back after set_classes().
#   infer_hz 15, matching the streamer. The pull waits 0.9 of ITS OWN
#            interval, so a node polling slower than the camera also sizes
#            that wait off the wrong number and loses frames twice over.
DEV="${VERIFIER_DEVICE:-cuda:0}"
HZ="${VERIFIER_HZ:-15.0}"
exec ros2 run g1_isaac_nav object_verifier \
    --ros-args -p device:="$DEV" -p infer_hz:="$HZ" -- "$@"
