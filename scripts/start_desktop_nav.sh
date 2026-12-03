#!/usr/bin/env bash
# Bring up the whole desktop-side stack in one shot.
#
# Tonight's sessions lost a lot of time to hand-starting these four things in
# four terminals, and to duplicate/stale processes left over from previous
# attempts (two RViz instances, six static_transform_publishers, an old
# bridge still holding the SDK lease). This script kills first, then starts,
# then reports what is actually running.
#
# Usage:
#   scripts/start_desktop_nav.sh            # live SLAM mapping + Nav2 (RPP)
#   scripts/start_desktop_nav.sh mppi       # live SLAM mapping + Nav2 (MPPI)
#   scripts/start_desktop_nav.sh frozen /path/to/map   # saved map + localization
#
# The Jetson side (lidar driver + udp_to_loco.py) is separate -- see
# scripts/start_jetson.sh.
WS=/home/junhyun/g1_isaac_nav_ws
LOGDIR="${WS}/logs"
mkdir -p "$LOGDIR"
MODE="${1:-live}"

# No `set -u` around these: ROS's setup.bash reads unset variables
# (AMENT_TRACE_SETUP_FILES) and would abort the script on its first line.
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
source "${WS}/install/setup.bash"
export DISPLAY="${DISPLAY:-:1}"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${WS}/bridge/cyclonedds/cyclonedds_eth1_desktop.xml"
export ROS_DOMAIN_ID=1

echo "== stopping anything already running =="
pkill -9 -f "spark_lio_mapping" 2>/dev/null
# Both flavours: frozen mode runs localization_slam_toolbox_node, live mode
# runs async_slam_toolbox_node. Killing only one of them meant switching
# between modes left the other alive, and TWO slam_toolboxes then published
# map->odom at each other -- which looks exactly like the map spontaneously
# twisting under the robot (seen 2026-09-03).
pkill -9 -f "async_slam_toolbox_node" 2>/dev/null
pkill -9 -f "localization_slam_toolbox_node" 2>/dev/null
pkill -9 -f "pointcloud_to_laserscan_node" 2>/dev/null
pkill -9 -f "nav2_planner/planner_server" 2>/dev/null
pkill -9 -f "nav2_controller/controller_server" 2>/dev/null
pkill -9 -f "nav2_smoother/smoother_server" 2>/dev/null
pkill -9 -f "nav2_behaviors/behavior_server" 2>/dev/null
pkill -9 -f "nav2_bt_navigator/bt_navigator" 2>/dev/null
pkill -9 -f "nav2_velocity_smoother/velocity_smoother" 2>/dev/null
pkill -9 -f "nav2_lifecycle_manager/lifecycle_manager" 2>/dev/null
pkill -9 -f "tf2_ros/static_transform_publisher" 2>/dev/null
pkill -9 -f "rviz2 -d ${WS}" 2>/dev/null
pkill -9 -f "click_to_goal.py" 2>/dev/null
# Both spellings, or the node survives its own launcher.
#
#   ros2 run g1_isaac_nav show_rooms        <- the wrapper
#   .../install/g1_isaac_nav/lib/g1_isaac_nav/show_rooms   <- what it execs
#
# A pattern with a SPACE matches only the wrapper; killing that leaves the
# real node running, and the next start then has two of everything
# publishing to one topic. That is what put three publishers on
# /g1_nav/room_markers and two on /g1_perception/object_markers, and it came
# back after every restart until the second pattern was added (2026-09-10).
for n in show_rooms camera_tf room_manager_gui map_once \
         reachability_server room_goal_server; do
    pkill -9 -f "g1_isaac_nav ${n}" 2>/dev/null        # the ros2 run wrapper
    pkill -9 -f "g1_isaac_nav/${n}" 2>/dev/null        # the executable itself
done
pkill -9 -f "cmd_vel_udp_sender.py" 2>/dev/null
pkill -9 -f "nav_feedback_server" 2>/dev/null
pkill -9 -f "room_goal_server" 2>/dev/null
pkill -9 -f "reachability_server" 2>/dev/null
pkill -9 -f "nav_api.py" 2>/dev/null
sleep 2

STAMP=$(date +%H%M%S)
case "$MODE" in
  live)
    echo "== live SLAM + Nav2 (RegulatedPurePursuit) =="
    nohup ros2 launch g1_isaac_nav slam_navigation_real.launch.py \
      > "${LOGDIR}/nav_${STAMP}.log" 2>&1 < /dev/null &
    ;;
  mppi)
    echo "== live SLAM + Nav2 (MPPI) =="
    nohup ros2 launch g1_isaac_nav slam_navigation_real.launch.py \
      nav_params_file:="${WS}/src/g1_isaac_nav/config/nav2_real_mppi.yaml" \
      > "${LOGDIR}/nav_${STAMP}.log" 2>&1 < /dev/null &
    ;;
  frozen)
    MAP="${2:-${WS}/maps/office}"
    echo "== frozen map (${MAP}) + localization + Nav2 =="
    nohup ros2 launch g1_isaac_nav navigation_frozen.launch.py map:="${MAP}" \
      > "${LOGDIR}/nav_${STAMP}.log" 2>&1 < /dev/null &
    ;;
  *)
    echo "unknown mode '${MODE}' (use: live | mppi | frozen <map>)"; exit 1 ;;
esac

sleep 12

echo "== cmd_vel -> UDP sender (to Jetson) =="
nohup /usr/bin/python3 "${WS}/bridge/desktop/cmd_vel_udp_sender.py" \
  > "${LOGDIR}/udp_sender_${STAMP}.log" 2>&1 < /dev/null &

echo "== named-goal interface (/g1_nav/goto_room -> /g1_nav/status) =="
# Without these two, goals published on /g1_nav/goal or /g1_nav/goto_room go
# nowhere -- nothing forwards them to Nav2, so the robot silently ignores
# "go to room X" from the GUI.
nohup ros2 run g1_isaac_nav nav_feedback_server \
  > "${LOGDIR}/nav_feedback_${STAMP}.log" 2>&1 < /dev/null &
nohup ros2 run g1_isaac_nav room_goal_server \
  > "${LOGDIR}/room_goal_${STAMP}.log" 2>&1 < /dev/null &

echo "== reachability queries (/g1_nav/check_reachable -> /g1_nav/reachable) =="
# Answers "where can I get to from here" by running Nav2's planner alone,
# without moving. An external decision module needs this to conclude that
# nothing satisfying a request is reachable, instead of walking at each
# candidate in turn to find out.
nohup ros2 run g1_isaac_nav reachability_server \
  > "${LOGDIR}/reachability_${STAMP}.log" 2>&1 < /dev/null &

echo "== JSON API for external modules (127.0.0.1:9871) =="
# Bound to loopback: there is no authentication and the port walks the robot.
# Pass NAV_API_HOST=0.0.0.0 to open it to the lab LAN.
nohup /usr/bin/python3 "${WS}/bridge/desktop/nav_api.py" \
  --host "${NAV_API_HOST:-127.0.0.1}" \
  > "${LOGDIR}/nav_api_${STAMP}.log" 2>&1 < /dev/null &

# Without this nothing publishes /g1_nav/room_markers, so RViz's "Rooms"
# display sits there empty and the zones look like they were never recorded.
# Where the camera is: base_link -> camera_color_optical_frame.
echo "== camera transform =="
nohup ros2 run g1_isaac_nav camera_tf \
  > "${LOGDIR}/camera_tf_${STAMP}.log" 2>&1 < /dev/null &

echo "== room outlines in RViz =="
nohup ros2 run g1_isaac_nav show_rooms \
  > "${LOGDIR}/show_rooms_${STAMP}.log" 2>&1 < /dev/null &

# The map RViz actually shows. slam_toolbox republishes the whole grid on a
# timer even in localization mode, and RViz re-uploads the texture every time,
# so the map blinks at that rate. This relay forwards /map to /map_once only
# when the contents change -- one message for a frozen map, latched, no blink.
# It was started by hand until now, and a restart that forgot it left RViz
# with no map at all: the zone outlines and the laser scan draw, so the window
# looks alive and only the floor plan is missing (2026-09-12).
echo "== map relay for RViz (/map -> /map_once) =="
nohup /usr/bin/python3 "${WS}/bridge/desktop/map_once.py" \
  > "${LOGDIR}/map_once_${STAMP}.log" 2>&1 < /dev/null &

echo "== single-click goal helper =="
nohup /usr/bin/python3 "${WS}/bridge/desktop/click_to_goal.py" \
  > "${LOGDIR}/click_to_goal_${STAMP}.log" 2>&1 < /dev/null &

sleep 3

echo
echo "== running =="
pgrep -af "spark_lio_mapping|slam_toolbox|pointcloud_to_laserscan|planner_server|controller_server|bt_navigator|velocity_smoother|rviz2|click_to_goal|cmd_vel_udp_sender|nav_feedback_server|room_goal_server|reachability_server|world_event_server|nav_api|show_rooms|camera_tf|object_map_projector" \
  | sed 's/ --ros-args.*//' | sed 's|/opt/ros/jazzy/lib/||; s|'"${WS}"'/||'
echo
echo "logs: ${LOGDIR}/*_${STAMP}.log"
echo "stop (cancel goal, stay standing): bridge/desktop/stop.sh"
echo "estop (damp robot):                bridge/desktop/estop.sh"
