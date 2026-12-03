#!/bin/bash
# Exercise the external-facing interface without the robot, a map, or Nav2.
#
# A mock stands in for Nav2's navigate_to_pose and compute_path_to_pose action
# servers, so every outcome an external decision module has to handle -- goal
# reached, no path, blocked mid-walk, TF error, cancel -- can be produced on
# demand instead of waited for on hardware.
#
#   ./run_tests.sh              navigation + API (fast, ~1 min)
#   ./run_tests.sh --perception also the detector (loads YOLO, ~3 min)
#   ./run_tests.sh --perception scene.png    also test a positive detection
#
# No `set -u`: ROS's setup.bash reads unset variables and would abort on line 1.
set -o pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

# An isolated domain, so a stack running on this machine is neither disturbed
# by the mock nor mistaken for it.
export ROS_DOMAIN_ID=${TEST_DOMAIN_ID:-77}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset CYCLONEDDS_URI          # the repo's interface-pinned config is for the robot LAN

# conda's python shadows the one rclpy was built against.
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v miniconda | paste -sd:)
PY=/usr/bin/python3

PIDS=()
cleanup() {
    # Kill the process GROUP, not the pid. `ros2 run <pkg> <exe>` is a wrapper
    # that execs the node as a child: killing the wrapper leaves the node
    # running. Those orphans stay on the test domain and are discovered by the
    # NEXT run, which then sees two of every node -- two room_goal_servers
    # answering one goal, a decision module that fires before the test harness
    # has subscribed. That produced seven "failures" in the collaborator e2e
    # suite that were entirely test pollution (2026-09-03).
    for p in "${PIDS[@]}"; do kill -TERM -"$p" 2>/dev/null; done
    sleep 1
    for p in "${PIDS[@]}"; do kill -KILL -"$p" 2>/dev/null; done
    # Anything the tests spawned themselves (the gstreamer test source).
    ps -eo pid,args | awk '/[g]st-launch-1.0/{print $1}' | xargs -r kill 2>/dev/null
    wait 2>/dev/null
}
trap cleanup EXIT

start() {   # start <logfile> <command...>
    local log="$1"; shift
    # setsid puts the job in its own process group so cleanup can take the
    # whole tree down in one signal.
    setsid "$@" > "$log" 2>&1 &
    PIDS+=($!)
}

RC=0
BROKEN=()
# `"$PY" test_x.py || RC=1` records that something failed but not what. A suite
# that CRASHES prints no tally at all, so every per-suite line still reads
# "0 failed" and only the exit code disagrees -- which is how a
# crashing suite once hid behind nine green suites (2026-09-07). Name them at the end.
runtest() {   # runtest <name> <command...>
    local name="$1"; shift
    "$@" || { RC=1; BROKEN+=("$name"); }
}

# A leftover nav_api from an earlier run keeps the port and answers with a
# dead rclpy context, so the suite would silently test a corpse and report
# "publisher's context is invalid" for every command.
# Same reasoning as the 9871 guard below, for the nodes themselves: a
# survivor from a previous run is indistinguishable from this run's own node
# and silently doubles every topic.
# Restricted to processes on the TEST domain. This sweep used to match on the
# command line alone, which is domain-blind: the operator's live stack runs the
# same executables on ROS_DOMAIN_ID=1, so running the suite silently killed
# nav_feedback_server, room_goal_server, reachability_server,
# nav_api and click_to_goal out from under a robot session. That was diagnosed
# twice as "the interface nodes died again" before the cause was found
# (2026-09-10). A process's domain is in its environment, so read it there.
STRAY=$(ps -eo pid,args --no-headers | grep -E \
    "g1_isaac_nav/(nav_feedback_server|room_goal_server|reachability_server)|mock_nav2\.py|click_to_goal\.py|static_transform_publisher --x 0|nav_api\.py" \
    | grep -v grep | awk '{print $1}' \
    | while read -r pid; do
        d=$(tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null \
            | sed -n 's/^ROS_DOMAIN_ID=//p' | head -1)
        [ "${d:-0}" = "$ROS_DOMAIN_ID" ] && echo "$pid"
      done)
if [ -n "$STRAY" ]; then
    echo "leftover test nodes from a previous run -- killing: $(echo $STRAY | tr '\n' ' ')"
    echo "$STRAY" | xargs -r kill -9 2>/dev/null
    sleep 2
fi

if ss -tlnp 2>/dev/null | grep -q ':9871 '; then
    echo "ERROR: something is already listening on 9871 (a previous nav_api?)."
    echo "       kill it first:  ps -eo pid,args | grep [n]av_api"
    exit 1
fi

echo "### region drawing (RViz clicks, no RViz)"
# click_to_goal needs a robot pose to derive the goal heading from.
start /tmp/test_tf.log ros2 run tf2_ros static_transform_publisher \
    --x 0 --y 0 --z 0 --frame-id map --child-frame-id base_link
TF_PID=${PIDS[-1]}
start /tmp/test_c2g.log "$PY" "$WS/bridge/desktop/click_to_goal.py"
sleep 5
runtest "region drawing" "$PY" "$HERE/test_region_draw.py"

echo
echo "### room GUI logic (pure, no Qt)"
runtest "room GUI logic" "$PY" "$HERE/test_room_gui_logic.py"

echo
echo "### room geometry (pure, no ROS)"
runtest "room geometry" "$PY" "$HERE/test_room_geometry.py"

echo
echo "### starting mock Nav2 and the interface nodes"
# Drop the origin-pinned map->base_link first. From here on the mock owns that
# transform, so a goal that succeeds can put the robot where it claims to be;
# two publishers of one transform fight, and nav_feedback_server's arrival
# check then reads a pose belonging to neither.
kill -TERM -"$TF_PID" 2>/dev/null; sleep 1; kill -KILL -"$TF_PID" 2>/dev/null
start /tmp/test_mock.log  "$PY" "$HERE/mock_nav2.py"
start /tmp/test_nfs.log   ros2 run g1_isaac_nav nav_feedback_server
start /tmp/test_reach.log ros2 run g1_isaac_nav reachability_server \
    --ros-args -p rooms_file:="$HERE/fixture_rooms.yaml"
# Point the room-aware nodes at the fixture, never at the operator's
# rooms.yaml -- otherwise recording real rooms breaks the test suite.
FIXTURE="$HERE/fixture_rooms.yaml"
start /tmp/test_rooms.log ros2 run g1_isaac_nav room_goal_server \
    --ros-args -p rooms_file:="$FIXTURE"
start /tmp/test_api.log   "$PY" "$WS/bridge/desktop/nav_api.py"
sleep 7

echo "### navigation interface"
runtest "navigation interface" "$PY" "$HERE/test_iface.py"

echo
echo "### stop reaches goals we did not send (RViz 2D Goal Pose / click_to_goal)"
runtest "stop / foreign goal" "$PY" "$HERE/test_cancel_foreign_goal.py"

echo
echo "### JSON API"
runtest "JSON API" "$PY" "$HERE/test_api.py"

if [ "$1" == "--perception" ]; then
    echo
    echo "### perception (loading YOLO, this takes a while)"
    start /tmp/test_ov.log ros2 run g1_isaac_nav object_verifier
    sleep 30
    runtest "perception" "$PY" "$HERE/test_perception.py" $2
fi

echo
if [ $RC -eq 0 ]; then
    echo "ALL SUITES PASSED"
else
    echo "FAILURES in: ${BROKEN[*]}"
    echo "  (a suite listed here with no [FAIL] line above crashed before it"
    echo "   could print a tally -- read its traceback, not the counts)"
fi
exit $RC
