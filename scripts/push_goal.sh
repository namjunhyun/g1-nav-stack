#!/usr/bin/env bash
# Keep publishing one room goal for a while, to win the race against the module.
#
# Scenario 2's event is the operator moving the robot to A. The module ranks by
# doorway hops from where the robot is, so from D it picks C (1 hop against 2)
# and from C it still picks C (0 hops). A only wins once the robot is inside A.
# Getting there means crossing ground the module keeps recalling the robot from:
# it re-decides after every move and republishes goto C every ten seconds or so,
# and a single goto A loses that race.
#
# So the goal is repeated until the robot arrives. Nothing else changes -- the
# module still decides, still logs, still publishes; this only competes for
# Nav2's attention on the same topic the GUI uses, and stops as soon as
# current_room reports the target.
#
#   scripts/push_goal.sh A [seconds]
set -e
ROOM="${1:?usage: push_goal.sh <room> [seconds]}"
SECS="${2:-45}"
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=1
export CYCLONEDDS_URI="file://$WS/bridge/cyclonedds/cyclonedds_eth1_desktop.xml"
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v miniconda | paste -sd:)
echo "  pushing goto ${ROOM} for up to ${SECS}s"
END=$(( $(date +%s) + SECS ))
while [ "$(date +%s)" -lt "$END" ]; do
  timeout 5 ros2 topic pub --once /g1_nav/goto_room std_msgs/msg/String "{data: '${ROOM}'}" >/dev/null 2>&1 || true
  HERE=$(timeout 4 ros2 topic echo /g1_nav/current_room --once 2>/dev/null | awk '/data:/{print $2}' | tr -d "'")
  if [ "$HERE" = "$ROOM" ]; then
    echo "  arrived in ${ROOM} -- the module will rank it 0 hops now, stopping"
    exit 0
  fi
  sleep 2
done
echo "  ${SECS}s elapsed, still in '${HERE:-?}'"
