#!/usr/bin/env bash
# Bring up the Jetson side (lidar driver + velocity bridge) over SSH from the
# desktop, and deploy the current bridge script first so the Jetson never runs
# a stale copy (a real source of confusion during the 2026-08-07 session).
#
# Usage (from the desktop):
#   scripts/start_jetson.sh
#
# The robot must already be standing in Running Mode (FSM 801) via the
# physical remote before the bridge is useful -- the bridge deliberately
# sends no FSM commands. It prints the current FSM on startup, and warns
# once per second if the robot leaves 801.
set -u

WS=/home/junhyun/g1_isaac_nav_ws
JETSON=unitree@192.168.123.174
JETSON_IP=192.168.123.174
WIRED=enp3s0
WIRED_PROFILE=g1-direct

# Preflight: the wired profile does not always come back after a reboot, and
# the failure is silent in the worst way -- the cable shows carrier, but with
# no address on enp3s0 the route to the robot falls through to wifi and every
# connection just times out. Check the route, not the cable.
echo "== checking the wired link to the robot =="
if ! ip route get "${JETSON_IP}" 2>/dev/null | head -1 | grep -q "dev ${WIRED}"; then
  echo "   traffic to ${JETSON_IP} is NOT going out over ${WIRED}:"
  ip route get "${JETSON_IP}" 2>&1 | head -1 | sed 's/^/     /'
  if nmcli -t -f NAME con show 2>/dev/null | grep -qx "${WIRED_PROFILE}"; then
    echo "   bringing up '${WIRED_PROFILE}' ..."
    nmcli con up "${WIRED_PROFILE}" >/dev/null 2>&1 && sleep 3
  fi
  if ! ip route get "${JETSON_IP}" 2>/dev/null | head -1 | grep -q "dev ${WIRED}"; then
    echo "   STILL not routed over ${WIRED}. Fix the link first:"
    echo "     ip -br addr show ${WIRED}      # expect 192.168.123.222/24"
    echo "     nmcli con up ${WIRED_PROFILE}"
    exit 1
  fi
fi
if ! ping -c1 -W2 "${JETSON_IP}" >/dev/null 2>&1; then
  echo "   ${JETSON_IP} does not answer -- is the robot powered on?"
  exit 1
fi
echo "   ok: routed over ${WIRED}, robot answers"

# The Jetson loses its clock across a reboot -- no working RTC, and no route
# to an NTP server on the robot LAN. Measured drift on two separate boots:
# 21.8 h and 47.5 h behind. That is not cosmetic. Every lidar message is
# stamped with this clock, FAST-LIO and slam_toolbox propagate the stamp into
# map->odom and odom->base_link, and Nav2's CONTROLLER asks for a transform at
# the current time: it gets one that is a day old, cannot place the robot, and
# the robot turns on the spot instead of walking. The planner keeps working
# (it takes the latest transform regardless), so reachability queries answer
# normally and nothing looks broken from the outside.
echo "== matching the Jetson's clock to this machine =="
# Whole seconds are not good enough, and neither is a 3 s threshold.
# Nav2's controller transforms the goal pose with transform_tolerance 0.30 s.
# When the TF is older than that the transform FAILS -- and nav2's
# ControllerServer::isGoalReached() ignores the return value, leaving the goal
# pose default-initialised at (0, 0). The robot's odom coordinates start at the
# origin, so it is inside xy_goal_tolerance of that phantom goal from the
# moment it is switched on: the controller announces "Reached the goal!"
# before taking a step, bt_navigator reports success, and the trial records an
# arrival that never happened. Measured 2026-09-09: 1.425 s of skew, zero
# movement, four sessions lost to it.
# So: sub-second, and a threshold an order of magnitude below the one that
# breaks. The offset is measured with the ssh round trip halved out, and
# applied on the Jetson relative to its own clock so no wrong clock is used to
# compute the correction.
sync_clock() {
  local i off stop
  for i in 1 2 3 4; do
    local a b j
    a=$(date +%s.%N); j=$(ssh -o ConnectTimeout=6 "${JETSON}" 'date +%s.%N' 2>/dev/null); b=$(date +%s.%N)
    [ -z "$j" ] && { echo "   could not reach the Jetson to check its clock"; return 1; }
    off=$(python3 -c "print(f'{(($a+$b)/2)-$j:.4f}')")
    stop=$(python3 -c "print(1 if abs($off)<0.10 else 0)")
    if [ "$stop" = "1" ]; then echo "   ok: ${off}s behind"; return 0; fi
    echo "   ${off}s behind -- correcting"
    ssh -o ConnectTimeout=6 "${JETSON}" \
      "echo ${JETSON_PW:-123} | sudo -S -p '' date -s \"@\$(date +%s.%N | awk -v o=$off '{printf \"%.6f\", \$1+o}')\" >/dev/null 2>&1" \
      >/dev/null 2>&1
  done
  echo "   WARNING: still ${off}s behind after four tries."
  echo "   Nav2 will silently take (0,0) as the goal and report instant arrival."
  return 1
}
sync_clock

echo "== deploying current bridge to Jetson =="
scp -q "${WS}/bridge/jetson/udp_to_loco.py" "${JETSON}:/home/unitree/udp_to_loco.py" || {
  echo "scp failed -- is the LAN cable connected and the robot powered on?"; exit 1; }

echo "== stopping stale Jetson processes =="
ssh "${JETSON}" "pkill -9 -f '[u]dp_to_loco' 2>/dev/null; \
                 pkill -9 -f '[c]md_vel_passthrough' 2>/dev/null; \
                 pkill -9 -f '[l]ivox_ros_driver2_node' 2>/dev/null; sleep 1; true"

echo "== starting Livox MID360 driver =="
ssh "${JETSON}" "
  source /opt/ros/foxy/setup.bash
  source ~/cyclonedds_ws/install/setup.bash 2>/dev/null
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI=~/cyclonedds_eth1.xml
  export LD_LIBRARY_PATH=/usr/local/lib:\$LD_LIBRARY_PATH
  source ~/install/setup.bash
  export ROS_DOMAIN_ID=1
  nohup ros2 launch livox_ros_driver2 msg_MID360_launch.py > /tmp/livox.log 2>&1 &
  echo \$! > /tmp/livox.pid
"
sleep 6

echo "== starting UDP -> loco velocity bridge =="
# No ROS env needed: this bridge speaks plain UDP + the Unitree SDK, which is
# exactly why it survives where the cross-version DDS subscriber did not.
ssh "${JETSON}" "
  source ~/cyclonedds_ws/install/setup.bash 2>/dev/null
  export LD_LIBRARY_PATH=/usr/local/lib:\$LD_LIBRARY_PATH
  nohup python3 ~/udp_to_loco.py eth1 > /tmp/udp_loco.log 2>&1 &
  echo \$! > /tmp/udp_loco.pid
"
sleep 3

echo
# The camera. Left out until now, so every session started it by hand from
# the docs and a session that forgot got a detector that saw nothing -- which
# reads exactly like a broken detector. CAMERA=0 skips it.
if [ "${CAMERA:-1}" = "1" ]; then
    echo "== starting the RealSense colour stream =="
    scp -q "${WS}/bridge/jetson/realsense_rgb_stream.py" "${JETSON}:~/" || true
    ssh -n -o ConnectTimeout=8 "$JETSON" 'pkill -f realsense_rgb_stream; true' 2>/dev/null
    sleep 1
    # -f, and the remote command backgrounded: without both, ssh waits on the
    # child's inherited stdout and the launch silently does nothing.
    ssh -n -f -o ConnectTimeout=8 "$JETSON" \
        'setsid nohup python3 $HOME/realsense_rgb_stream.py \
             --client-ip 192.168.123.222 --align-hz 0.5 \
             </dev/null >/tmp/rs_stream.log 2>&1 &'
    sleep 8
    ssh -n -o ConnectTimeout=8 "$JETSON" \
        'grep -E "RealSense started|WARNING|ERROR|intrinsics" /tmp/rs_stream.log | head -3' \
        2>/dev/null || echo "   (no stream log yet)"
fi

echo "== Jetson status =="
ssh "${JETSON}" "ps aux | grep -E '[l]ivox_ros_driver2_node|[u]dp_to_loco' | awk '{print \$11, \$12, \$13}'"
echo
echo "== bridge startup log (check the FSM line) =="
ssh "${JETSON}" "grep -v 'rcutils\|>>>\|<<<\|with this\|^$' /tmp/udp_loco.log | head -5"
