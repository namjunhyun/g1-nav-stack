#!/usr/bin/env bash
# EMERGENCY STOP: damp the robot. It goes limp and drops -- catch it or expect
# it to sit down hard. Recovery needs the remote (re-stand, Running Mode) AND a
# bridge restart, because both sides latch.
#
# For "stop walking but stay standing", use stop.sh instead.
#
# Two paths, because an e-stop that depends on one working component is not an
# e-stop:
#
#   1. UDP straight to the Jetson, to EVERY address it is known by -- wired
#      and both wifi radios. No ROS, no DDS discovery, no desktop stack. Works
#      when cmd_vel_udp_sender has crashed, when Nav2 is wedged, and when DDS
#      has lost the robot. Sent 10 times each: a single datagram can be dropped.
#
#      It used to send to the wired address only, which broke the promise this
#      comment makes: path 2 pins enp3s0 in its DDS config, so both paths died
#      with the cable. The Jetson binds 0.0.0.0:9870, so a packet arriving on
#      any interface stops the robot, and the extra addresses cost nothing
#      (an unreachable one fails instantly and locally).
#   2. /bridge/estop, which latches cmd_vel_udp_sender so it stops relaying and
#      keeps transmitting the e-stop itself at 20 Hz.
#
# UDP goes first -- it is the one that reaches the robot fastest and the one
# with the fewest ways to fail.
#
# No `set -u`: ROS's setup.bash reads unset variables and would abort.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"

# ---- 1. direct UDP (must not depend on anything above) --------------------
/usr/bin/python3 - <<'PY'
import socket, time
# Must match cmd_vel_udp_sender.py / udp_to_loco.py on the Jetson.
UDP_PORT = 9870
# Wired first: it is the one that is nearly always up and has the lowest
# latency. The wifi addresses follow so a session running without the cable is
# still covered. Add any new address the Jetson answers on.
JETSON_IPS = ["192.168.123.174",   # eth1, the direct cable
              "192.168.50.119",    # wlan1, 5 GHz
              "192.168.50.107"]    # wlan0, 2.4 GHz
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
pkt = b'{"vx": 0.0, "vy": 0.0, "vyaw": 0.0, "estop": true}'
reached = []
for _ in range(10):
    for ip in JETSON_IPS:
        try:
            s.sendto(pkt, (ip, UDP_PORT))
            if ip not in reached:
                reached.append(ip)
        except OSError:
            pass          # no route on this interface; the others still go
    time.sleep(0.02)
if reached:
    print(f"  ESTOP -> Jetson UDP 직송 x10  ({', '.join(reached)})")
else:
    print("  UDP 전송 실패 -- 어느 주소로도 못 보냄. 리모컨으로 정지시킬 것.")
PY

# ---- 2. latch the desktop relay -------------------------------------------
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"        # this workspace -- NOT ~/ros2_ws, which
                                       # is an unrelated project
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$WS/bridge/cyclonedds/cyclonedds_eth1_desktop.xml"
export ROS_DOMAIN_ID=1
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v miniconda | paste -sd:)

# Capped: `-1` blocks until a subscriber matches, and the UDP path above has
# already stopped the robot.
timeout 5 ros2 topic pub -1 /bridge/estop std_msgs/msg/Bool "{data: true}" \
    >/dev/null 2>&1 \
    && echo "  /bridge/estop  래치됨" \
    || echo "  /bridge/estop  구독자 없음 (cmd_vel_udp_sender 꺼짐) -- UDP 로 이미 정지"
