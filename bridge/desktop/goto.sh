#!/usr/bin/env bash
# Send the robot to a named zone and print what comes back.
#
#   goto B          walk to zone B, print status until it settles
#   goto B --async  send it and return immediately
#   goto            list the zones
#
# The counterpart to stop.sh. Goes through /g1_nav/goto_room, which is the
# same path the external decision module uses, so what you see here is what it
# would see -- including BLOCKED_UNREACHABLE if the zone cannot be reached.
#
# No `set -u`: ROS's setup.bash reads unset variables and would abort.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$WS/bridge/cyclonedds/cyclonedds_eth1_desktop.xml"
export ROS_DOMAIN_ID=1
# conda's python shadows the one rclpy was built against
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v miniconda | paste -sd:)

ROOM="$1"
ASYNC="$2"

exec /usr/bin/python3 - "$ROOM" "$ASYNC" <<'PY'
import sys, time, yaml, os
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

ROOMS = "/home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav/config/rooms.yaml"
room = (sys.argv[1] or "").strip()
is_async = (sys.argv[2] or "") in ("--async", "-a")

known = {}
if os.path.exists(ROOMS):
    known = (yaml.safe_load(open(ROOMS)) or {}).get("rooms") or {}

if not room:
    print("사용법: goto <구역이름> [--async]")
    print(f"  구역: {', '.join(sorted(known)) or '(rooms.yaml 이 비었습니다)'}")
    raise SystemExit(0)

if known and room not in known:
    # room_goal_server would answer UNKNOWN_ROOM, but only after the topic
    # round trip. Catching a typo here is instant and says what is available.
    print(f"'{room}' 는 rooms.yaml 에 없습니다. 있는 구역: {', '.join(sorted(known))}")
    raise SystemExit(1)

rclpy.init()
n = Node("goto_cli")
seen = []
n.create_subscription(String, "/g1_nav/status", lambda m: seen.append(m.data), 10)
pub = n.create_publisher(String, "/g1_nav/goto_room", 10)

# Give discovery a moment: publishing into a topic nobody has matched yet
# drops the message, and the robot simply never moves.
deadline = time.time() + 5.0
while pub.get_subscription_count() == 0 and time.time() < deadline:
    rclpy.spin_once(n, timeout_sec=0.1)
if pub.get_subscription_count() == 0:
    print("아무도 /g1_nav/goto_room 을 듣고 있지 않습니다 -- 스택이 떠 있나요?")
    print("  scripts/start_desktop_nav.sh frozen ~/g1_isaac_nav_ws/maps/lab2")
    raise SystemExit(1)

pub.publish(String(data=room))
print(f"-> {room} 로 이동 지시")
if is_async:
    for _ in range(10):
        rclpy.spin_once(n, timeout_sec=0.05)
    raise SystemExit(0)

TERMINAL = ("REACHED", "BLOCKED_UNREACHABLE", "BLOCKED_EN_ROUTE",
            "FAILED", "CANCELLED", "UNKNOWN_ROOM")
last = None
t0 = time.time()
try:
    while time.time() - t0 < 180:
        rclpy.spin_once(n, timeout_sec=0.2)
        if seen and seen[-1] != last:
            last = seen[-1]
            print(f"   [{time.time()-t0:5.1f}s] {last}")
            if last.split(":")[0] in TERMINAL:
                break
    else:
        print("   180초 동안 끝나지 않았습니다 -- stop 으로 취소하세요")
except KeyboardInterrupt:
    print("\n   (지켜보기 중단 -- 로봇은 계속 갑니다. 세우려면 stop)")
PY
