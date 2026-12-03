#!/usr/bin/env bash
# Stop where you are: cancel whatever Nav2 is doing, keep standing.
#
# The gentle counterpart to estop.sh. Nav2 stops publishing cmd_vel and the
# bridge's stale watchdog zeroes velocity a moment later -- the robot finishes
# its step and stands there, still in Running Mode and ready for the next goal.
#
# Use estop.sh instead when something is actually going wrong: that damps the
# robot (it goes limp, needs re-standing with the remote and a bridge restart).
#
# Two cancels, deliberately:
#
#   /g1_nav/cancel        tells nav_feedback_server, which cancels the goal it
#                         dispatched AND reports CANCELLED to the decision
#                         module -- the status the experiment records.
#   cancel_goal service   goes straight to Nav2 and cancels *every* goal.
#
# The second is not redundant. RViz's "2D Goal Pose" and click_to_goal publish
# /goal_pose, which bt_navigator turns into an action goal inside itself;
# nav_feedback_server holds no handle for those, so before this was added a
# `stop` printed success and the robot walked on. The direct call also works
# when nav_feedback_server is not running at all.
#
# No `set -u`: ROS's setup.bash reads unset variables and would abort.
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"        # this workspace -- NOT ~/ros2_ws, which
                                       # is an unrelated project and carries no
                                       # g1_isaac_nav interfaces
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$WS/bridge/cyclonedds/cyclonedds_eth1_desktop.xml"
export ROS_DOMAIN_ID=1
# conda's python shadows the one rclpy was built against
export PATH=$(echo "$PATH" | tr ':' '\n' | grep -v miniconda | paste -sd:)

# `-1` waits for a matching subscription, so this hangs forever if
# nav_feedback_server is down. Cap it -- the direct cancel below is what
# actually guarantees the stop.
timeout 5 ros2 topic pub -1 /g1_nav/cancel std_msgs/msg/Bool "{data: true}" \
    >/dev/null 2>&1 \
    && echo "  /g1_nav/cancel  발행" \
    || echo "  /g1_nav/cancel  구독자 없음 (nav_feedback_server 꺼짐) -- 넘어감"

timeout 10 /usr/bin/python3 - <<'PY'
import rclpy
from rclpy.node import Node
from action_msgs.srv import CancelGoal

rclpy.init()
n = Node("stop_cancel_all")
# Empty request = zero goal_id and zero stamp = cancel every goal.
cli = n.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
if not cli.wait_for_service(timeout_sec=3.0):
    print("  Nav2 cancel 서비스 없음 -- Nav2 가 안 떠 있음 (움직일 수단도 없음)")
else:
    fut = cli.call_async(CancelGoal.Request())
    rclpy.spin_until_future_complete(n, fut, timeout_sec=5.0)
    r = fut.result()
    if r is None:
        print("  cancel-all 응답 없음 -- Nav2 가 멈춰 있을 수 있음. 위험하면 estop")
    else:
        print(f"  Nav2 cancel-all  목표 {len(r.goals_canceling)}개 취소")
rclpy.shutdown()
PY
