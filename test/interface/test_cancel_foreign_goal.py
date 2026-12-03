#!/usr/bin/env python3
"""Regression: `stop` must cancel goals nav_feedback_server never dispatched.

RViz's "2D Goal Pose" button and click_to_goal.py both publish /goal_pose.
bt_navigator subscribes to that topic and turns it into a navigate_to_pose
action goal *inside itself*, so nav_feedback_server holds no goal handle for
it. Its cancel handler used to only cancel self._goal_handle, so on hardware
`stop` printed success, reported CANCELLED, and the robot kept walking --
observed 2026-09-03, with the bridge log showing SetVelocity resuming one
tick after the stop.

The fix: on_cancel also sends an empty CancelGoal request (zero goal_id, zero
stamp = every goal, per the action spec) to the action server.

Run under run_tests.sh, which provides mock_nav2 and nav_feedback_server.
"""
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.action.client import GoalStatus
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Bool
from nav2_msgs.action import NavigateToPose

PASS, FAIL = [], []


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  <- {detail}" if detail else ""))


class Harness(Node):
    def __init__(self):
        super().__init__("test_cancel_foreign")
        cb = ReentrantCallbackGroup()
        self.status = []
        self.create_subscription(String, "/g1_nav/status",
                                 lambda m: self.status.append(m.data), 10,
                                 callback_group=cb)
        self.cancel_pub = self.create_publisher(Bool, "/g1_nav/cancel", 10)
        self.mock_pub = self.create_publisher(String, "/mock/control", 10)
        # The goal goes straight to the action server, exactly as bt_navigator
        # dispatches one it picked up off /goal_pose. nav_feedback_server is
        # not in this path and cannot see it.
        self.direct = ActionClient(self, NavigateToPose, "navigate_to_pose",
                                   callback_group=cb)

    def set_mock(self, **cfg):
        import json
        self.mock_pub.publish(String(data=json.dumps(cfg)))
        time.sleep(0.5)


def main():
    rclpy.init()
    h = Harness()
    ex = MultiThreadedExecutor()
    ex.add_node(h)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(2.0)

    if not h.direct.wait_for_server(timeout_sec=10.0):
        print("  [FAIL] mock navigate_to_pose not up")
        return 1

    # A goal that runs until something cancels it -- a robot that keeps walking.
    h.set_mock(nav_mode="hang")

    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = "map"
    send_fut = h.direct.send_goal_async(goal)
    deadline = time.time() + 5.0
    while not send_fut.done() and time.time() < deadline:
        time.sleep(0.05)
    handle = send_fut.result() if send_fut.done() else None
    check("foreign goal accepted by Nav2",
          handle is not None and handle.accepted, str(handle))
    if handle is None or not handle.accepted:
        return 1

    result_fut = handle.get_result_async()
    time.sleep(1.5)
    check("foreign goal still running before stop", not result_fut.done())

    h.status.clear()
    h.cancel_pub.publish(Bool(data=True))

    deadline = time.time() + 8.0
    while not result_fut.done() and time.time() < deadline:
        time.sleep(0.1)

    check("stop cancels a goal nav_feedback_server never sent",
          result_fut.done(),
          "still running 8 s after /g1_nav/cancel -- this is the hardware bug")
    if result_fut.done():
        st = result_fut.result().status
        check("outcome is CANCELED, not ABORTED",
              st == GoalStatus.STATUS_CANCELED, f"status={st}")

    # The decision module still has to be told, or the experiment records a
    # cancel it cannot see.
    time.sleep(0.5)
    check("CANCELLED still reported to the decision module",
          "CANCELLED" in h.status, str(h.status))

    print(f"\n{len(PASS)} passed, {len(FAIL)} failed")
    return 1 if FAIL else 0


if __name__ == "__main__":
    sys.exit(main())
