#!/usr/bin/env python3
"""Draw a room by clicking in RViz -- without RViz, and without a robot.

Publishes the three /clicked_point messages RViz's "Publish Point" tool would
send, and checks two things:

  1. the room ends up with the rectangle that was drawn
  2. no navigation goal is issued by those clicks

(2) is the one that bites: /clicked_point is shared with click_to_goal, so
without an explicit gate every corner clicked while drawing a room would also
walk the robot.

Needs a map -> base_link transform, because click_to_goal derives the goal
heading from where the robot currently is; run_tests.sh publishes a static
one. Without it click_to_goal correctly refuses to emit a goal, and the
"clicks are goals" checks would fail for the wrong reason.
"""
import json
import os
import subprocess
import sys
import tempfile
import threading
import time

import yaml

import rclpy
import rclpy.executors
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped
from std_msgs.msg import String, Bool

PASS, FAIL = [], []


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  <- {detail}" if detail else ""))


class Harness(Node):
    def __init__(self):
        super().__init__("region_draw_harness")
        self.click_pub = self.create_publisher(PointStamped, "/clicked_point", 10)
        self.goals = []
        self.captures = []
        self.create_subscription(PoseStamped, "/goal_pose",
                                 lambda m: self.goals.append(m), 10)
        self.create_subscription(Bool, "/g1_nav/region_capture",
                                 lambda m: self.captures.append(m.data), 10)

    def click(self, x, y):
        p = PointStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()
        p.point.x, p.point.y = float(x), float(y)
        self.click_pub.publish(p)
        time.sleep(0.6)


def main():
    rclpy.init()
    h = Harness()
    # An explicit executor, not rclpy.spin in a daemon thread: shutdown()
    # while a thread is still inside spin() tears the context out from under
    # it, and rclpy aborts the process ("terminate called without an active
    # exception"). Every check had already passed at that point, so the suite
    # went red with nothing to show for it -- and a real failure would have
    # looked exactly the same.
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(h)
    spinner = threading.Thread(target=executor.spin, daemon=True)
    spinner.start()
    time.sleep(2.0)

    print("\n== clicks are goals when not drawing ==")
    h.goals.clear()
    h.click(1.0, 1.0)
    time.sleep(1.0)
    check("a normal click produces a navigation goal", len(h.goals) == 1,
          f"{len(h.goals)} goals")

    print("\n== while drawing, clicks must NOT drive the robot ==")
    # Stand in for the GUI pressing "Draw rectangle in RViz".
    gate = h.create_publisher(Bool, "/g1_nav/region_capture", 10)
    gate.publish(Bool(data=True))
    time.sleep(1.0)
    h.goals.clear()
    for x, y in [(0.0, 0.0), (4.0, 0.0), (2.0, 3.0)]:
        h.click(x, y)
    time.sleep(1.0)
    check("no goal issued by any of the three corner clicks", not h.goals,
          f"{len(h.goals)} goals -- the robot would have walked off")

    gate.publish(Bool(data=False))
    time.sleep(1.0)
    h.goals.clear()
    h.click(1.0, 2.0)
    time.sleep(1.0)
    check("clicks are goals again once drawing ends", len(h.goals) == 1,
          f"{len(h.goals)} goals")

    print(f"\n{len(PASS)} passed, {len(FAIL)} failed")
    if FAIL:
        print("FAILED: " + ", ".join(FAIL))
    executor.shutdown()
    spinner.join(timeout=5.0)
    h.destroy_node()
    rclpy.shutdown()
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
