#!/usr/bin/env python3
"""Drive the navigation interface against the mock Nav2 and check verdicts."""
import json
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Bool

PASS, FAIL = [], []


class Harness(Node):
    def __init__(self):
        super().__init__("harness")
        cb = ReentrantCallbackGroup()
        self.status = []
        self.status_json = []
        self.reachable = []
        self.create_subscription(String, "/g1_nav/status",
                                 lambda m: self.status.append(m.data), 10, callback_group=cb)
        self.create_subscription(String, "/g1_nav/status_json",
                                 lambda m: self.status_json.append(json.loads(m.data)), 10,
                                 callback_group=cb)
        self.create_subscription(String, "/g1_nav/reachable",
                                 lambda m: self.reachable.append(json.loads(m.data)), 10,
                                 callback_group=cb)
        self.control = self.create_publisher(String, "/mock/control", 10)
        self.goal = self.create_publisher(PoseStamped, "/g1_nav/goal", 10)
        self.cancel = self.create_publisher(Bool, "/g1_nav/cancel", 10)
        self.query = self.create_publisher(String, "/g1_nav/check_reachable", 10)

    def set_mock(self, **cfg):
        self.control.publish(String(data=json.dumps(cfg)))
        time.sleep(0.4)

    def send_goal(self, x=1.0, y=2.0):
        self.status.clear(); self.status_json.clear()
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.w = 1.0
        self.goal.publish(p)

    def ask(self, q):
        self.reachable.clear()
        self.query.publish(String(data=q))

    def wait_for(self, getter, timeout=8.0):
        end = time.time() + timeout
        while time.time() < end:
            v = getter()
            if v:
                return v
            time.sleep(0.05)
        return None


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  <- {detail}" if detail else ""))


def main():
    rclpy.init()
    h = Harness()
    ex = MultiThreadedExecutor()
    ex.add_node(h)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(2.0)

    print("\n== nav_feedback_server: outcome classification ==")

    # nav_feedback_server checks the robot's pose before reporting REACHED, so
    # a mock that succeeds without moving is -- correctly -- a false arrival.
    # Let the mock own map->base_link for this suite so a succeeded goal puts
    # the robot at the goal. Turned off again at the end: the API suite asserts
    # that a transform nobody refreshes reads stale.
    h.set_mock(publish_tf=True)
    time.sleep(0.5)

    h.set_mock(nav_mode="succeed", nav_delay=0.3)
    h.send_goal()
    h.wait_for(lambda: [s for s in h.status if s in ("REACHED", "FAILED")])
    check("success -> REACHED", h.status[-1] == "REACHED", str(h.status))
    check("NAVIGATING emitted first", h.status[0] == "NAVIGATING", str(h.status))

    h.set_mock(nav_mode="abort", nav_error_code=208, nav_delay=0.3)   # NO_VALID_PATH
    h.send_goal()
    h.wait_for(lambda: [s for s in h.status if s.startswith(("BLOCKED", "FAILED"))])
    check("planner 208 -> BLOCKED_UNREACHABLE",
          h.status[-1] == "BLOCKED_UNREACHABLE", str(h.status))

    h.set_mock(nav_mode="abort", nav_error_code=105)   # FAILED_TO_MAKE_PROGRESS
    h.send_goal()
    h.wait_for(lambda: [s for s in h.status if s.startswith(("BLOCKED", "FAILED"))])
    check("controller 105 -> BLOCKED_EN_ROUTE",
          h.status[-1] == "BLOCKED_EN_ROUTE", str(h.status))

    h.set_mock(nav_mode="abort", nav_error_code=202)   # planner TF_ERROR
    h.send_goal()
    h.wait_for(lambda: [s for s in h.status if s.startswith(("BLOCKED", "FAILED"))])
    check("TF error 202 -> FAILED (not a world claim)",
          h.status[-1] == "FAILED", str(h.status))

    print("\n== nav_feedback_server: cancel must not look like unreachable ==")
    h.set_mock(nav_mode="hang", nav_delay=0.2)
    h.send_goal()
    h.wait_for(lambda: [s for s in h.status if s == "NAVIGATING"])
    time.sleep(0.4)
    h.cancel.publish(Bool(data=True))
    time.sleep(2.5)
    check("cancel -> CANCELLED", "CANCELLED" in h.status, str(h.status))
    check("cancel does NOT also emit BLOCKED_UNREACHABLE",
          "BLOCKED_UNREACHABLE" not in h.status, str(h.status))

    print("\n== status_json detail ==")
    h.set_mock(nav_mode="abort", nav_error_code=208, nav_delay=0.3)
    h.send_goal()
    h.wait_for(lambda: [s for s in h.status_json
                        if s["status"].startswith(("BLOCKED", "FAILED"))])
    last = h.status_json[-1]
    check("json carries nav2 error_code", last.get("error_code") == 208, str(last))
    check("json carries goal_id", isinstance(last.get("goal_id"), int), str(last))

    print("\n== reachability_server ==")
    h.set_mock(nav_mode="succeed", plan_mode="ok", plan_len=5)
    h.ask("*")
    ans = h.wait_for(lambda: h.reachable, 15)
    a = ans[0]
    check("query ok", a.get("ok") is True, str(a)[:200])
    check("all rooms reachable", set(a.get("reachable", [])) == {"N", "room_b"}, str(a.get("reachable")))
    r = {x["name"]: x for x in a["results"]}
    check("path_length_m reported", r["room_b"]["path_length_m"] is not None,
          str(r["room_b"]))

    h.set_mock(plan_mode="no_path")
    h.ask("room_b")
    ans = h.wait_for(lambda: h.reachable, 15)
    a = ans[0]
    check("no path -> unreachable, ok stays true",
          a.get("ok") is True and a.get("unreachable") == ["room_b"], str(a)[:200])
    check("error_code 208 surfaced", a["results"][0]["error_code"] == 208, str(a["results"][0]))

    h.set_mock(plan_mode="empty")
    h.ask("room_b")
    ans = h.wait_for(lambda: h.reachable, 15)
    a = ans[0]
    check("succeeded-but-empty path -> NOT reachable",
          a.get("unreachable") == ["room_b"], str(a)[:250])

    print("\n== reachability refuses to guess ==")
    h.set_mock(plan_mode="ok")
    h.ask("no_such_room")
    ans = h.wait_for(lambda: h.reachable, 15)
    a = ans[0]
    check("unknown room -> ok:false, not 'unreachable'",
          a.get("ok") is False and a.get("error") == "no_valid_targets", str(a)[:200])

    print(f"\n{len(PASS)} passed, {len(FAIL)} failed")
    if FAIL:
        print("FAILED: " + ", ".join(FAIL))
    rclpy.shutdown()
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
