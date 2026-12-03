#!/usr/bin/env python3
"""Exercise the no-ROS JSON API exactly as an external client would."""
import json
import socket
import time

PASS, FAIL = [], []


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  <- {detail}" if detail else ""))


class Client:
    def __init__(self, host="127.0.0.1", port=9871):
        self.s = socket.create_connection((host, port), timeout=60)
        self.f = self.s.makefile("rwb")

    def call(self, **req):
        self.f.write((json.dumps(req) + "\n").encode())
        self.f.flush()
        while True:
            line = self.f.readline()
            if not line:
                raise RuntimeError("connection closed")
            msg = json.loads(line)
            if "event" in msg:          # unsolicited push; skip when polling
                continue
            return msg

    def read_event(self, timeout=10):
        self.s.settimeout(timeout)
        try:
            while True:
                line = self.f.readline()
                if not line:
                    return None
                msg = json.loads(line)
                if "event" in msg:
                    return msg
        except socket.timeout:
            return None


def mock(c, **cfg):
    """Reconfigure the mock via a ROS topic, using ros2 topic pub through the
    shell -- the API client itself has no ROS."""
    import subprocess
    subprocess.run(
        ["ros2", "topic", "pub", "-1", "/mock/control", "std_msgs/msg/String",
         json.dumps({"data": json.dumps(cfg)})],
        capture_output=True, timeout=20)
    time.sleep(0.4)


def reachable(c, **kw):
    """Query reachability, retrying while the server is busy.

    reachability_server answers one query at a time on purpose -- planner_server
    serves a single goal and a second caller would get an answer about the
    first one's goal. world_event_server polls it every 3 s throughout this
    suite, so a test query lands on top of that poll often enough to matter.
    `query_in_progress` is a real caller's cue to come back, not a failure, so
    the test does what a real caller does instead of recording a flake.
    """
    for _ in range(6):
        r = c.call(cmd="reachable", **kw)
        if r.get("error") != "query_in_progress":
            return r
        time.sleep(1.0)
    return r


def main():
    c = Client()

    print("\n== basics ==")
    r = c.call(cmd="ping", id=1)
    check("ping", r.get("ok") and r.get("id") == 1, str(r))

    r = c.call(cmd="unknown_thing")
    check("unknown command is an error, not a crash",
          r.get("ok") is False and r.get("error") == "unknown_cmd", str(r))

    print("\n== room discovery (no filesystem access needed) ==")
    r = c.call(cmd="list_rooms")
    names = sorted(x["name"] for x in r.get("rooms", []))
    check("list_rooms returns rooms with their region",
          r.get("ok") and names == ["N", "room_b"]
          and "region" in r["rooms"][0], str(r)[:200])

    print("\n== reachability through the API ==")
    mock(c, plan_mode="ok")
    r = reachable(c)
    check("reachable: all", r.get("ok") and sorted(r.get("reachable", [])) == ["N", "room_b"],
          str(r)[:200])

    mock(c, plan_mode="no_path")
    r = reachable(c, rooms=["room_b"])
    check("reachable: none -> abstention input",
          r.get("ok") and r.get("reachable") == [] and r.get("unreachable") == ["room_b"],
          str(r)[:200])

    print("\n== goto with wait ==")
    # nav_feedback_server checks the robot's pose before reporting REACHED, so
    # a mock that succeeds without moving is -- correctly -- a false arrival.
    # Let the mock own map->base_link while arrivals are being tested.
    mock(c, publish_tf=True)
    mock(c, nav_mode="succeed", nav_delay=0.5)
    r = c.call(cmd="goto", room="room_b", wait=True, timeout=30)
    check("goto+wait -> REACHED", r.get("status") == "REACHED", str(r))

    mock(c, nav_mode="abort", nav_error_code=208)
    r = c.call(cmd="goto", room="room_b", wait=True, timeout=30)
    check("goto+wait -> BLOCKED_UNREACHABLE with code",
          r.get("status") == "BLOCKED_UNREACHABLE" and r.get("error_code") == 208, str(r))

    mock(c, nav_mode="abort", nav_error_code=105)
    r = c.call(cmd="goto", room="room_b", wait=True, timeout=30)
    check("controller failure distinguished -> BLOCKED_EN_ROUTE",
          r.get("status") == "BLOCKED_EN_ROUTE", str(r))

    r = c.call(cmd="goto", room="does_not_exist", wait=True, timeout=10)
    check("unknown room rejected locally and fast",
          r.get("ok") is False and r.get("error") == "unknown_room", str(r))

    print("\n== cancel ==")
    mock(c, nav_mode="hang", nav_delay=0.2)
    r = c.call(cmd="goto", room="room_b")
    check("goto without wait returns immediately", r.get("accepted") is True, str(r))
    time.sleep(1.0)
    r = c.call(cmd="cancel")
    check("cancel accepted", r.get("ok"), str(r))
    time.sleep(1.0)
    r = c.call(cmd="status")
    check("status after cancel is CANCELLED, not BLOCKED",
          r.get("status") == "CANCELLED", str(r))

    print("\n== state snapshot ==")
    # Take the broadcaster back: what follows asserts that a transform nothing
    # refreshes reads stale, which a live one would quietly turn green.
    mock(c, publish_tf=False)
    # nav_api calls localization stale past 2.0 s. tf2 keeps a buffer, so the
    # last live transform has to age out of it before the freeze is visible --
    # sleeping less than the threshold reads ok and tests nothing.
    time.sleep(2.5)
    r = c.call(cmd="state")
    check("state returns ok", r.get("ok"), str(r)[:150])
    for field in ("pose", "room", "navigation", "rooms_known", "health"):
        check(f"state carries '{field}'", field in r, str(sorted(r)))
    check("rooms_known matches the room list", r.get("rooms_known") == 2, str(r.get("rooms_known")))
    h = r.get("health", {})
    # The harness publishes a STATIC map->base_link, whose stamp never
    # advances, so the honest answer is "stale": the transform exists but
    # nothing is refreshing it. Real SLAM restamps continuously -- covered
    # below by publishing a live transform.
    check("a never-updated transform reads stale, not ok",
          h.get("localization") == "stale", str(h))
    check("no lidar -> lidar down, not ok", h.get("lidar") == "down", str(h))
    check("detector unknown before any check", h.get("detector") == "unknown", str(h))
    check("navigation state carried through",
          r["navigation"].get("status") in ("CANCELLED", "IDLE", "REACHED"),
          str(r.get("navigation")))

    # Now prove the good path. A static transform keeps one fixed stamp no
    # matter how often it is republished, so drive a genuinely live one from
    # here -- this is what SLAM does and what "ok" is supposed to mean.
    import threading as _th
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster
    from rclpy.node import Node as _Node

    class LiveTf(_Node):
        def __init__(self):
            super().__init__("live_tf_pub")
            self.br = TransformBroadcaster(self)
            self.create_timer(0.05, self.tick)

        def tick(self):
            m = TransformStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = "map"
            m.child_frame_id = "base_link"
            m.transform.rotation.w = 1.0
            self.br.sendTransform(m)

    rclpy.init()
    live = LiveTf()
    spinner = _th.Thread(target=rclpy.spin, args=(live,), daemon=True)
    spinner.start()
    time.sleep(2.5)
    r = c.call(cmd="state")
    check("a continuously restamped transform reads ok",
          r["health"].get("localization") == "ok", str(r.get("health")))
    check("pose is reported once localization is live",
          r.get("pose") is not None, str(r.get("pose")))
    live.destroy_node()
    rclpy.shutdown()

    print("\n== event stream ==")
    ev = Client()
    ev.call(cmd="subscribe")
    mock(c, publish_tf=True)
    mock(c, nav_mode="succeed", nav_delay=0.4)
    c.call(cmd="goto", room="room_b")
    got = []
    for _ in range(4):
        e = ev.read_event(8)
        if e is None:
            break
        got.append(e.get("status"))
        if e.get("status") == "REACHED":
            break
    check("subscriber receives NAVIGATING then REACHED",
          "NAVIGATING" in got and "REACHED" in got, str(got))

    print(f"\n{len(PASS)} passed, {len(FAIL)} failed")
    if FAIL:
        print("FAILED: " + ", ".join(FAIL))
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
