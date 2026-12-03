#!/usr/bin/env python3
"""A no-ROS JSON API over the navigation and perception interface.

An external decision module should not have to install ROS, match our
distribution, or share a DDS domain just to say "go to the office" and hear
back whether the robot arrived. This exposes the whole interface as
line-delimited JSON over TCP, so a client is a socket and json.loads in any
language.

  request:  one JSON object on one line, terminated by \\n
  response: one JSON object on one line

Every response carries the request's "id" back if one was given, plus "ok".
Failures are `{"ok": false, "error": "...", "detail": "..."}` and never an
exception or a closed socket.

## Commands

  {"cmd": "ping"}
  {"cmd": "list_rooms"}
      -> {"ok": true, "rooms": [{"name","x","y","yaw","region"}], "frame_id"}
  {"cmd": "where"}
      -> {"ok": true, "room": "office", "x": .., "y": .., "yaw": ..}
         `room` is "" when the robot is not inside any known room.
  {"cmd": "reachable", "rooms": ["office", "meeting"]}
  {"cmd": "reachable"}                       every known room
      -> {"ok": true, "reachable": [...], "unreachable": [...],
          "results": [{"name","reachable","path_length_m","error_code"}]}
  {"cmd": "goto", "room": "office"}
  {"cmd": "goto", "x": 1.0, "y": 2.0, "yaw": 0.0}
      -> {"ok": true, "accepted": true}   returns as soon as Nav2 accepts;
         watch events or poll "status" for the outcome
  {"cmd": "goto", "room": "office", "wait": true, "timeout": 120}
      -> blocks until the goal finishes
         {"ok": true, "status": "REACHED" | "BLOCKED_UNREACHABLE" |
                                "BLOCKED_EN_ROUTE" | "CANCELLED" | "FAILED",
          "error_code": 0}
  {"cmd": "cancel"}                          stop, stay standing
  {"cmd": "status"}                          last navigation event
  {"cmd": "state"}                           everything at once, see below
  {"cmd": "check_object", "objects": ["pen"], "dwell": 3.0}
      -> {"ok": true, "verdict": {"pen": "absent"}, "frames": 12,
          "room": "office", "evidence": {...}}
  {"cmd": "subscribe"}
      -> this connection now also receives unsolicited
         {"event": "status", ...} and {"event": "current_room", ...} lines

## The state snapshot

`{"cmd": "state"}` answers "what is going on right now" in one call:

  {"ok": true,
   "pose": {"x": 1.2, "y": 3.4, "yaw": 0.02},   null if TF is down
   "room": "office",                            "" when in no known region
   "navigation": {"status": "REACHED", "goal_id": 3, "error_code": 0},
   "last_object_check": {"verdict": {"pen": "absent"}, "scope": "view", ...},
   "rooms_known": 4,
   "health": {"localization": "ok", "lidar": "ok", "detector": "ok"}}

`health` reports what can actually be checked from here, and says `"unknown"`
rather than guessing:

  localization  is map -> base_link fresh? "stale" means SLAM has stopped
                publishing and every pose and room answer is out of date.
  lidar         is /scan arriving? "stale" usually means the Jetson-side
                driver died, in which case navigation will not work either.
  detector      has object_verifier published anything? "unknown" until the
                first check, because it stays silent when nobody is asking.

There is deliberately no "robot connected" field. The motion path is
fire-and-forget UDP with no acknowledgement, so this process cannot tell a
listening robot from a dead one; a fresh lidar feed is the closest available
proxy and is reported as `lidar` rather than dressed up as robot health.

## What the status values mean

Handled in nav_feedback_server; repeated here because it is the part a caller
must get right. REACHED and CANCELLED are self-explanatory.
BLOCKED_UNREACHABLE means the planner ran and found no path -- evidence about
the world. BLOCKED_EN_ROUTE means a path existed but could not be followed --
the world changed while walking, so re-querying reachability is worthwhile.
FAILED means our stack broke (Nav2 down, TF error) and says nothing about
whether the target is reachable; never abstain on a FAILED.

## Security

This opens the ability to walk a 35 kg humanoid to anyone who can reach the
port, and there is no authentication. It therefore binds to 127.0.0.1 by
default. Pass `--host 0.0.0.0` to accept connections from the lab LAN, and
only on a network you control.

Run:
    python3 nav_api.py                    # localhost only
    python3 nav_api.py --host 0.0.0.0     # reachable from another machine
"""
import argparse
import json
import math
import socket
import socketserver
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool
from rclpy.qos import qos_profile_sensor_data

import tf2_ros

DEFAULT_PORT = 9871
TERMINAL_STATUSES = {"REACHED", "BLOCKED_UNREACHABLE", "BLOCKED_EN_ROUTE",
                     "CANCELLED", "FAILED"}


class Waiter:
    """One-shot rendezvous for an asynchronous ROS answer."""

    def __init__(self):
        self.event = threading.Event()
        self.value = None

    def deliver(self, value):
        self.value = value
        self.event.set()

    def wait(self, timeout):
        return self.value if self.event.wait(timeout) else None


class ApiNode(Node):
    def __init__(self):
        super().__init__("nav_api")
        cb = ReentrantCallbackGroup()
        self.lock = threading.Lock()

        self.rooms = {"rooms": [], "frame_id": "map"}
        self.current_room = ""
        self.last_status = None
        self.last_check = None
        self.last_scan = None
        self._reach_waiters = []
        self._check_waiters = []
        self._goal_waiters = []
        self._subscribers = []      # connected clients that asked for events

        latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/g1_nav/rooms", self._on_rooms, latched,
                                 callback_group=cb)
        self.create_subscription(String, "/g1_nav/current_room", self._on_room, 10,
                                 callback_group=cb)
        self.create_subscription(String, "/g1_nav/status_json", self._on_status, 10,
                                 callback_group=cb)
        self.create_subscription(String, "/g1_nav/reachable", self._on_reachable, 10,
                                 callback_group=cb)
        self.create_subscription(String, "/g1_perception/check_object_result",
                                 self._on_check, 10, callback_group=cb)
        # Only the arrival time is wanted, as a liveness signal; the scans
        # themselves are Nav2's business.
        self.create_subscription(LaserScan, "/scan", self._on_scan,
                                 qos_profile_sensor_data, callback_group=cb)

        self.goal_pub = self.create_publisher(PoseStamped, "/g1_nav/goal", 10)
        self.room_goal_pub = self.create_publisher(String, "/g1_nav/goto_room", 10)
        self.cancel_pub = self.create_publisher(Bool, "/g1_nav/cancel", 10)
        self.query_pub = self.create_publisher(String, "/g1_nav/check_reachable", 10)
        self.check_pub = self.create_publisher(String, "/g1_perception/check_object", 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    # ------------------------------------------------------------ ros inbound

    def _on_rooms(self, msg):
        with self.lock:
            self.rooms = json.loads(msg.data)

    def _on_room(self, msg):
        with self.lock:
            changed = msg.data != self.current_room
            self.current_room = msg.data
        if changed:
            self.push_event({"event": "current_room", "room": msg.data})

    def _on_status(self, msg):
        payload = json.loads(msg.data)
        with self.lock:
            self.last_status = payload
            waiters = list(self._goal_waiters) \
                if payload.get("status") in TERMINAL_STATUSES else []
            if waiters:
                self._goal_waiters.clear()
        for w in waiters:
            w.deliver(payload)
        self.push_event({"event": "status", **payload})

    def _on_reachable(self, msg):
        payload = json.loads(msg.data)
        with self.lock:
            waiters, self._reach_waiters = self._reach_waiters, []
        for w in waiters:
            w.deliver(payload)

    def _on_scan(self, _msg):
        self.last_scan = time.monotonic()

    def _on_check(self, msg):
        payload = json.loads(msg.data)
        with self.lock:
            self.last_check = payload
            waiters, self._check_waiters = self._check_waiters, []
        for w in waiters:
            w.deliver(payload)

    # ------------------------------------------------------------ ros outbound

    def localization_age(self):
        """Seconds since map -> base_link was last updated, or None."""
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return None
        stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
        now = self.get_clock().now().nanoseconds / 1e9
        return max(0.0, now - stamp)

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return {"x": round(t.x, 3), "y": round(t.y, 3), "yaw": round(yaw, 4)}

    def ask_reachable(self, rooms, timeout):
        w = Waiter()
        with self.lock:
            self._reach_waiters.append(w)
        self.query_pub.publish(String(data=json.dumps({"rooms": rooms or "*"})))
        return w.wait(timeout)

    def ask_check(self, objects, dwell, timeout):
        w = Waiter()
        with self.lock:
            self._check_waiters.append(w)
        self.check_pub.publish(String(data=json.dumps(
            {"objects": objects, "dwell": dwell})))
        return w.wait(timeout)

    def register_goal_waiter(self):
        w = Waiter()
        with self.lock:
            self._goal_waiters.append(w)
        return w

    # ----------------------------------------------------------------- events

    def add_subscriber(self, handler):
        with self.lock:
            self._subscribers.append(handler)

    def remove_subscriber(self, handler):
        with self.lock:
            if handler in self._subscribers:
                self._subscribers.remove(handler)

    def push_event(self, payload):
        with self.lock:
            targets = list(self._subscribers)
        for h in targets:
            h.send(payload)


class Handler(socketserver.StreamRequestHandler):
    # A client that stops reading must not wedge the ROS callback thread.
    timeout = None

    def send(self, payload):
        try:
            with self._wlock:
                self.wfile.write((json.dumps(payload) + "\n").encode())
                self.wfile.flush()
        except Exception:
            pass

    def handle(self):
        self._wlock = threading.Lock()
        node = self.server.ros
        peer = self.client_address
        node.get_logger().info(f"client connected: {peer}")
        subscribed = False
        try:
            for raw in self.rfile:
                raw = raw.strip()
                if not raw:
                    continue
                try:
                    req = json.loads(raw)
                except Exception as e:
                    self.send({"ok": False, "error": "bad_json", "detail": str(e)})
                    continue
                if req.get("cmd") == "subscribe" and not subscribed:
                    node.add_subscriber(self)
                    subscribed = True
                try:
                    resp = self.dispatch(node, req)
                except Exception as e:
                    resp = {"ok": False, "error": "internal_error", "detail": str(e)}
                if req.get("id") is not None:
                    resp["id"] = req["id"]
                self.send(resp)
        finally:
            if subscribed:
                node.remove_subscriber(self)
            node.get_logger().info(f"client gone: {peer}")

    def dispatch(self, node, req):
        cmd = req.get("cmd")

        if cmd == "ping":
            return {"ok": True, "pong": True}

        if cmd == "subscribe":
            return {"ok": True, "subscribed": True}

        if cmd == "list_rooms":
            with node.lock:
                rooms = dict(node.rooms)
            if not rooms.get("rooms"):
                return {"ok": False, "error": "no_rooms",
                        "detail": "room_goal_server has not published a room list; "
                                  "is it running?"}
            return {"ok": True, **rooms}

        if cmd == "where":
            with node.lock:
                room = node.current_room
            pose = node.robot_pose()
            if pose is None:
                return {"ok": False, "error": "no_transform",
                        "detail": "map -> base_link not available; is SLAM running?"}
            return {"ok": True, "room": room, **pose}

        if cmd == "status":
            with node.lock:
                last = node.last_status
            if last is None:
                return {"ok": True, "status": "IDLE",
                        "detail": "no goal has been sent since this bridge started"}
            return {"ok": True, **last}

        if cmd == "state":
            with node.lock:
                room = node.current_room
                nav = node.last_status
                check = node.last_check
                n_rooms = len(node.rooms.get("rooms", []))
            pose = node.robot_pose()
            age = node.localization_age()
            scan_age = (None if node.last_scan is None
                        else time.monotonic() - node.last_scan)

            def freshness(age_s, limit):
                if age_s is None:
                    return "down"
                return "ok" if age_s < limit else "stale"

            return {
                "ok": True,
                "pose": pose,
                "room": room,
                "navigation": nav or {"status": "IDLE"},
                "last_object_check": check,
                "rooms_known": n_rooms,
                "health": {
                    # 2 s: SLAM publishes far faster; beyond this the pose is
                    # old enough that acting on it is a mistake.
                    "localization": freshness(age, 2.0),
                    "lidar": freshness(scan_age, 2.0),
                    "detector": "ok" if check is not None else "unknown",
                },
                "stamp": node.get_clock().now().nanoseconds / 1e9,
            }

        if cmd == "reachable":
            timeout = float(req.get("timeout", 30.0))
            answer = node.ask_reachable(req.get("rooms"), timeout)
            if answer is None:
                return {"ok": False, "error": "timeout",
                        "detail": "reachability_server did not answer; is it running?"}
            return answer

        if cmd == "cancel":
            node.cancel_pub.publish(Bool(data=True))
            return {"ok": True, "cancelled": True}

        if cmd == "goto":
            return self.do_goto(node, req)

        if cmd == "check_object":
            objects = req.get("objects", req.get("object"))
            if isinstance(objects, str):
                objects = [o.strip() for o in objects.split(",") if o.strip()]
            if not objects:
                return {"ok": False, "error": "bad_request",
                        "detail": "check_object needs 'objects'"}
            dwell = float(req.get("dwell", 3.0))
            answer = node.ask_check(objects, dwell, dwell + float(req.get("grace", 20.0)))
            if answer is None:
                return {"ok": False, "error": "timeout",
                        "detail": "object_verifier did not answer; is it running?"}
            return answer

        return {"ok": False, "error": "unknown_cmd", "detail": str(cmd)}

    def do_goto(self, node, req):
        wait = bool(req.get("wait", False))
        waiter = node.register_goal_waiter() if wait else None

        if "room" in req:
            with node.lock:
                known = {r["name"] for r in node.rooms.get("rooms", [])}
            # Check locally so an unknown name is a clean error rather than an
            # UNKNOWN_ROOM status the caller has to notice out of band.
            if known and req["room"] not in known:
                if waiter:
                    with node.lock:
                        if waiter in node._goal_waiters:
                            node._goal_waiters.remove(waiter)
                return {"ok": False, "error": "unknown_room",
                        "detail": f"{req['room']} not in {sorted(known)}"}
            node.room_goal_pub.publish(String(data=req["room"]))
        elif "x" in req and "y" in req:
            p = PoseStamped()
            p.header.frame_id = "map"
            p.header.stamp = node.get_clock().now().to_msg()
            p.pose.position.x = float(req["x"])
            p.pose.position.y = float(req["y"])
            yaw = float(req.get("yaw", 0.0))
            p.pose.orientation.z = math.sin(yaw / 2.0)
            p.pose.orientation.w = math.cos(yaw / 2.0)
            node.goal_pub.publish(p)
        else:
            if waiter:
                with node.lock:
                    if waiter in node._goal_waiters:
                        node._goal_waiters.remove(waiter)
            return {"ok": False, "error": "bad_request",
                    "detail": "goto needs 'room' or 'x'/'y'"}

        if not wait:
            return {"ok": True, "accepted": True}

        answer = waiter.wait(float(req.get("timeout", 180.0)))
        if answer is None:
            return {"ok": False, "error": "timeout",
                    "detail": "no terminal navigation status arrived in time"}
        return {"ok": True, **answer}


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1",
                    help="0.0.0.0 to accept clients from the lab LAN "
                         "(no authentication -- see module docstring)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    args = ap.parse_args()

    rclpy.init()
    node = ApiNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    server = Server((args.host, args.port), Handler)
    server.ros = node
    node.get_logger().info(f"nav_api listening on {args.host}:{args.port}")
    if args.host not in ("127.0.0.1", "localhost"):
        node.get_logger().warning(
            "bound to a non-loopback address: anyone who can reach this port "
            "can walk the robot")

    # The socket server runs in the background and the executor holds the main
    # thread, not the other way round. rclpy installs its own SIGINT/SIGTERM
    # handlers which tear the context down without stopping the process, so a
    # foreground serve_forever() would keep accepting clients and answer every
    # one of them with "publisher's context is invalid" -- a server that looks
    # alive, does nothing, and ignores Ctrl-C. Spinning here means shutdown
    # returns control and the socket closes with it.
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
