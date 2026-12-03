#!/usr/bin/env python3
"""Ask "can I get there from here?" without moving the robot.

An external decision module that reasons about semantic targets needs to
separate two questions:

  1. What would satisfy the request?   (its problem -- it never sees the map)
  2. What can the robot currently get to?   (this node)

Intersecting the two answers is what makes it possible to say "nothing that
satisfies the request is reachable" as a decision, rather than discovering it
by driving at each candidate in turn and failing.

This node answers (2) as a query, using Nav2's `ComputePathToPose` action --
the planner alone, no controller, no motion. A path is computed from the
robot's *current* pose (`use_start: false`) to each candidate and thrown
away; only its existence and length are reported.

Interface:
  Subscribe  /g1_nav/check_reachable  (std_msgs/String) -- the query
  Publish    /g1_nav/reachable        (std_msgs/String) -- JSON answer

Query forms, all accepted on the same topic:
  "*"                       every room in rooms.yaml
  "office"                  one room
  "office, meeting_room"    several rooms
  {"rooms": ["office"]}     same, as JSON
  {"poses": [{"x": 1.0, "y": 2.0}], "rooms": ["office"]}
                            rooms and/or raw map-frame coordinates
  {"rooms": "*", "query_id": "abc"}
                            query_id is echoed back, for matching answers to
                            questions when several are in flight

Answer:
  {"query_id": "abc",
   "ok": true,
   "stamp": 1234.5,
   "reachable": ["office"],
   "unreachable": ["store_room"],
   "results": [
     {"name": "office", "x": 1.2, "y": 3.4, "reachable": true,
      "path_length_m": 4.21, "straight_line_m": 3.98, "hops": 2,
      "zone_path": ["lab", "corridor", "office"],
      "error_code": 0, "error_msg": "", "planning_time_s": 0.012},
     {"name": "store_room", ..., "reachable": false,
      "error_code": 208, "error_msg": "..."}],
   "here": "lab",
   "edges": [["corridor", "lab"], ["corridor", "office"]]}

`hops` is what a caller should rank candidates by: the fewest doorways
between the robot and that room, on the graph the current routes reveal. The
decision module's world state is region-level and holds no metric distance,
so "nearest" means fewest rooms crossed. `path_length_m` is reported
alongside for logging and for callers that want metres; straight-line
distance is misleading indoors, where the nearest room by metres can be the
furthest by walking.

`reachable: false` is only ever reported when the planner actually ran and
refused. If the query itself could not be carried out -- Nav2 down, no
transform, robot mid-goal -- the answer is `{"ok": false, "error": ...}` with
no per-room verdicts at all. This distinction matters: "the planner says
there is no path" is evidence about the world and a caller may abstain on it,
whereas "I could not ask" is not, and must never be mistaken for it.

## Why queries are refused while the robot is navigating

Nav2's planner_server serves one `ComputePathToPose` goal at a time, and the
running behaviour tree is itself calling it to replan (RateController hz=3.0
in navigate_to_pose_no_spin.xml). A query sent mid-goal preempts the BT's own
planning request and can abort the navigation it interrupted. So by default a
query arriving while a goal is active is refused with
`error: "busy_navigating"` rather than silently risking the walk.

This is not much of a restriction in practice: the reachability question
arises before choosing where to go, or after arriving or being blocked -- in
all of which the robot is stopped. Set `allow_while_navigating: true` if you
accept the risk.
"""
import json
import math
import os
import threading
import time

import yaml

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.action.client import GoalStatus
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from g1_isaac_nav.room_geometry import room_containing
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from nav2_msgs.action import ComputePathToPose

from ament_index_python.packages import get_package_share_directory

DEFAULT_ROOMS = "/home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav/config/rooms.yaml"

# Statuses that mean "the robot is under way, do not disturb the planner".
BUSY_STATUSES = {"NAVIGATING"}


def path_length(path):
    total = 0.0
    poses = path.poses
    for a, b in zip(poses, poses[1:]):
        total += math.hypot(
            b.pose.position.x - a.pose.position.x,
            b.pose.position.y - a.pose.position.y,
        )
    return total


def zone_sequence(path, rooms):
    """The rooms a planned path passes through, in order, without repeats.

    Consecutive poses inside the same room collapse to one entry, and poses in
    no room at all -- a corridor, a doorway, anything outside every polygon --
    are skipped rather than breaking the run, so a route that crosses a
    hallway between two rooms still reads as one transition.
    """
    seq = []
    for ps in path.poses:
        name = room_containing(rooms, ps.pose.position.x, ps.pose.position.y)
        if name and (not seq or seq[-1] != name):
            seq.append(name)
    return seq


def adjacency(sequences):
    """The room graph the planned routes reveal, as a sorted edge list.

    Kept separate from the hop count because the edge list is evidence and
    the hop count is a summary of it. "Nearest" is defined on this graph, so
    a reader checking a ranking after the fact needs the graph that produced
    it -- a barrier closes a doorway by deleting an edge, and two runs whose
    hop counts differ are only comparable once you can see which edge went
    away. It costs nothing to carry and cannot be reconstructed later.
    """
    edges = set()
    for seq in sequences:
        for a, b in zip(seq, seq[1:]):
            edges.add((a, b) if a <= b else (b, a))
    return sorted([a, b] for a, b in edges)


def hops_from_graph(sequences, start):
    """Fewest doorway crossings from `start`, on the graph the paths reveal.

    The decision module ranks candidates by hops, not by metres: the
    formulation is region-level and holds no metric distance, and "nearest"
    means the fewest rooms crossed. Ranking by path length instead answers a
    different question and can order two candidates the other way round -- a
    room two doors away down a short corridor against one next door across a
    long hall.

    The graph is not configured anywhere. Every planned path names the rooms
    it crosses, so each consecutive pair in one of those sequences is a pair
    the robot can walk between right now, and the union of those pairs is the
    adjacency graph as it currently stands. A barrier that closes a doorway
    removes the paths through it, so the edge disappears with them -- the
    graph tracks the world without anyone maintaining it.
    """
    adj = {}
    for a, b in adjacency(sequences):
        adj.setdefault(a, set()).add(b)
        adj.setdefault(b, set()).add(a)
    if start is None:
        return {}
    out, frontier, depth = {start: 0}, [start], 0
    while frontier:
        depth += 1
        nxt = []
        for node in frontier:
            for nb in adj.get(node, ()):
                if nb not in out:
                    out[nb] = depth
                    nxt.append(nb)
        frontier = nxt
    return out


class ReachabilityServer(Node):
    def __init__(self):
        super().__init__("reachability_server")

        share_rooms = os.path.join(
            get_package_share_directory("g1_isaac_nav"), "config", "rooms.yaml")
        default_rooms = DEFAULT_ROOMS if os.path.exists(DEFAULT_ROOMS) else share_rooms
        self.declare_parameter("rooms_file", default_rooms)
        self.declare_parameter("planner_id", "GridBased")
        self.declare_parameter("per_query_timeout", 5.0)
        self.declare_parameter("allow_while_navigating", False)

        self.rooms_file = self.get_parameter("rooms_file").value
        self.planner_id = self.get_parameter("planner_id").value
        self.timeout = float(self.get_parameter("per_query_timeout").value)
        self.allow_while_navigating = bool(
            self.get_parameter("allow_while_navigating").value)

        self._rooms_mtime = None
        self.rooms = {}
        self._load_rooms(force=True)

        self._nav_status = "IDLE"
        self._busy = threading.Lock()

        cb = ReentrantCallbackGroup()
        self._planner = ActionClient(
            self, ComputePathToPose, "compute_path_to_pose", callback_group=cb)
        self.answer_pub = self.create_publisher(String, "/g1_nav/reachable", 10)
        self.create_subscription(String, "/g1_nav/check_reachable",
                                 self.on_query, 10, callback_group=cb)
        self.create_subscription(String, "/g1_nav/status",
                                 self.on_nav_status, 10, callback_group=cb)

        self.get_logger().info(
            "reachability_server ready. Publish a room name, a comma-separated "
            "list, '*', or JSON on /g1_nav/check_reachable; answer arrives on "
            "/g1_nav/reachable.")

    # ------------------------------------------------------------- bookkeeping

    def _load_rooms(self, force=False):
        try:
            mtime = os.path.getmtime(self.rooms_file)
        except OSError as e:
            if force:
                self.get_logger().error(f"Cannot stat {self.rooms_file}: {e}")
            return
        if not force and mtime == self._rooms_mtime:
            return
        try:
            with open(self.rooms_file) as f:
                self.rooms = (yaml.safe_load(f) or {}).get("rooms", {}) or {}
            self._rooms_mtime = mtime
        except Exception as e:
            self.get_logger().error(f"Failed to read {self.rooms_file}: {e}")

    def on_nav_status(self, msg: String):
        self._nav_status = msg.data.split(":")[0]

    def _answer(self, payload):
        self.answer_pub.publish(String(data=json.dumps(payload)))

    def _refuse(self, query_id, error, detail=""):
        self.get_logger().warning(f"query refused: {error} {detail}")
        self._answer({
            "query_id": query_id,
            "ok": False,
            "error": error,
            "detail": detail,
            "stamp": self.get_clock().now().nanoseconds / 1e9,
        })

    # ------------------------------------------------------------------ query

    @staticmethod
    def _parse(text):
        """Accept a bare name, a comma list, '*', or a JSON object."""
        text = text.strip()
        if text.startswith("{"):
            obj = json.loads(text)
            rooms = obj.get("rooms", [])
            if isinstance(rooms, str):
                rooms = ["*"] if rooms.strip() == "*" else [
                    r.strip() for r in rooms.split(",") if r.strip()]
            return rooms, obj.get("poses", []) or [], obj.get("query_id")
        return [r.strip() for r in text.split(",") if r.strip()], [], None

    def on_query(self, msg: String):
        try:
            rooms, poses, query_id = self._parse(msg.data)
        except Exception as e:
            self._refuse(None, "bad_query", f"{e}")
            return
        # Run off the callback thread: each candidate is a full action
        # round-trip, and this must not block incoming status updates.
        threading.Thread(target=self._run_query,
                         args=(rooms, poses, query_id), daemon=True).start()

    def _run_query(self, rooms, poses, query_id):
        if not self._busy.acquire(blocking=False):
            self._refuse(query_id, "query_in_progress",
                         "another reachability query is still running")
            return
        try:
            self._run_query_locked(rooms, poses, query_id)
        except Exception as e:
            self._refuse(query_id, "internal_error", f"{e}")
        finally:
            self._busy.release()

    def _run_query_locked(self, rooms, poses, query_id):
        if self._nav_status in BUSY_STATUSES and not self.allow_while_navigating:
            self._refuse(query_id, "busy_navigating",
                         "robot has an active goal; cancel it or set "
                         "allow_while_navigating")
            return

        self._load_rooms()

        targets = []   # (name, x, y, yaw)
        unknown = []
        if rooms == ["*"] or "*" in rooms:
            wanted = list(self.rooms)
        else:
            wanted = rooms
        for name in wanted:
            room = self.rooms.get(name)
            if room is None:
                unknown.append(name)
                continue
            targets.append((name, float(room["x"]), float(room["y"]),
                            float(room.get("yaw", 0.0))))
        for i, p in enumerate(poses):
            targets.append((p.get("name", f"pose_{i}"), float(p["x"]),
                            float(p["y"]), float(p.get("yaw", 0.0))))

        if not targets:
            self._refuse(query_id, "no_valid_targets",
                         f"unknown rooms: {unknown}" if unknown
                         else "query named nothing")
            return

        if not self._planner.wait_for_server(timeout_sec=3.0):
            self._refuse(query_id, "planner_unavailable",
                         "compute_path_to_pose action server not up -- is Nav2 running?")
            return

        results = []
        for name, x, y, yaw in targets:
            results.append(self._check_one(name, x, y, yaw))

        # Hop counts, derived once every route is known. The graph comes from
        # the routes themselves (see hops_from_graph), so it needs no
        # configuration and closes an edge as soon as a barrier closes the
        # doorway behind it.
        # Every route starts where the robot is, so the first room named by
        # any of them is the room the robot is in. No transform lookup, and
        # nothing to disagree with the planner about.
        here = next((r["zone_path"][0] for r in results
                     if r.get("zone_path")), None)
        sequences = [r.get("zone_path") or [] for r in results]
        edges = adjacency(sequences)
        hops = hops_from_graph(sequences, here)
        for r in results:
            r["hops"] = hops.get(r["name"]) if r["reachable"] else None
            # A reachable room the graph never named -- the robot standing in
            # no room at all, or a route that stayed in corridors -- gets the
            # transitions along its own route rather than nothing, so the
            # selector still has an ordering.
            if r["reachable"] and r["hops"] is None:
                zp = r.get("zone_path") or []
                r["hops"] = max(0, len(zp) - 1) if zp else None

        payload = {
            "query_id": query_id,
            "ok": True,
            "stamp": self.get_clock().now().nanoseconds / 1e9,
            "reachable": [r["name"] for r in results if r["reachable"]],
            "unreachable": [r["name"] for r in results if not r["reachable"]],
            "results": results,
            # The graph the hop counts were read off, and the room the robot
            # was in when they were. Both are momentary: the graph is rebuilt
            # from the routes of this query alone, so it reflects the doorways
            # that are open right now.
            "here": here,
            "edges": edges,
        }
        if unknown:
            payload["unknown_rooms"] = unknown
        self._answer(payload)
        self.get_logger().info(
            f"reachable={payload['reachable']} unreachable={payload['unreachable']}")

    def _check_one(self, name, x, y, yaw):
        goal = ComputePathToPose.Goal()
        goal.use_start = False           # plan from wherever the robot is now
        goal.planner_id = self.planner_id
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = "map"
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.goal.pose.position.x = x
        goal.goal.pose.position.y = y
        goal.goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.goal.pose.orientation.w = math.cos(yaw / 2.0)

        out = {"name": name, "x": x, "y": y, "reachable": False,
               "path_length_m": None, "error_code": None, "error_msg": ""}

        send_future = self._planner.send_goal_async(goal)
        if not self._wait(send_future, self.timeout):
            out["error_msg"] = "timed out submitting goal to planner"
            return out
        handle = send_future.result()
        if not handle.accepted:
            out["error_msg"] = "planner rejected the query"
            return out

        result_future = handle.get_result_async()
        if not self._wait(result_future, self.timeout):
            handle.cancel_goal_async()
            out["error_msg"] = f"planner did not answer within {self.timeout}s"
            return out

        wrapper = result_future.result()
        res = wrapper.result
        out["error_code"] = int(getattr(res, "error_code", 0))
        out["error_msg"] = getattr(res, "error_msg", "")
        pt = getattr(res, "planning_time", None)
        if pt is not None:
            out["planning_time_s"] = round(pt.sec + pt.nanosec / 1e9, 4)

        succeeded = wrapper.status == GoalStatus.STATUS_SUCCEEDED
        n_poses = len(res.path.poses) if res.path.poses else 0
        # A "succeeded" empty path is not a route to anywhere. Treat it as
        # unreachable rather than reporting a 0 m walk to the target.
        if succeeded and out["error_code"] == 0 and n_poses > 0:
            out["reachable"] = True
            out["path_length_m"] = round(path_length(res.path), 3)
            first = res.path.poses[0].pose.position
            out["straight_line_m"] = round(math.hypot(x - first.x, y - first.y), 3)
            # The rooms this route crosses. Turned into hop counts once every
            # room has been planned, because the graph they imply is only
            # complete then.
            out["zone_path"] = zone_sequence(res.path, self.rooms)
        elif succeeded and n_poses == 0:
            out["error_msg"] = out["error_msg"] or "planner returned an empty path"
        return out

    @staticmethod
    def _wait(future, timeout):
        """Wait for a future resolved by another executor thread.

        Cannot use spin_until_future_complete here: this runs inside a
        callback, and re-entering the executor from a callback deadlocks.
        The node runs on a MultiThreadedExecutor, so the future is resolved
        by a different thread while this one sleeps.
        """
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > deadline:
                return False
            time.sleep(0.01)
        return True


def main(args=None):
    rclpy.init(args=args)
    node = ReachabilityServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
