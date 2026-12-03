#!/usr/bin/env python3
"""Room-name-level navigation interface.

An external high-level decision module speaks in semantic targets ("office"),
not coordinates. This node is the translation layer, and the place where
room-level identity is defined.

  Subscribe  /g1_nav/goto_room   (std_msgs/String)  -- a room name
  Publish    /g1_nav/goal        (geometry_msgs/PoseStamped)
             -- consumed by nav_feedback_server, which wraps Nav2 and reports
                on /g1_nav/status
  Publish    /g1_nav/status      (std_msgs/String)
             -- "UNKNOWN_ROOM:<name>" if the name isn't in rooms.yaml
  Publish    /g1_nav/rooms       (std_msgs/String, transient-local JSON)
             -- the room list, so a caller can discover what exists without
                reading rooms.yaml off this machine's disk
  Publish    /g1_nav/current_room (std_msgs/String, 2 Hz)
             -- which room the robot is in right now, "" when it is not in
                any of them

Room coordinates live in config/rooms.yaml and are only valid against the
frozen (saved) map -- see the comments there.

## A room is a goal point plus a region

A goal only needs a point. "Which room am I in?" and "is the object I just
saw in the office or the corridor?" need an extent, so each room carries a
region as well: a `polygon` outline. A room without one can still be
definition lives in `room_geometry.py`, shared by everything that needs it.

If several regions overlap, the nearest centre wins. If none contain the
robot, `current_room` is empty rather than a guess, because a caller
updating its belief about what a room contains must not attribute an
observation to a room the robot was only walking past.
"""
import json
import math
import os

import yaml

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

import tf2_ros

from ament_index_python.packages import get_package_share_directory

from g1_isaac_nav import room_geometry


class RoomGoalServer(Node):
    def __init__(self):
        super().__init__("room_goal_server")
        # Prefer the source-tree file: room_manager_gui writes there (the
        # installed copy is a symlink into build/ under symlink-install, so
        # writes to it are lost on the next colcon build).
        source_rooms = "/home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav/config/rooms.yaml"
        share_rooms = os.path.join(
            get_package_share_directory("g1_isaac_nav"), "config", "rooms.yaml"
        )
        default_rooms = source_rooms if os.path.exists(source_rooms) else share_rooms
        self.declare_parameter("rooms_file", default_rooms)
        self.declare_parameter("robot_frame", "base_link")
        self.declare_parameter("map_frame", "map")
        self.rooms_file = self.get_parameter("rooms_file").get_parameter_value().string_value
        self.robot_frame = self.get_parameter("robot_frame").value
        self.map_frame = self.get_parameter("map_frame").value

        self.rooms = {}
        self._rooms_mtime = None
        self._reload_if_changed(force=True)

        self.goal_pub = self.create_publisher(PoseStamped, "/g1_nav/goal", 10)
        self.status_pub = self.create_publisher(String, "/g1_nav/status", 10)
        # Transient-local so a module that starts later still receives the
        # room list without having to ask for it.
        latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.rooms_pub = self.create_publisher(String, "/g1_nav/rooms", latched)
        self.current_room_pub = self.create_publisher(String, "/g1_nav/current_room", 10)
        self.create_subscription(String, "/g1_nav/goto_room", self.on_goto_room, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self._last_room = None
        self._publish_room_list()
        self.create_timer(0.5, self.on_tick)

    # ------------------------------------------------------------------ rooms

    def _reload_if_changed(self, force=False):
        """Re-read rooms.yaml when it changes on disk.

        Without this the node serves whatever it read at startup, so editing
        a room in the GUI and saving would still drive the robot to the old
        coordinates until the node was restarted.
        """
        try:
            mtime = os.path.getmtime(self.rooms_file)
        except OSError as e:
            if force:
                self.get_logger().error(f"Cannot stat {self.rooms_file}: {e}")
            return False
        if not force and mtime == self._rooms_mtime:
            return False
        try:
            with open(self.rooms_file) as f:
                rooms = (yaml.safe_load(f) or {}).get("rooms", {}) or {}
        except Exception as e:
            self.get_logger().error(f"Failed to read {self.rooms_file}: {e}")
            return False
        self.rooms = rooms
        self._rooms_mtime = mtime
        self.get_logger().info(
            f"Loaded {len(self.rooms)} rooms from {self.rooms_file}: {list(self.rooms)}")
        return True

    def _publish_room_list(self):
        payload = {
            "rooms": [
                {"name": name,
                 "x": float(r["x"]), "y": float(r["y"]),
                 "yaw": float(r.get("yaw", 0.0)),
                 # Present only when the room is defined by an outline. A
                 # caller that wants to reason about the area itself needs
                 # the corners, not just a centre.
                 "polygon": [list(p) for p in (room_geometry.valid_polygon(r) or [])],
                 "region": room_geometry.describe(r)}
                for name, r in self.rooms.items()
            ],
            "frame_id": self.map_frame,
        }
        self.rooms_pub.publish(String(data=json.dumps(payload)))

    # ------------------------------------------------------------- current room

    def robot_xy(self):
        """Robot position in the map frame, or None if TF isn't ready."""
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, self.robot_frame, rclpy.time.Time())
        except Exception:
            return None
        return tf.transform.translation.x, tf.transform.translation.y

    def room_containing(self, x, y):
        """Which room's region contains (x, y); None if outside all of them."""
        return room_geometry.room_containing(self.rooms, x, y)

    def on_tick(self):
        if self._reload_if_changed():
            self._publish_room_list()

        xy = self.robot_xy()
        if xy is None:
            return
        name = self.room_containing(*xy) or ""
        self.current_room_pub.publish(String(data=name))
        if name != self._last_room:
            self.get_logger().info(f"current_room -> '{name}'")
            self._last_room = name

    # ------------------------------------------------------------------ goals

    def on_goto_room(self, msg: String):
        if self._reload_if_changed():
            self._publish_room_list()
        name = msg.data.strip()
        room = self.rooms.get(name)
        if room is None:
            self.get_logger().error(f"Unknown room: '{name}' (known: {list(self.rooms)})")
            self.status_pub.publish(String(data=f"UNKNOWN_ROOM:{name}"))
            return

        goal = PoseStamped()
        goal.header.frame_id = self.map_frame
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(room["x"])
        goal.pose.position.y = float(room["y"])
        yaw = float(room.get("yaw", 0.0))
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)

        self.get_logger().info(
            f"goto_room '{name}' -> ({room['x']:.2f}, {room['y']:.2f}, yaw={yaw:.2f})")
        self.goal_pub.publish(goal)


def main(args=None):
    rclpy.init(args=args)
    node = RoomGoalServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
