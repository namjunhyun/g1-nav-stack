#!/usr/bin/env python3
"""Publish rooms.yaml as RViz markers so the zones can be checked against the
real map, live.

room_manager_gui does this too, but it is a whole Qt application for recording
and driving. This just draws what is already in the file -- run it next to a
mapping or navigation stack, look at RViz, close it again. It republishes on
mtime change, so editing rooms.yaml (or redrawing with draw_rooms.py) updates
the picture without a restart.

    ros2 run g1_isaac_nav show_rooms
    ros2 run g1_isaac_nav show_rooms --rooms /path/to/rooms.yaml

localize_only.launch.py starts it for you.

RViz's "Rooms" display is already pointed at /g1_nav/room_markers in
config/g1_real_mapping.rviz.
"""
import time
import argparse
import math
import os
import pathlib

import sys

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray

# Same resolution as room_goal_server: prefer the source-tree file, because
# that is where draw_rooms.py and room_manager_gui write. Under
# symlink-install the installed copy is a symlink into build/, so a write
# there is lost at the next colcon build -- and the two nodes must be reading
# the same file or RViz shows zones the robot is not using.
SOURCE_ROOMS = "/home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav/config/rooms.yaml"


def _default_rooms():
    if os.path.exists(SOURCE_ROOMS):
        return SOURCE_ROOMS
    return os.path.join(
        get_package_share_directory("g1_isaac_nav"), "config", "rooms.yaml")

PALETTE = [(1.00, 0.63, 0.35), (0.35, 0.86, 0.47),
           (0.35, 0.59, 0.90), (0.75, 0.47, 0.86)]


class ShowRooms(Node):
    def __init__(self, path, frame):
        super().__init__("show_rooms")
        self.path = pathlib.Path(path)
        self.frame = frame
        self.pub = self.create_publisher(MarkerArray, "/g1_nav/room_markers", 1)
        self._mtime = None
        # One DELETEALL at startup, and never again. RViz keeps every marker it
        # was ever sent until something deletes it, so markers from a previous
        # version of this node -- or from the GUI back when it drew zones too
        # -- sit on screen forever: the blue arrows next to the coloured ones
        # on 2026-09-08 were exactly that, ghosts of code that no longer runs.
        # Sending it EVERY tick is the other mistake, and is what made the
        # zones blink; once, on the way up, is the whole of the correct amount.
        self._swept = False
        # THE ONLY thing that draws zones. room_manager_gui deliberately does
        # not: it used to draw its in-memory copy alongside this one, so every
        # zone carried two heading arrows and moving a zone in the tool moved
        # one of them while the other stayed on the saved pose (2026-09-08).
        # What is on screen is now always what is in rooms.yaml -- redrawn
        # within a second of the file changing, so saving in the tool updates
        # the display and nothing else does.
        self._rooms = {}
        self.create_timer(1.0, self.tick)

    def tick(self):
        try:
            mtime = self.path.stat().st_mtime
        except OSError as e:
            self.get_logger().warn(f"cannot read {self.path}: {e}")
            return
        if not self._swept:
            self._swept = True
            wipe = MarkerArray()
            c = Marker()
            c.header.frame_id = self.frame
            c.header.stamp = self.get_clock().now().to_msg()
            c.action = Marker.DELETEALL
            wipe.markers.append(c)
            self.pub.publish(wipe)
            self._mtime = None          # force a full redraw right after
            return
        if mtime != self._mtime:
            self._mtime = mtime
            data = yaml.safe_load(self.path.read_text()) or {}
            self._rooms = data.get("rooms") or {}
            drawn_n = [n for n, r in self._rooms.items() if r.get("polygon")]
            plain = [n for n, r in self._rooms.items() if not r.get("polygon")]
            self.get_logger().info(
                f"{len(drawn_n)} zone(s): {', '.join(sorted(drawn_n))}"
                + (f"   |   waypoints, not drawn: {', '.join(sorted(plain))}"
                   if plain else ""))
        self.pub.publish(self.build())

    def _erase(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for mid in getattr(self, "_drawn", set()):
            d = Marker()
            d.header.frame_id, d.header.stamp = self.frame, stamp
            d.ns, d.id, d.action = "rooms", mid, Marker.DELETE
            arr.markers.append(d)
        return arr

    def _base(self, mid, mtype, r, g, b, a=1.0):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "rooms"
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
        return m

    def build(self):
        from geometry_msgs.msg import Point
        arr = MarkerArray()
# Two nodes publish to /g1_nav/room_markers -- show_rooms (the display) and
# room_manager_gui (the operator tool) -- and both used to send DELETEALL
# before their own markers. DELETEALL erases the WHOLE topic, namespace and
# all, so each one wiped the other's markers several times a second and the
# zones blinked in RViz (2026-09-08). Ids are stable per namespace now, and
# only ids that actually went away get a DELETE.
        drawn = set()

        for i, name in enumerate(sorted(self._rooms)):
            r = self._rooms[name]
            cr, cg, cb = PALETTE[i % len(PALETTE)]
            gx, gy, yaw = float(r["x"]), float(r["y"]), float(r.get("yaw", 0.0))

            poly = r.get("polygon")
            if poly:
                m = self._base(i * 10, Marker.LINE_STRIP, cr, cg, cb)
                m.scale.x = 0.04
                pts = [Point(x=float(p[0]), y=float(p[1]), z=0.02) for p in poly]
                m.points = pts + [pts[0]]          # close it
                arr.markers.append(m); drawn.add(m.id)

            if not poly:
                # A room with no outline has no region, so there is nothing to
                # draw and nothing to attribute an observation to. Skip it
                # entirely rather than putting a dot and a "(NO REGION)" label
                # on the map: START is deliberately region-less -- it is the
                # taped mark, a place to walk to, not a zone -- and labelling
                # it as a defect is noise on every frame.
                #
                # A zone somebody forgot to draw still has to be findable, so
                # it is named in the log instead. See _warn_regionless.
                continue

            dot = self._base(i * 10 + 1, Marker.SPHERE, cr, cg, cb)
            dot.pose.position.x, dot.pose.position.y, dot.pose.position.z = gx, gy, 0.10
            dot.scale.x = dot.scale.y = dot.scale.z = 0.18
            arr.markers.append(dot)

            # where the robot ends up looking -- the camera sees this way
            ar = self._base(i * 10 + 2, Marker.ARROW, cr, cg, cb)
            ar.scale.x, ar.scale.y, ar.scale.z = 0.03, 0.08, 0.10
            ar.points = [Point(x=gx, y=gy, z=0.10),
                         Point(x=gx + 0.6 * math.cos(yaw),
                               y=gy + 0.6 * math.sin(yaw), z=0.10)]
            arr.markers.append(ar)

            tx = self._base(i * 10 + 3, Marker.TEXT_VIEW_FACING, 1.0, 1.0, 1.0)
            tx.pose.position.x, tx.pose.position.y, tx.pose.position.z = gx, gy, 0.55
            tx.scale.z = 0.35
            tx.text = name
            arr.markers.append(tx)
        for gone in getattr(self, "_drawn", set()) - drawn:
            d = Marker()
            d.header.frame_id = self.frame
            d.header.stamp = self.get_clock().now().to_msg()
            d.ns, d.id, d.action = "rooms", gone, Marker.DELETE
            arr.markers.append(d)
        self._drawn = drawn
        return arr


def main(argv=None):
    # Launch passes --ros-args ...; argparse must not choke on them.
    argv = sys.argv[1:] if argv is None else argv
    if "--ros-args" in argv:
        argv = argv[:argv.index("--ros-args")]
    ap = argparse.ArgumentParser()
    ap.add_argument("--rooms", default=_default_rooms())
    ap.add_argument("--frame", default="map")
    a = ap.parse_args(argv)
    rclpy.init()
    n = ShowRooms(a.rooms, a.frame)
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
