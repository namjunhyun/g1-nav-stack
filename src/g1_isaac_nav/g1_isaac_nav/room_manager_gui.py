#!/usr/bin/env python3
"""GUI for defining, visualizing and driving to named rooms.

Replaces hand-editing rooms.yaml with coordinates read off RViz. It does
three things:

  1. Capture: press "Use robot pose" to fill x/y/yaw from where the robot is
     standing right now (map frame). Walk the robot to a room, click, name
     it, save -- no manual coordinate transcription.
  2. Visualize: every room is published as a MarkerArray on
     /g1_nav/room_markers (arrow + text label) so the rooms show up in RViz
     alongside the map. Also republished whenever the table changes.
  3. Drive: "Go" sends the selected room through the normal interface
     (/g1_nav/goto_room, or /g1_nav/goal directly if room_goal_server isn't
     running) and shows the NAVIGATING / REACHED / BLOCKED_UNREACHABLE
     status that comes back on /g1_nav/status.

Coordinates are in the map frame and are only meaningful against a FROZEN
map -- with live SLAM the origin moves every session. See rooms.yaml.

Run:
    ros2 run g1_isaac_nav room_manager_gui
"""
import math
import os
import time
import sys
import threading

import yaml

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Point, PointStamped
from std_msgs.msg import String, ColorRGBA, Bool
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_point

from ament_index_python.packages import get_package_share_directory

from g1_isaac_nav import room_geometry

from PyQt6.QtCore import Qt, QTimer, pyqtSignal
from PyQt6.QtWidgets import (
    QApplication, QWidget, QVBoxLayout, QHBoxLayout, QPushButton, QLabel,
    QLineEdit, QTableWidget, QTableWidgetItem, QMessageBox, QHeaderView,
    QAbstractItemView,
)


DEFAULT_ROOMS = os.path.join(
    get_package_share_directory("g1_isaac_nav"), "config", "rooms.yaml"
)
# Written back to the source tree, not the install share dir: the install
# copy is a symlink into build/ (symlink-install), so saving there would be
# lost on the next colcon build.
SOURCE_ROOMS = "/home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav/config/rooms.yaml"


class RoomBackend(Node):
    """ROS side: pose lookup, marker publishing, goal dispatch."""

    def __init__(self):
        super().__init__("room_manager_gui")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.marker_pub = self.create_publisher(MarkerArray, "/g1_nav/room_markers", 1)
        self.room_pub = self.create_publisher(String, "/g1_nav/goto_room", 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/g1_nav/goal", 10)
        self.cancel_pub = self.create_publisher(Bool, "/g1_nav/cancel", 10)
        self.status = "(no status yet)"
        self.create_subscription(String, "/g1_nav/status", self._on_status, 10)

        # Drawing a room on the map reuses RViz's built-in "Publish Point"
        # tool, so no custom RViz plugin has to be built and installed. The
        # cost is that /clicked_point is shared with click_to_goal, which
        # would otherwise treat each corner as a navigation goal -- hence the
        # explicit capture flag it listens to.
        self.capture_pub = self.create_publisher(Bool, "/g1_nav/region_capture", 10)
        self.preview_pub = self.create_publisher(
            MarkerArray, "/g1_nav/region_preview", 1)
        self._capturing = False
        self._clicks = []
        self._max_clicks = 3
        self._clicks_lock = threading.Lock()
        self._click_error = None
        self.create_subscription(PointStamped, "/clicked_point", self._on_click, 10)

    def _on_click(self, msg: PointStamped):
        """Collect a corner click, in the map frame whatever RViz sent.

        RViz stamps /clicked_point with its current Fixed Frame, and this
        config's is `odom`, not `map`. rooms.yaml coordinates are defined in
        the map frame, so storing the raw click wrote odom numbers into a
        map-frame file: under live SLAM the two drift apart at every loop
        closure, and the rectangle landed somewhere other than where it was
        clicked. Transform first, and drop the click rather than guess if
        the transform is not available.
        """
        if not self._capturing:
            return
        src = msg.header.frame_id or "map"
        if src != "map":
            try:
                tf = self.tf_buffer.lookup_transform("map", src, rclpy.time.Time())
                msg = do_transform_point(msg, tf)
            except Exception as e:
                self.get_logger().error(
                    f"ignoring click: cannot transform {src} -> map ({e})")
                self._click_error = f"click ignored: no {src} -> map transform"
                return
        self._click_error = None
        with self._clicks_lock:
            if len(self._clicks) < self._max_clicks:
                self._clicks.append((msg.point.x, msg.point.y))

    def start_capture(self, max_clicks=3):
        """Begin collecting corner clicks.

        The rectangle mode wants exactly three; the free polygon mode wants as
        many as the operator cares to click, so the cap is per-capture rather
        than hardcoded. It was fixed at 3, which silently discarded every
        corner after the third.
        """
        with self._clicks_lock:
            self._clicks = []
            self._max_clicks = max_clicks
        self._capturing = True
        self.capture_pub.publish(Bool(data=True))

    def stop_capture(self):
        self._capturing = False
        self.capture_pub.publish(Bool(data=False))
        self.publish_preview([])

    def capturing(self):
        return self._capturing

    def clicks(self):
        with self._clicks_lock:
            return list(self._clicks)

    def click_error(self):
        return self._click_error

    def undo_click(self):
        with self._clicks_lock:
            if self._clicks:
                self._clicks.pop()

    def publish_preview(self, pts, rect=None):
        """Show the clicks and the provisional rectangle while drawing."""
        arr = MarkerArray()
        # DELETEALL here too, even with a namespace set on it: RViz ignores the
        # namespace on a DELETEALL and clears the topic, which took the zone
        # outlines down with the preview every time a click landed.
        now = self.get_clock().now().to_msg()
        shown = set()

        for i, (px, py) in enumerate(pts):
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = now
            m.ns = "region_preview"
            m.id = 100 + i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = px, py, 0.05
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.18
            m.color = ColorRGBA(r=1.0, g=0.75, b=0.0, a=0.95)
            arr.markers.append(m); shown.add(m.id)

        if rect:
            edge = Marker()
            edge.header.frame_id = "map"
            edge.header.stamp = now
            edge.ns = "region_preview"
            edge.id = 200
            edge.type = Marker.LINE_STRIP
            edge.action = Marker.ADD
            edge.pose.orientation.w = 1.0
            edge.scale.x = 0.05
            edge.color = ColorRGBA(r=1.0, g=0.75, b=0.0, a=0.9)
            for px, py in list(rect) + [rect[0]]:
                edge.points.append(Point(x=float(px), y=float(py), z=0.03))
            arr.markers.append(edge); shown.add(edge.id)
        for gone in getattr(self, "_preview_ids", set()) - shown:
            d = Marker()
            d.header.frame_id, d.header.stamp = "map", now
            d.ns, d.id, d.action = "region_preview", gone, Marker.DELETE
            arr.markers.append(d)
        self._preview_ids = shown
        self.preview_pub.publish(arr)

    def _on_status(self, msg: String):
        self.status = msg.data

    def robot_pose(self):
        """(x, y, yaw) of base_link in the map frame, or None."""
        for frame in ("map", "odom"):
            try:
                t = self.tf_buffer.lookup_transform(frame, "base_link", rclpy.time.Time())
            except Exception:
                continue
            q = t.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            return t.transform.translation.x, t.transform.translation.y, yaw, frame
        return None

    def publish_markers(self, rooms):
        """Deliberately draws nothing. show_rooms owns the zone markers.

        This used to publish its own arrows, labels and outlines for the rooms
        held in memory. show_rooms publishes the same three from rooms.yaml, so
        every zone had two of each -- and because one set was the unsaved edit
        and the other the saved file, moving a zone here moved one arrow and
        left the other behind (2026-09-08). Two drawings of the same thing that
        disagree is worse than one that lags.

        What is on screen is therefore always the SAVED file. Press
        "Save to rooms.yaml" and the display follows within a second. The
        provisional rectangle while drawing a new region is still published --
        see publish_preview -- because that has nothing saved to show yet.
        """
        return

    def send_room(self, name):
        self.room_pub.publish(String(data=name))

    def send_cancel(self):
        self.cancel_pub.publish(Bool(data=True))

    def send_goal(self, x, y, yaw):
        g = PoseStamped()
        g.header.frame_id = "map"
        g.header.stamp = self.get_clock().now().to_msg()
        g.pose.position.x = float(x)
        g.pose.position.y = float(y)
        g.pose.orientation.z = math.sin(float(yaw) / 2.0)
        g.pose.orientation.w = math.cos(float(yaw) / 2.0)
        self.goal_pub.publish(g)


class RoomManagerGui(QWidget):
    def __init__(self, backend: RoomBackend):
        super().__init__()
        self.backend = backend
        self.rooms = self._load()
        self._row_names = {}   # table row -> room name, for rename detection
        self.setWindowTitle("G1 Room Manager")
        self.resize(620, 460)
        self._build_ui()
        self._refresh_table()
        self.backend.publish_markers(self.rooms)

        # Anything an action reports stays on screen for a few seconds. The
        # nav-status tick fires every second, so without this every
        # confirmation, warning and click prompt was erased before it could
        # be read -- which made the whole GUI feel like it was ignoring you.
        self._sticky_until = 0.0

        # Keep markers alive for late RViz subscribers and refresh status.
        self.timer = QTimer(self)
        self.timer.timeout.connect(self._tick)
        self.timer.start(1000)

        # Clicks need to show up promptly or drawing feels broken; once a
        # second is too slow to feel connected to the mouse.
        self.draw_timer = QTimer(self)
        self.draw_timer.timeout.connect(self._drawing_tick_if_active)
        self.draw_timer.start(150)

    # ---------- persistence ----------

    def _load(self):
        path = SOURCE_ROOMS if os.path.exists(SOURCE_ROOMS) else DEFAULT_ROOMS
        try:
            with open(path) as f:
                data = yaml.safe_load(f) or {}
            return data.get("rooms", {}) or {}
        except Exception as e:
            QMessageBox.warning(self, "rooms.yaml", f"Could not read {path}:\n{e}")
            return {}

    def _save(self):
        header = (
            "# Named rooms.\n"
            "#\n"
            "# Coordinates are in the FROZEN map frame -- only meaningful when\n"
            "# navigating against a saved map (navigation_frozen.launch.py).\n"
            "# Under live SLAM the origin moves every run.\n"
            "#\n"
            "# Managed by room_manager_gui; hand-editing is fine too.\n"
            "# room_goal_server re-reads on mtime change, so a save takes\n"
            "# effect without a restart.\n"
            "#\n"
            "# A room is two things, and they are not the same shape:\n"
            "#\n"
            "#   goal point  x, y, yaw -- where 'go to this room' walks to and\n"
            "#               which way to face. Put it somewhere standable.\n"
            "#   region      polygon -- which\n"
            "#               floor area counts as being IN the room. Drives\n"
            "#               /g1_nav/current_room, i.e. which place an\n"
            "#               observation is attributed to. Never a goal.\n"
            "#\n"
            "# Prefer polygon: a circle big enough to reach a room's corners\n"
            "# also reaches into the corridor. Record one by selecting the room\n"
            "# and pressing 'Add corner here' at each corner (3 minimum).\n"
        )
        try:
            with open(SOURCE_ROOMS, "w") as f:
                f.write(header)
                yaml.safe_dump({"rooms": self.rooms}, f, default_flow_style=False, sort_keys=True)
            self._say(f"saved -> {SOURCE_ROOMS}")
        except Exception as e:
            QMessageBox.critical(self, "Save failed", str(e))

    # ---------- ui ----------

    def _build_ui(self):
        layout = QVBoxLayout(self)

        self.table = QTableWidget(0, 5)
        self.table.setHorizontalHeaderLabels(["room", "x", "y", "yaw(rad)", "region"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
        self.table.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        self.table.itemChanged.connect(self._on_cell_edited)
        layout.addWidget(self.table)

        form = QHBoxLayout()
        self.name_in = QLineEdit(); self.name_in.setPlaceholderText("room name (e.g. room_1)")
        self.x_in = QLineEdit(); self.x_in.setPlaceholderText("x")
        self.y_in = QLineEdit(); self.y_in.setPlaceholderText("y")
        self.yaw_in = QLineEdit(); self.yaw_in.setPlaceholderText("yaw")
        for w in (self.name_in, self.x_in, self.y_in, self.yaw_in):
            form.addWidget(w)
        layout.addLayout(form)

        row1 = QHBoxLayout()
        b_here = QPushButton("Use robot pose")
        b_here.setToolTip("Fill x/y/yaw from where the robot is standing now")
        b_here.clicked.connect(self._use_robot_pose)
        b_add = QPushButton("Add / Update")
        b_add.clicked.connect(self._add_or_update)
        b_del = QPushButton("Delete selected")
        b_del.clicked.connect(self._delete_selected)
        for b in (b_here, b_add, b_del):
            row1.addWidget(b)
        layout.addLayout(row1)

        # Region capture. Walking the robot to each corner and pressing a
        # button is the only practical way to get a room outline in map
        # coordinates -- reading corners off the RViz grid by eye is both
        # tedious and wrong, since what matters is where the *robot* thinks
        # the corner is, in the same frame everything else uses.
        row_region = QHBoxLayout()
        b_corner = QPushButton("Add corner here")
        b_corner.setToolTip("Append the robot's current position to the selected "
                            "room's outline. Walk to each corner in order and "
                            "press once per corner (3 or more).")
        b_corner.clicked.connect(self._add_corner)
        b_clear = QPushButton("Clear outline")
        b_clear.setToolTip("Drop the selected room's outline. The room then has "
                           "NO region: it can still be walked to, but nothing "
                           "is attributed to it.")
        b_clear.clicked.connect(self._clear_outline)
        # Which RViz drawing mode the Publish Point clicks belong to. Both
        # share one click stream, so only one may be active.
        self._poly_mode = False
        self.b_draw = QPushButton("Draw rectangle in RViz")
        self.b_draw.setToolTip(
            "Draw the room on the map with RViz's Publish Point tool: click "
            "two points along one wall, then one point across the room. "
            "Handles rooms at any angle. Navigation clicks are ignored while "
            "drawing.")
        self.b_draw.clicked.connect(self._toggle_draw)
        # A rectangle cannot describe a share of an open-plan floor: the zones
        # here are irregular pieces around a desk in the middle, and forcing
        # them into boxes makes the boxes overlap, so "which zone is this
        # point in" stops having one answer.
        self.b_poly = QPushButton("Draw polygon in RViz")
        self.b_poly.setToolTip(
            "Click each corner in order with RViz's Publish Point tool, then "
            "press Finish. Three corners minimum, any shape. Navigation "
            "clicks are ignored while drawing.")
        self.b_poly.clicked.connect(self._toggle_poly)
        row_region.addWidget(QLabel("region:"))
        for b in (self.b_draw, self.b_poly, b_corner, b_clear):
            row_region.addWidget(b)
        layout.addLayout(row_region)

        row2 = QHBoxLayout()
        b_save = QPushButton("Save to rooms.yaml")
        b_save.clicked.connect(self._save_and_publish)
        b_go = QPushButton("Go to selected")
        b_go.setStyleSheet("font-weight: bold;")
        b_go.clicked.connect(self._go_selected)
        b_halt = QPushButton("Stop here")
        b_halt.setToolTip("Cancel the current goal and stand still. Robot stays "
                          "up and ready -- unlike e-stop, no re-standing needed.")
        b_halt.setStyleSheet("color: black; background-color: #ffb300; font-weight: bold;")
        b_halt.clicked.connect(self._halt)
        b_stop = QPushButton("E-STOP (damp)")
        b_stop.setToolTip("Damps the robot: it goes limp and must be stood back "
                          "up with the remote, and the bridge restarted.")
        b_stop.setStyleSheet("color: white; background-color: #b00020; font-weight: bold;")
        b_stop.clicked.connect(self._estop)
        for b in (b_save, b_go, b_halt, b_stop):
            row2.addWidget(b)
        layout.addLayout(row2)

        self.pose_label = QLabel("robot pose: (waiting for TF)")
        layout.addWidget(self.pose_label)
        self.status_label = QLabel("nav status: (none)")
        layout.addWidget(self.status_label)

    def _refresh_table(self):
        self.table.blockSignals(True)
        self.table.setRowCount(0)
        self._row_names = {}
        for name, r in sorted(self.rooms.items()):
            row = self.table.rowCount()
            self._row_names[row] = name
            self.table.insertRow(row)
            self.table.setItem(row, 0, QTableWidgetItem(name))
            self.table.setItem(row, 1, QTableWidgetItem(f"{float(r['x']):.3f}"))
            self.table.setItem(row, 2, QTableWidgetItem(f"{float(r['y']):.3f}"))
            self.table.setItem(row, 3, QTableWidgetItem(f"{float(r.get('yaw', 0.0)):.3f}"))
            # Read-only: the outline is captured with "Add corner here", not
            # typed. Leaving it editable would invite someone to type over a
            # polygon and silently get a circle.
            region = QTableWidgetItem(room_geometry.describe(r))
            region.setFlags(region.flags() & ~Qt.ItemFlag.ItemIsEditable)
            self.table.setItem(row, 4, region)
        self.table.blockSignals(False)

    # ---------- actions ----------

    def _use_robot_pose(self):
        pose = self.backend.robot_pose()
        if pose is None:
            QMessageBox.warning(self, "No pose",
                                "No map->base_link or odom->base_link transform yet.\n"
                                "Is the navigation stack running?")
            return
        x, y, yaw, frame = pose
        self.x_in.setText(f"{x:.3f}")
        self.y_in.setText(f"{y:.3f}")
        self.yaw_in.setText(f"{yaw:.3f}")
        if frame != "map":
            self._say(
                f"WARNING: captured in '{frame}', not 'map'. rooms.yaml is a "
                "map-frame file, so this coordinate will be wrong once SLAM "
                "corrects. Start SLAM (or frozen localization) first.", hold=20.0)

    def _add_or_update(self):
        name = self.name_in.text().strip()
        if not name:
            QMessageBox.warning(self, "Name required", "Enter a room name.")
            return
        try:
            x = float(self.x_in.text())
            y = float(self.y_in.text())
            yaw = float(self.yaw_in.text() or 0.0)
        except ValueError:
            QMessageBox.warning(self, "Bad number", "x, y and yaw must be numbers.")
            return
        self.rooms[name] = self._updated_room(name, x, y, yaw)
        self._refresh_table()
        self.backend.publish_markers(self.rooms)
        self._say(f"'{name}' set (not saved yet)")

    def _updated_room(self, name, x, y, yaw, previous=None):
        """New pose for a room, keeping every other field it already had.

        Rebuilding the dict from x/y/yaw alone would drop `polygon` -- and
        the outline is what /g1_nav/current_room uses to decide which room the
        robot is in. Rooms are recorded through this GUI ("Use robot pose" ->
        "Add / Update"), so that is exactly when a drawn outline would be
        thrown away, silently falling back to the 1.5 m default.
        """
        room = dict(self.rooms.get(name) or self.rooms.get(previous) or {})
        room.update({"x": x, "y": y, "yaw": yaw})
        return room

    def _selected_name(self):
        row = self.table.currentRow()
        if row < 0:
            return None
        item = self.table.item(row, 0)
        return item.text() if item else None

    def _delete_selected(self):
        name = self._selected_name()
        if name and name in self.rooms:
            del self.rooms[name]
            self._refresh_table()
            self.backend.publish_markers(self.rooms)
            self._say(f"'{name}' deleted (not saved yet)")

    def _on_cell_edited(self, item):
        """Let the table itself be edited, then sync back into self.rooms."""
        row = item.row()
        try:
            name = self.table.item(row, 0).text().strip()
            x = float(self.table.item(row, 1).text())
            y = float(self.table.item(row, 2).text())
            yaw = float(self.table.item(row, 3).text())
        except (AttributeError, ValueError):
            return  # mid-edit or malformed; ignore until it's valid
        if not name:
            return
        # Renaming a row must not leave the old key behind as a duplicate
        # room. self._row_names tracks what each row was called last time we
        # rendered it, so a changed name 0 cell is a rename, not an add.
        old = self._row_names.get(row)
        if old and old != name and old in self.rooms:
            del self.rooms[old]
        self._row_names[row] = name
        self.rooms[name] = self._updated_room(name, x, y, yaw, previous=old)
        self.backend.publish_markers(self.rooms)
        self._say(f"'{name}' edited (not saved yet)")

    def _toggle_draw(self):
        if self.backend.capturing() and self._poly_mode:
            self._say("finish or cancel the polygon first")
            return
        if self.backend.capturing():
            self.backend.stop_capture()
            self.b_draw.setText("Draw rectangle in RViz")
            self._poly_mode = False
            self.b_poly.setText("Draw polygon in RViz")
            self._say("drawing cancelled")
            return
        if not self._selected_name() and not self.name_in.text().strip():
            QMessageBox.information(
                self, "Name the room",
                "Select a room in the table, or type a name in the name box, "
                "before drawing its outline.")
            return
        self.backend.start_capture()
        self.b_draw.setText("Cancel drawing")
        self._say(
            "RViz: 'Publish Point' -- click 1/3 (first point along a wall)")

    def _toggle_poly(self):
        """Free-form outline: one RViz click per corner, in order."""
        if self.backend.capturing():
            if self._poly_mode:
                # Second press means "done", not "cancel" -- finish with what
                # has been clicked so far if that is already a polygon.
                self._finish_poly()
            else:
                self._say("finish or cancel the rectangle first")
            return
        if not self._selected_name() and not self.name_in.text().strip():
            QMessageBox.information(
                self, "Name the room",
                "Select a room in the table, or type a name in the name box, "
                "before drawing its outline.")
            return
        self._poly_mode = True
        self.backend.start_capture(max_clicks=64)
        self.b_poly.setText("Finish polygon")
        self._say("RViz: 'Publish Point' -- click each corner in order, then "
                  "press Finish polygon (3 corners minimum)")

    def _finish_poly(self):
        pts = self.backend.clicks()
        if len(pts) < room_geometry.MIN_POLYGON_POINTS:
            self._say(f"only {len(pts)} corner(s) -- a region needs at least "
                      f"{room_geometry.MIN_POLYGON_POINTS}. Keep clicking, or "
                      f"press Clear outline to give up.", hold=10.0)
            return
        name = self._selected_name() or self.name_in.text().strip()
        room = self.rooms.setdefault(name, {"yaw": 0.0})
        poly = [[round(px, 3), round(py, 3)] for px, py in pts]
        cx, cy = room_geometry.centroid(poly)
        # Same rule as the rectangle path: the goal point follows the outline,
        # otherwise redrawing a room leaves "go here" pointing at the old spot.
        room["x"], room["y"] = round(cx, 3), round(cy, 3)
        room.setdefault("yaw", 0.0)
        room["polygon"] = poly
        self._poly_mode = False
        self.backend.stop_capture()
        self.b_poly.setText("Draw polygon in RViz")
        self._refresh_table()
        self.backend.publish_markers(self.rooms)
        self._say(f"'{name}': {len(poly)}-corner region drawn (not saved yet "
                  "-- press Save to rooms.yaml)")

    def _drawing_tick_if_active(self):
        if not self.backend.capturing():
            return
        if self._poly_mode:
            pts = self.backend.clicks()
            err = self.backend.click_error()
            if err:
                self._say(f"{err} -- is SLAM running?", hold=10.0)
            # Show the outline as it is being built, closed once it is a shape.
            self.backend.publish_preview(
                pts, pts if len(pts) >= room_geometry.MIN_POLYGON_POINTS else None)
            need = room_geometry.MIN_POLYGON_POINTS - len(pts)
            if need > 0:
                self._say(f"RViz: 'Publish Point' -- {len(pts)} corner(s), "
                          f"{need} more before this is a region")
            else:
                self._say(f"RViz: 'Publish Point' -- {len(pts)} corners; press "
                          "Finish polygon when the outline is closed")
            return
        self._drawing_tick()

    def _drawing_tick(self):
        """Poll the clicks arriving from RViz and finish when there are three."""
        err = self.backend.click_error()
        if err:
            self._say(f"{err} -- is SLAM running?", hold=10.0)
        pts = self.backend.clicks()
        rect = (room_geometry.rect_from_three_points(*pts)
                if len(pts) == 3 else None)
        self.backend.publish_preview(pts, rect)

        if len(pts) < 3:
            hint = {0: "click 1/3 (first point along a wall)",
                    1: "click 2/3 (second point along the SAME wall)",
                    2: "click 3/3 (anywhere across the room -- sets the depth)"}
            self._say(f"RViz: 'Publish Point' -- {hint[len(pts)]}")
            return

        if rect is None:
            # Collinear or coincident clicks describe no area. Drop the last
            # one rather than the whole attempt, so the operator re-clicks
            # once instead of starting over.
            self.backend.undo_click()
            self._say(
                "those clicks make no area (in line, or on top of each other) "
                "-- click 3/3 again")
            return

        name = self._selected_name() or self.name_in.text().strip()
        room = self.rooms.setdefault(name, {"yaw": 0.0})
        # The goal point goes to where the diagonals cross -- the centre of
        # the drawn rectangle -- every time, including when redrawing a room
        # that already existed. Setting it only for new rooms left a redrawn
        # room with its outline in the new place and its goal still at the
        # old coordinates, so "go to this room" walked somewhere else
        # entirely and the x/y fields never updated.
        cx, cy = room_geometry.centroid(rect)
        room["x"], room["y"] = round(cx, 3), round(cy, 3)
        room.setdefault("yaw", 0.0)
        room["polygon"] = rect
        self.backend.stop_capture()
        self.b_draw.setText("Draw rectangle in RViz")
        self._refresh_table()
        self.backend.publish_markers(self.rooms)
        w = math.dist(rect[0], rect[1])
        h = math.dist(rect[1], rect[2])
        warning = room_geometry.rectangle_warning(rect)
        if warning:
            self.backend.get_logger().warning(warning)
            self._say(f"'{name}': {w:.2f} x {h:.2f} m drawn, BUT {warning}",
                      hold=25.0)
        else:
            self._say(
                f"'{name}': {w:.2f} x {h:.2f} m rectangle drawn (not saved yet)")


    def _add_corner(self):
        name = self._selected_name()
        if not name:
            QMessageBox.information(self, "Pick a room",
                                    "Select a room in the table first.")
            return
        pose = self.backend.robot_pose()
        if pose is None:
            QMessageBox.warning(self, "No pose", "No TF for the robot yet.")
            return
        x, y, _, frame = pose
        if frame != "map":
            QMessageBox.warning(
                self, "Not in the map frame",
                f"Robot pose is only available in '{frame}'. Corners recorded "
                "against odom move with every restart and are useless. Start "
                "SLAM (or frozen-map localization) first.")
            return
        room = self.rooms.setdefault(name, {"x": x, "y": y, "yaw": 0.0})
        poly = list(room.get("polygon") or [])
        poly.append([round(float(x), 3), round(float(y), 3)])
        room["polygon"] = poly
        self._refresh_table()
        self.backend.publish_markers(self.rooms)
        n = len(poly)
        need = "" if n >= 3 else f" -- {3 - n} more needed for an area"
        self._say(
            f"'{name}': corner {n} at ({x:.2f}, {y:.2f}){need} (not saved yet)")

    def _clear_outline(self):
        name = self._selected_name()
        if not name or name not in self.rooms:
            return
        self.rooms[name].pop("polygon", None)
        self._refresh_table()
        self.backend.publish_markers(self.rooms)
        self._say(f"'{name}': outline cleared (not saved yet)")

    def _save_and_publish(self):
        self._save()
        self.backend.publish_markers(self.rooms)

    def _go_selected(self):
        name = self._selected_name()
        if not name:
            QMessageBox.information(self, "Select a room", "Pick a row first.")
            return
        r = self.rooms.get(name)
        if not r:
            return
        # Save first, then send. room_goal_server reads coordinates from
        # rooms.yaml, so sending before saving would drive to the previous
        # coordinates for a room that was just edited here.
        self._save()
        # Send the pose directly rather than also publishing the room name:
        # publishing both made room_goal_server (file coordinates) and this
        # GUI (in-memory coordinates) race to set the goal, and whichever
        # arrived last won. One publisher, one goal.
        self.backend.send_goal(r["x"], r["y"], r.get("yaw", 0.0))
        self._say(
            f"go -> {name} ({float(r['x']):.2f}, {float(r['y']):.2f})")

    def _halt(self):
        self.backend.send_cancel()
        self._say("stop requested -- goal cancelled, robot standing")

    def _estop(self):
        os.system("/home/junhyun/g1_isaac_nav_ws/bridge/desktop/estop.sh >/dev/null 2>&1 &")
        self._say("E-STOP sent (bridge must be restarted to resume)")

    def _say(self, text, hold=6.0):
        """Show a message and protect it from the nav-status tick.

        The only other place allowed to write the label is _tick, and only
        once the hold has expired.
        """
        self.status_label.setText(text)
        self._sticky_until = time.monotonic() + hold

    def _tick(self):
        pose = self.backend.robot_pose()
        if pose:
            x, y, yaw, frame = pose
            self.pose_label.setText(
                f"robot pose [{frame}]: x={x:.2f}  y={y:.2f}  yaw={math.degrees(yaw):.0f} deg")
        # While drawing, the status line is the click prompt. Overwriting it
        # with the nav status once a second would erase "click 2/3" before it
        # could be read.
        if not self.backend.capturing() and time.monotonic() >= self._sticky_until:
            self.status_label.setText(f"nav status: {self.backend.status}")
        self.backend.publish_markers(self.rooms)


def main():
    rclpy.init()
    backend = RoomBackend()
    spin = threading.Thread(target=rclpy.spin, args=(backend,), daemon=True)
    spin.start()

    app = QApplication(sys.argv)
    gui = RoomManagerGui(backend)
    gui.show()
    try:
        app.exec()
    finally:
        backend.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
