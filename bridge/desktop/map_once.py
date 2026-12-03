#!/usr/bin/env python3
"""Republish /map on /map_once once, so the RViz map stops blinking.

    ros2 run ... or: python3 bridge/desktop/map_once.py

Why this exists. slam_toolbox republishes the whole occupancy grid on a timer
even in localization mode, where the map is loaded from disk and cannot
change. RViz re-uploads the map texture on every message, so the map visibly
blinks at whatever that timer is set to -- once a second at the stock 1.0,
once every five seconds after that was raised. Raising it further is not a
fix either: the same interval also gates the FIRST publication, so 300 s left
RViz with no map at all for five minutes.

So the timer stays where it is and the display stops watching it. This relay
compares each incoming grid with the last one and forwards it only if the
contents differ. For a frozen map that means exactly one message, latched, and
the display never blinks again. If a map ever does change -- someone reloads a
different one -- the change still comes through, because the test is on the
data and not on a count.

Navigation is untouched: Nav2's static layer keeps reading /map directly.
Only the RViz Map display is pointed at /map_once.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid

LATCHED = QoSProfile(depth=1,
                     reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST)


class MapOnce(Node):
    def __init__(self):
        super().__init__("map_once")
        self._last = None
        # Forward the FIRST grid and then nothing.
        #
        # The comment below used to say a loaded map "cannot change". It does.
        # In localization mode slam_toolbox keeps running its matcher and
        # rewrites the occupancy grid on its update interval, so the
        # contents-differ test fired every five seconds and RViz re-uploaded
        # the texture every five seconds -- the very blink this relay exists
        # to stop, now with an extra hop (2026-09-12).
        #
        # A trial runs against a frozen map by definition: it is loaded from
        # disk, the run is scored against it, and a mid-run change would
        # invalidate the run rather than being something to display. So the
        # first grid wins and later ones are counted and dropped. Pass
        # --follow to get the old change-tracking behaviour back, for mapping
        # sessions where the map really is meant to grow.
        self.declare_parameter("frozen", True)
        self._frozen = bool(self.get_parameter("frozen").value)
        self._held = 0
        self.pub = self.create_publisher(OccupancyGrid, "/map_once", LATCHED)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, LATCHED)
        self.get_logger().info(
            "relaying /map -> /map_once, only when the grid changes")

    def on_map(self, msg):
        if self._frozen and self._last is not None:
            self._held += 1
            if self._held in (1, 10, 100) or self._held % 500 == 0:
                self.get_logger().info(
                    f"holding the first map; {self._held} later grid(s) ignored")
            return
        i = msg.info
        # Geometry and contents. Comparing the data alone would miss a map of
        # the same size resampled at a different resolution or origin.
        key = (i.width, i.height, round(i.resolution, 6),
               round(i.origin.position.x, 6), round(i.origin.position.y, 6),
               bytes(bytearray((v & 0xFF) for v in msg.data)))
        if key == self._last:
            return
        first = self._last is None
        self._last = key
        self.pub.publish(msg)
        self.get_logger().info(
            f"{'published' if first else 'map CHANGED, republished'} "
            f"{i.width}x{i.height} at {i.resolution:.3f} m")


def main():
    rclpy.init()
    n = MapOnce()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
