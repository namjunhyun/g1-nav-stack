#!/usr/bin/env python3
"""Republish /map with declared walls painted in, for the costmap's static layer.

Why this exists.  The lab is one open floor with named zones, not rooms joined by
doorways, and scenario 4 needs a region to become unreachable when one doorway is
blocked.  Blocking it physically is not enough: the obstacle layer only marks what
the lidar can see right now and raytraces the rest clear, so a barrier the robot
is not looking at counts as open.  With two barriers the robot can never see both
at once, so the planner always believes it can go round, and the robot oscillates
instead of reporting the route lost.

The frozen map itself cannot be edited: slam_toolbox localization reads a
serialized posegraph, not the .pgm, and re-recording the map would move every
coordinate in rooms.yaml and break the comparison with scenarios 1 to 3.

So the walls are declared here instead.  This is layout, not an event: it says
which parts of the open floor are not doorways in this experiment.  It must be
stated in the run record alongside the results.

    map_mask.py --rect x0 y0 x1 y1 [--rect ...] [--in /map] [--out /map_masked]
"""
import argparse
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import OccupancyGrid

OCCUPIED = 100          # OccupancyGrid is 0..100, not 0..254


class MapMask(Node):
    def __init__(self, rects, topic_in, topic_out):
        super().__init__("map_mask")
        self.rects = rects
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(OccupancyGrid, topic_out, latched)
        self.create_subscription(OccupancyGrid, topic_in, self.on_map, latched)
        self.get_logger().info(
            f"masking {len(rects)} rect(s) from {topic_in} onto {topic_out}")

    def on_map(self, msg):
        w, h = msg.info.width, msg.info.height
        res = msg.info.resolution
        ox, oy = msg.info.origin.position.x, msg.info.origin.position.y
        grid = np.array(msg.data, dtype=np.int8).reshape(h, w)
        painted = 0
        for x0, y0, x1, y1 in self.rects:
            c0 = max(0, int(round((min(x0, x1) - ox) / res)))
            c1 = min(w - 1, int(round((max(x0, x1) - ox) / res)))
            r0 = max(0, int(round((min(y0, y1) - oy) / res)))
            r1 = min(h - 1, int(round((max(y0, y1) - oy) / res)))
            if c0 > c1 or r0 > r1:
                self.get_logger().warn(f"rect {x0,y0,x1,y1} falls outside the map")
                continue
            painted += (r1 - r0 + 1) * (c1 - c0 + 1)
            grid[r0:r1 + 1, c0:c1 + 1] = OCCUPIED
        out = OccupancyGrid()
        out.header = msg.header
        out.info = msg.info
        out.data = grid.reshape(-1).tolist()
        self.pub.publish(out)
        self.get_logger().info(f"republished with {painted} cells painted occupied")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rect", nargs=4, type=float, action="append", metavar=("X0", "Y0", "X1", "Y1"),
                    required=True, help="a rectangle in map metres to mark occupied")
    ap.add_argument("--in", dest="topic_in", default="/map")
    ap.add_argument("--out", dest="topic_out", default="/map_masked")
    a = ap.parse_args()
    rclpy.init()
    node = MapMask([tuple(r) for r in a.rect], a.topic_in, a.topic_out)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
