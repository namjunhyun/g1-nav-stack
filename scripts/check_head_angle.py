#!/usr/bin/env python3
"""Score one head position for both sensors at once.

The lidar and the camera ride on the same head, and they want opposite things.
Level, the camera stares at the floor; tilted up far enough to see a table, the
lidar stops sweeping the horizontal slab that /scan is cut from and the map
starts to twist. Measured at a 40 degree tilt: 54% of scan beams valid against
about 90% by design, and 14 of 36 azimuth sectors returning nothing at all.

So the head angle is a single knob traded between two sensors, and picking it
by eye means discovering the cost after a map is already built. This prints
both numbers for wherever the head is now, in about half a minute, so a few
positions can be compared and the best one chosen deliberately.

    scripts/check_head_angle.py                 # scan only
    scripts/check_head_angle.py --object cup    # scan + detection

Read it as: scan coverage decides whether the map will be usable at all,
detection decides whether the demo object can be seen. Both have to pass.
"""
import argparse
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray

# Azimuth is split into 36 ten-degree sectors; a sector with no return is a
# direction the scan matcher gets nothing from.
SECTORS = 36
# Below this the map twisted visibly on hardware. Not a theoretical bound --
# it is where we actually saw it fail.
COVERAGE_FLOOR = 85.0
VALID_FLOOR = 85.0
DETECT_FLOOR = 80.0


class Probe(Node):
    def __init__(self, obj):
        super().__init__("head_angle_probe")
        self.scans, self.frames, self.hits = [], 0, 0
        self.best = 0.0
        self.create_subscription(LaserScan, "/scan", self.scans.append, 1)
        if obj:
            self.create_subscription(Detection2DArray,
                                     "/g1_perception/verify_object_result",
                                     self.on_det, 10)
            self.req = self.create_publisher(
                String, "/g1_perception/verify_object_request", 10)
        self.obj = obj

    def on_det(self, msg):
        self.frames += 1
        for d in msg.detections:
            for h in d.results:
                if h.hypothesis.class_id == self.obj:
                    self.hits += 1
                    self.best = max(self.best, h.hypothesis.score)
                    return


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--object", help="also score detection of this class")
    ap.add_argument("--seconds", type=float, default=25.0)
    args = ap.parse_args()

    rclpy.init()
    p = Probe(args.object)
    if args.object:
        for _ in range(20):
            rclpy.spin_once(p, timeout_sec=0.05)
        p.req.publish(String(data=args.object))

    end = time.time() + args.seconds
    while time.time() < end:
        rclpy.spin_once(p, timeout_sec=0.1)

    if not p.scans:
        print("  no /scan -- is the stack running?")
        return 1

    s = p.scans[-1]
    r = np.array(s.ranges)
    valid = np.isfinite(r) & (r > s.range_min) & (r < s.range_max)
    ang = s.angle_min + np.arange(len(r)) * s.angle_increment
    sect = ((np.degrees(ang) + 180) // (360 / SECTORS)).astype(int)
    filled = {i for i in sect[valid]}
    coverage = 100.0 * len(filled) / SECTORS
    pct_valid = 100.0 * valid.mean()

    print(f"\n  lidar   valid beams {pct_valid:5.1f}%   azimuth coverage {coverage:5.0f}%"
          f"   median range {np.median(r[valid]):.2f} m")
    gaps = sorted(int(i * (360 / SECTORS) - 180) for i in range(SECTORS) if i not in filled)
    if gaps:
        print(f"          blind directions (deg): {gaps}")
    lidar_ok = coverage >= COVERAGE_FLOOR and pct_valid >= VALID_FLOOR
    print(f"          {'OK' if lidar_ok else 'TOO SPARSE -- the map will twist'}")

    cam_ok = None
    if args.object:
        rate = 100.0 * p.hits / p.frames if p.frames else 0.0
        cam_ok = rate >= DETECT_FLOOR and p.frames >= 20
        print(f"\n  camera  '{args.object}' {p.hits}/{p.frames} frames"
              f" = {rate:4.0f}%   best {p.best:.2f}")
        if p.frames == 0:
            print("          NO FRAMES -- detector or stream down, this is not a"
                  " measurement of the head angle")
            cam_ok = None
        else:
            print(f"          {'OK' if cam_ok else 'TOO LOW'}")

    print()
    if lidar_ok and cam_ok is not False:
        print("  -> this head position works for both")
    elif not lidar_ok and cam_ok:
        print("  -> camera fine, lidar not. Tilt the head back up a little.")
    elif lidar_ok and cam_ok is False:
        print("  -> lidar fine, camera not. Tilt the head down a little.")
    else:
        print("  -> neither passes here")
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
