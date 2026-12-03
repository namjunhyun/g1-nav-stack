#!/usr/bin/env python3
"""Publish base_link -> camera_color_optical_frame from camera_mount.yaml.

Detections are stamped `camera_color_optical_frame` but nothing published a
transform for it, so object_map_projector had no way to place an object on the
map. This fills that gap, and only that gap.

The rotation is built in two parts, deliberately kept apart:

  body tilt      roll/pitch/yaw of the camera housing on the head, in the
                 robot's own convention (x forward, y left, z up)
  optical twist  the fixed change of axes from a body frame to an optical one
                 (z out of the lens, x right, y down)

Folding them into one quaternion in the config is how people end up with
objects behind the robot and no idea which of the two was wrong.

It refuses nothing and asserts nothing about accuracy: whether the numbers are
real is `measured:` in the config, which this node logs loudly at startup and
republishes on /g1_perception/camera_mount_measured so downstream nodes can
mark their output provisional.
"""
import math
import os

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster

SOURCE_CFG = ("/home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav/"
              "config/camera_mount.yaml")


def _default_cfg():
    if os.path.exists(SOURCE_CFG):
        return SOURCE_CFG
    return os.path.join(get_package_share_directory("g1_isaac_nav"),
                        "config", "camera_mount.yaml")


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def rpy_to_quat(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


# body (x fwd, y left, z up) -> optical (x right, y down, z fwd).
# Rz(-90) then Rx(-90), in that order -- the reverse composition puts forward
# on the optical y axis, which sends every object sideways. Not derived by
# reasoning about quaternion conventions but chosen by testing all six
# orderings against the three basis vectors; assert_optical_convention() below
# is that test, kept so a future edit cannot quietly flip it.
BODY_TO_OPTICAL = quat_mul(rpy_to_quat(0.0, 0.0, -math.pi / 2),
                           rpy_to_quat(-math.pi / 2, 0.0, 0.0))


def rotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    t = (2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx))
    return (vx + w * t[0] + (y * t[2] - z * t[1]),
            vy + w * t[1] + (z * t[0] - x * t[2]),
            vz + w * t[2] + (x * t[1] - y * t[0]))


def assert_optical_convention():
    """Forward is +z, left is -x, up is -y, in the optical frame."""
    inv = (-BODY_TO_OPTICAL[0], -BODY_TO_OPTICAL[1],
           -BODY_TO_OPTICAL[2], BODY_TO_OPTICAL[3])
    for body, optical in (((1, 0, 0), (0, 0, 1)),
                          ((0, 1, 0), (-1, 0, 0)),
                          ((0, 0, 1), (0, -1, 0))):
        got = rotate(inv, body)
        if any(abs(a - b) > 1e-9 for a, b in zip(got, optical)):
            raise AssertionError(
                f"body {body} maps to optical {tuple(round(c, 3) for c in got)}, "
                f"expected {optical} -- BODY_TO_OPTICAL is wrong")


assert_optical_convention()


class CameraTf(Node):
    def __init__(self):
        super().__init__("camera_tf")
        self.declare_parameter("config", _default_cfg())
        self.declare_parameter("parent_frame", "base_link")
        self.declare_parameter("child_frame", "camera_color_optical_frame")
        cfg_path = self.get_parameter("config").value
        parent = self.get_parameter("parent_frame").value
        child = self.get_parameter("child_frame").value

        cfg = (yaml.safe_load(open(cfg_path)) or {}).get("camera_mount") or {}
        measured = bool(cfg.get("measured", False))
        x, y, z = (float(cfg.get(k, 0.0)) for k in ("x", "y", "z"))
        r, p, yw = (float(cfg.get(k, 0.0)) for k in ("roll", "pitch", "yaw"))

        q = quat_mul(rpy_to_quat(r, p, yw), BODY_TO_OPTICAL)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = z
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = q
        StaticTransformBroadcaster(self).sendTransform(t)

        latched = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_publisher(Bool, "/g1_perception/camera_mount_measured",
                              latched).publish(Bool(data=measured))

        where = (f"({x:+.3f}, {y:+.3f}, {z:+.3f}) m, "
                 f"rpy ({math.degrees(r):+.1f}, {math.degrees(p):+.1f}, "
                 f"{math.degrees(yw):+.1f}) deg")
        if measured:
            self.get_logger().info(f"{parent} -> {child}: {where} [measured]")
        else:
            self.get_logger().warning(
                f"{parent} -> {child}: {where} -- NOT MEASURED. Object map "
                f"positions are guesses at the mount, not at the objects. Run "
                f"scripts/calibrate_camera_mount.py --solve, then set "
                f"measured: true in {cfg_path}.")


def main(args=None):
    rclpy.init(args=args)
    n = CameraTf()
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
