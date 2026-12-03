#!/usr/bin/env python3
"""Turn a single RViz "Publish Point" click (/clicked_point) into a Nav2
/goal_pose, facing from the robot's current position toward the clicked
point -- so a single click is enough, no click-and-drag needed."""
import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener


class ClickToGoal(Node):
    def __init__(self):
        super().__init__("click_to_goal")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.create_subscription(PointStamped, "/clicked_point", self.on_click, 10)
        # The Room Manager borrows the same "Publish Point" tool to let an
        # operator draw a room outline on the map. Without this gate, every
        # corner clicked while drawing would also be dispatched as a
        # navigation goal and the robot would walk off mid-setup.
        self._suppressed = False
        self.create_subscription(Bool, "/g1_nav/region_capture",
                                 self._on_capture, 10)
        self.get_logger().info("click_to_goal ready: single-click 'Publish Point' in RViz now sets a Nav2 goal.")

    def _on_capture(self, msg: Bool):
        if msg.data != self._suppressed:
            self.get_logger().info(
                "region capture started -- ignoring clicks" if msg.data
                else "region capture finished -- clicks are goals again")
        self._suppressed = msg.data

    def on_click(self, msg: PointStamped):
        if self._suppressed:
            self.get_logger().info("click consumed by region capture, not a goal")
            return
        click_frame = msg.header.frame_id or "map"
        try:
            # Look up the robot's pose in the SAME frame the click was
            # stamped in (RViz's current Fixed Frame) -- mixing frames
            # (e.g. computing yaw from a map-frame robot pose against an
            # odom-frame click point) silently produces a wrong heading
            # whenever map and odom have drifted apart.
            t = self.tf_buffer.lookup_transform(click_frame, "base_link", rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f"no {click_frame}->base_link transform yet: {e}")
            return

        rx = t.transform.translation.x
        ry = t.transform.translation.y
        gx = msg.point.x
        gy = msg.point.y
        yaw = math.atan2(gy - ry, gx - rx)

        goal = PoseStamped()
        goal.header.frame_id = msg.header.frame_id or "map"
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = gx
        goal.pose.position.y = gy
        goal.pose.position.z = 0.0
        goal.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.orientation.w = math.cos(yaw / 2.0)

        self.get_logger().info(f"click ({gx:.2f},{gy:.2f}) -> publishing /goal_pose, yaw={math.degrees(yaw):.0f} deg")
        self.pub.publish(goal)


def main():
    rclpy.init()
    node = ClickToGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
