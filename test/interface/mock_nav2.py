#!/usr/bin/env python3
"""Stand-in Nav2 action servers, so the interface logic can be tested without
a robot, a map, or Nav2 itself.

Behaviour is driven by a JSON control topic so one process can be steered
through every case a test needs.
"""
import json
import sys
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster


class MockNav2(Node):
    def __init__(self):
        super().__init__("mock_nav2")
        cb = ReentrantCallbackGroup()
        # plan_mode: "ok" | "no_path" | "empty" | "occupied" | "hang"
        self.plan_mode = "ok"
        self.plan_len = 5
        # nav_mode: "succeed" | "abort" | "hang" | "succeed_without_moving"
        #
        # "succeed_without_moving" is the shape of a real failure, not an
        # invented one. Nav2's ControllerServer::isGoalReached() transforms the
        # goal into the local costmap frame and ignores whether the transform
        # worked; when the TF is stale the goal is left at (0, 0), the robot is
        # already within xy_goal_tolerance of it, and the action returns
        # SUCCEEDED without a step taken (2026-09-09, Jetson clock 1.425 s
        # behind). nav_feedback_server now checks the robot's pose before it
        # reports REACHED, and this mode is what exercises that check.
        self.nav_mode = "succeed"
        self.nav_error_code = 0
        self.nav_delay = 0.2

        # The mock can own map->base_link so a goal that succeeds actually puts
        # the robot where it claims -- otherwise the arrival check in
        # nav_feedback_server sees a robot pinned at the origin and correctly
        # calls every arrival false.
        #
        # publish_tf False does not mean silent: it means FROZEN. The frame
        # keeps being published with a stamp that never advances, which is
        # exactly what the harness's static_transform_publisher used to do and
        # what the API suite asserts reads as stale rather than ok. Dropping
        # the frame entirely would test something else -- a missing transform,
        # not an unrefreshed one. The navigation suite flips this on so a
        # succeeded goal actually moves the robot and its arrival is real.
        self.publish_tf = False
        # Frozen means "never updated since startup", which is what the static
        # publisher this replaced actually did. Freezing to the moment the flag
        # flips would leave a stamp only a second old -- still inside every
        # staleness threshold, so the suite that asserts "stale" would read ok.
        self._frozen_stamp = None
        self.robot = (0.0, 0.0)
        self._tf = TransformBroadcaster(self)
        self.create_timer(0.05, self._send_tf)

        self.create_subscription(String, "/mock/control", self.on_control, 10,
                                 callback_group=cb)
        self._plan_srv = ActionServer(
            self, ComputePathToPose, "compute_path_to_pose",
            execute_callback=self.exec_plan, callback_group=cb)
        self._nav_srv = ActionServer(
            self, NavigateToPose, "navigate_to_pose",
            execute_callback=self.exec_nav,
            goal_callback=lambda g: GoalResponse.ACCEPT,
            cancel_callback=lambda g: CancelResponse.ACCEPT,
            callback_group=cb)
        self.get_logger().info("mock nav2 up")

    def _send_tf(self):
        now = self.get_clock().now()
        if self.publish_tf:
            stamp = now.to_msg()
        else:
            if self._frozen_stamp is None:
                self._frozen_stamp = now.to_msg()
            stamp = self._frozen_stamp
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = "map"
        t.child_frame_id = "base_link"
        t.transform.translation.x, t.transform.translation.y = self.robot
        t.transform.rotation.w = 1.0
        self._tf.sendTransform(t)

    def on_control(self, msg):
        cfg = json.loads(msg.data)
        for k, v in cfg.items():
            setattr(self, k, v)
        self.get_logger().info(f"control -> {cfg}")

    def exec_plan(self, goal_handle):
        result = ComputePathToPose.Result()
        mode = self.plan_mode
        if mode == "hang":
            time.sleep(30)
        if mode == "no_path":
            result.error_code = ComputePathToPose.Result.NO_VALID_PATH
            result.error_msg = "mock: no valid path"
            goal_handle.abort()
            return result
        if mode == "occupied":
            result.error_code = ComputePathToPose.Result.GOAL_OCCUPIED
            result.error_msg = "mock: goal occupied"
            goal_handle.abort()
            return result
        if mode == "empty":
            result.path.poses = []
            goal_handle.succeed()
            return result
        # "ok": a straight 1 m-per-step path from origin to the goal
        gx = goal_handle.request.goal.pose.position.x
        gy = goal_handle.request.goal.pose.position.y
        n = max(2, int(self.plan_len))
        for i in range(n):
            p = PoseStamped()
            p.header.frame_id = "map"
            p.pose.position.x = gx * i / (n - 1)
            p.pose.position.y = gy * i / (n - 1)
            result.path.poses.append(p)
        result.error_code = 0
        goal_handle.succeed()
        return result

    def exec_nav(self, goal_handle):
        result = NavigateToPose.Result()
        deadline = time.time() + self.nav_delay
        while time.time() < deadline:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return result
            fb = NavigateToPose.Feedback()
            fb.distance_remaining = 1.5
            fb.number_of_recoveries = 0
            # Shutting the mock down while a goal is in flight tears the
            # context out from under this publisher. That is a normal way for
            # a test run to end, not a failure worth a traceback.
            try:
                goal_handle.publish_feedback(fb)
            except Exception:
                goal_handle.abort()
                return result
            time.sleep(0.05)
        if self.nav_mode == "hang":
            while not goal_handle.is_cancel_requested:
                time.sleep(0.05)
            goal_handle.canceled()
            return result
        if self.nav_mode == "abort":
            result.error_code = int(self.nav_error_code)
            result.error_msg = f"mock abort code {self.nav_error_code}"
            goal_handle.abort()
            return result
        if self.nav_mode != "succeed_without_moving":
            self.robot = (goal_handle.request.pose.pose.position.x,
                          goal_handle.request.pose.pose.position.y)
            # Let the new pose reach tf2 before the caller is told it arrived.
            # nav_feedback_server checks the robot's position the moment the
            # result lands; without this it reads the pose from the PREVIOUS
            # goal and calls a real arrival false.
            if self.publish_tf:
                time.sleep(0.35)
        goal_handle.succeed()
        return result


def main():
    rclpy.init()
    node = MockNav2()
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
