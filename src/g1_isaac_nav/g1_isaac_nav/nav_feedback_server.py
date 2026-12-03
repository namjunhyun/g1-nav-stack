#!/usr/bin/env python3
"""Standardized navigation interface for an external high-level decision
module (semantic target selection / replanning).

Interface:
  Subscribe  /g1_nav/goal        (geometry_msgs/PoseStamped) -- send a target
  Subscribe  /g1_nav/cancel      (std_msgs/Bool)  -- stop in place
  Publish    /g1_nav/status      (std_msgs/String) -- coarse state, see below
  Publish    /g1_nav/status_json (std_msgs/String) -- the same event with the
                                 detail a caller needs to act on

Internally wraps Nav2's navigate_to_pose action so the caller doesn't need to
know anything about Nav2's own action API.

## Why the outcome is not a single "it failed" value

An external planner has to tell three situations apart, because each implies
a different next move:

  BLOCKED_UNREACHABLE -- no path exists to that goal from where we are. The
      planner ran and said so. Retrying achieves nothing; pick another
      target, or report that nothing satisfies the request.
  BLOCKED_EN_ROUTE    -- a path existed and the robot set off, but the
      controller could not follow it: something appeared in the way, or the
      robot stopped making progress. The world changed mid-execution. Worth
      re-querying reachability (see reachability_server) before giving up
      on this target.
  FAILED              -- the stack itself misbehaved (TF error, Nav2 not
      running, goal rejected). Says nothing about the world. Not evidence
      that the target is unreachable.

Collapsing these into one value -- which this node used to do -- makes a
cancelled goal indistinguishable from a genuinely unreachable room, so a
caller reasoning about what is reachable would draw a false conclusion from
its own cancel.

`error_code` in the JSON message is Nav2's own code, propagated from
whichever server failed: 1xx from the controller (105
FAILED_TO_MAKE_PROGRESS, 106 NO_VALID_CONTROL, ...), 2xx from the planner
(205 START_OCCUPIED, 206 GOAL_OCCUPIED, 208 NO_VALID_PATH, ...). The mapping
to the coarse values above is in `_classify`.

## Status values

  NAVIGATING           goal accepted, actively moving
  REACHED              arrived within tolerance
  CANCELLED            stopped on request (/g1_nav/cancel), robot standing
  BLOCKED_UNREACHABLE  no valid path from here
  BLOCKED_EN_ROUTE     path existed, could not be followed
  FAILED               stack-level failure, tells you nothing about the world

`/g1_nav/status_json` carries, in addition:

  {"status": ..., "goal_id": 7, "error_code": 208, "error_msg": "...",
   "distance_remaining": 1.83, "recoveries": 0, "stamp": 1234.5}

`goal_id` increments per accepted goal, so an asynchronous caller can tell
which request an outcome belongs to; late events from a superseded goal are
dropped rather than reported.
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.action.client import GoalStatus
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String, Bool
from nav2_msgs.action import NavigateToPose
from action_msgs.srv import CancelGoal
from tf2_ros import Buffer, TransformListener

# Nav2 error codes, by originating server. Anything 2xx came from the
# planner, which means the question "is there a path?" was actually asked
# and answered. Anything 1xx came from the controller, which only runs after
# a path was found -- so the world changed while we were walking.
PLANNER_CODE_MIN, PLANNER_CODE_MAX = 200, 299
CONTROLLER_CODE_MIN, CONTROLLER_CODE_MAX = 100, 199

# Planner codes that mean "the stack is broken", not "the world says no".
PLANNER_NOT_ABOUT_THE_WORLD = {
    201,  # INVALID_PLANNER
    202,  # TF_ERROR
}
CONTROLLER_NOT_ABOUT_THE_WORLD = {
    101,  # INVALID_CONTROLLER
    102,  # TF_ERROR
}


class NavFeedbackServer(Node):
    def __init__(self):
        super().__init__("nav_feedback_server")
        self._action_client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        # A cancel must also reach goals this node never dispatched. RViz's
        # "2D Goal Pose" button and click_to_goal both publish /goal_pose,
        # which bt_navigator picks up and turns into an action goal *inside
        # itself* -- so self._goal_handle is None and cancelling it stops
        # nothing while the robot keeps walking. An empty CancelGoal request
        # (zero goal_id, zero stamp) means "cancel every goal" per the action
        # spec, which covers both routes.
        self._cancel_all = self.create_client(
            CancelGoal, "/navigate_to_pose/_action/cancel_goal")
        self.status_pub = self.create_publisher(String, "/g1_nav/status", 10)
        self.json_pub = self.create_publisher(String, "/g1_nav/status_json", 10)
        self.create_subscription(PoseStamped, "/g1_nav/goal", self.on_goal, 10)
        self.create_subscription(Bool, "/g1_nav/cancel", self.on_cancel, 10)

        self._goal_handle = None
        self._goal_id = 0            # increments per goal accepted
        self._active_id = None       # the goal whose events we still care about
        self._cancelled_ids = set()  # cancelled by us: suppress the CANCELED result
        self._last_feedback = None

        # An arrival is checked against the robot's actual pose before it is
        # reported. Nav2 can announce one that did not happen:
        # ControllerServer::isGoalReached() transforms the goal into the local
        # costmap frame and ignores the transform's return value, so a TF older
        # than transform_tolerance leaves the goal at a default-initialised
        # (0, 0). The robot's odom coordinates start at the origin, so it sits
        # inside xy_goal_tolerance of that phantom goal before it has moved and
        # the controller says "Reached the goal!" with three metres to walk.
        # 2026-09-09: the Jetson clock was 1.425 s behind and every goal came
        # back REACHED instantly with /cmd_vel at 0.000. Nothing downstream
        # could tell -- the trial recorded arrivals, observed empty rooms and
        # scored them. The clock is synced and the tolerances are raised, but
        # a wrong answer that looks like a right one must be made loud rather
        # than made unlikely.
        self._tf = Buffer()
        TransformListener(self._tf, self)
        self._goal_pose = None       # (frame_id, x, y) of the goal in flight
        self.declare_parameter("arrival_check_m", 0.60)

        self.get_logger().info(
            "nav_feedback_server ready. PoseStamped on /g1_nav/goal, Bool on "
            "/g1_nav/cancel; watch /g1_nav/status (coarse) or "
            "/g1_nav/status_json (with error_code and distance_remaining)."
        )

    # ---------------------------------------------------------------- output

    def publish_status(self, status, goal_id=None, error_code=0, error_msg=""):
        self.status_pub.publish(String(data=status))

        payload = {
            "status": status,
            "goal_id": goal_id,
            "error_code": int(error_code),
            "error_msg": error_msg,
            "stamp": self.get_clock().now().nanoseconds / 1e9,
        }
        if self._last_feedback is not None:
            payload["distance_remaining"] = round(
                float(self._last_feedback.distance_remaining), 3)
            payload["recoveries"] = int(self._last_feedback.number_of_recoveries)
        self.json_pub.publish(String(data=json.dumps(payload)))

        detail = f" (code={error_code} {error_msg})" if error_code else ""
        self.get_logger().info(f"status -> {status}{detail}")

    @staticmethod
    def _classify(error_code):
        """Nav2 error code -> which of our three failure meanings it carries.

        Unknown/zero codes fall back to BLOCKED_UNREACHABLE: an aborted goal
        with no code attached is more likely a planning refusal than a stack
        fault, and calling it FAILED would tell the caller to retry forever.
        """
        code = int(error_code)
        if PLANNER_CODE_MIN <= code <= PLANNER_CODE_MAX:
            if code in PLANNER_NOT_ABOUT_THE_WORLD:
                return "FAILED"
            return "BLOCKED_UNREACHABLE"
        if CONTROLLER_CODE_MIN <= code <= CONTROLLER_CODE_MAX:
            if code in CONTROLLER_NOT_ABOUT_THE_WORLD:
                return "FAILED"
            return "BLOCKED_EN_ROUTE"
        return "BLOCKED_UNREACHABLE"

    # ----------------------------------------------------------------- input

    def on_cancel(self, msg: Bool):
        """Stop where we are: cancel the active goal, leave the robot standing.

        Distinct from the e-stop, which damps the robot and requires
        re-standing it with the remote. Cancelling makes Nav2 stop publishing
        cmd_vel; the bridge's stale watchdog then zeroes the velocity, so the
        robot finishes its step and stands.
        """
        if not msg.data:
            return
        cancelled_id = self._active_id
        if self._goal_handle is not None:
            # Remember the id so the CANCELED action result it will produce is
            # not re-reported as a navigation failure.
            if cancelled_id is not None:
                self._cancelled_ids.add(cancelled_id)
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None
        self._active_id = None
        self._cancel_every_goal()
        self.publish_status("CANCELLED", goal_id=cancelled_id)

    def _cancel_every_goal(self):
        """Cancel every goal on navigate_to_pose, whoever sent it.

        Unconditional: the whole point is to stop goals this node does not
        know about, so there is no local state that could tell us to skip it.
        Fire-and-forget -- a stop must not block on a reply, and the reply
        carries nothing we act on.
        """
        if not self._cancel_all.service_is_ready():
            # Nav2 down: nothing is driving the robot through it anyway.
            self.get_logger().warn(
                "cancel_goal service not available -- cancelled only the goal "
                "this node dispatched")
            return
        self._cancel_all.call_async(CancelGoal.Request())

    def on_goal(self, msg: PoseStamped):
        if not self._action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("navigate_to_pose action server not available")
            self.publish_status("FAILED", error_msg="navigate_to_pose unavailable")
            return

        # Supersede any goal in flight. Its result must not be reported as a
        # failure of the new goal, so tag it the same way a cancel does.
        if self._goal_handle is not None:
            if self._active_id is not None:
                self._cancelled_ids.add(self._active_id)
            self._goal_handle.cancel_goal_async()
            self._goal_handle = None

        self._goal_id += 1
        goal_id = self._goal_id
        self._last_feedback = None
        self._goal_pose = (msg.header.frame_id or "map",
                           msg.pose.position.x, msg.pose.position.y)

        goal = NavigateToPose.Goal()
        goal.pose = msg
        send_future = self._action_client.send_goal_async(
            goal, feedback_callback=lambda fb: self._on_feedback(fb, goal_id))
        send_future.add_done_callback(lambda f: self._on_goal_response(f, goal_id))

    # ------------------------------------------------------------- callbacks

    def _on_feedback(self, feedback_msg, goal_id):
        if goal_id != self._active_id:
            return
        self._last_feedback = feedback_msg.feedback

    def _on_goal_response(self, future, goal_id):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected by navigate_to_pose")
            self.publish_status("FAILED", goal_id=goal_id,
                                error_msg="goal rejected by navigate_to_pose")
            return
        self._goal_handle = goal_handle
        self._active_id = goal_id
        self.publish_status("NAVIGATING", goal_id=goal_id)
        goal_handle.get_result_async().add_done_callback(
            lambda f: self._on_result(f, goal_id))

    def _on_result(self, future, goal_id):
        # A goal we cancelled or superseded: its outcome is already reported.
        if goal_id in self._cancelled_ids:
            self._cancelled_ids.discard(goal_id)
            return
        if goal_id != self._active_id:
            return
        self._active_id = None
        self._goal_handle = None

        result = future.result()
        error_code = getattr(result.result, "error_code", 0)
        error_msg = getattr(result.result, "error_msg", "")

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            off = self._arrival_error()
            limit = float(self.get_parameter("arrival_check_m").value)
            if off is not None and off > limit:
                self.get_logger().error(
                    f"navigate_to_pose reported success but the robot is "
                    f"{off:.2f} m from the goal (limit {limit:.2f} m). "
                    "Not reporting REACHED. This is the stale-TF phantom goal: "
                    "check the Jetson clock and the TF age before trusting "
                    "anything else this run produced.")
                self.publish_status("FAILED", goal_id=goal_id,
                                    error_msg=f"false arrival, {off:.2f} m short")
            else:
                self.publish_status("REACHED", goal_id=goal_id)
        elif result.status == GoalStatus.STATUS_CANCELED:
            # Cancelled by someone other than us (e.g. a Nav2-side preempt).
            self.publish_status("CANCELLED", goal_id=goal_id)
        else:
            self.publish_status(self._classify(error_code), goal_id=goal_id,
                                error_code=error_code, error_msg=error_msg)


    def _arrival_error(self):
        """Metres between the robot and the goal it was just told it reached.

        None when it cannot be judged -- no goal recorded, or no transform --
        because an unmeasurable arrival must not be turned into a failure.
        """
        if self._goal_pose is None:
            return None
        frame, gx, gy = self._goal_pose
        try:
            t = self._tf.lookup_transform(
                frame, "base_link", rclpy.time.Time()).transform
        except Exception as exc:
            self.get_logger().warn(
                f"cannot check the arrival: no {frame}->base_link ({exc})")
            return None
        return math.hypot(t.translation.x - gx, t.translation.y - gy)


def main(args=None):
    rclpy.init(args=args)
    node = NavFeedbackServer()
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
