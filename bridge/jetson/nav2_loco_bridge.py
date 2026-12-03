#!/usr/bin/env python3
"""Bridge Nav2 /cmd_vel (published from the desktop) to the real G1's loco_client.

Runs on the Jetson only -- loco/net_switcher services only accept commands
from the Jetson's own DDS participant (confirmed via packet capture in an
earlier session; the desktop cannot reach loco directly). Nav2 planning runs
on the desktop and publishes /cmd_vel over the shared ROS_DOMAIN_ID; this
node is the only thing that turns that into real Move() calls.

Safety:
  - Does NOT auto-balance/stand on startup. Robot stays damped until an
    explicit /bridge/enable True is published.
  - Watchdog: if no /cmd_vel arrives for STALE_TIMEOUT seconds while enabled,
    calls StopMove().
  - /bridge/enable False or /bridge/estop True calls Damp() immediately and
    ignores further /cmd_vel until re-enabled.
"""
import json
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_api import (
    ROBOT_API_ID_LOCO_GET_FSM_ID,
    ROBOT_API_ID_LOCO_GET_FSM_MODE,
)

STALE_TIMEOUT = 0.5
MAX_VX = 0.35
MAX_VY = 0.25
MAX_VYAW = 0.5


def _rpc_get_int(client, api_id):
    try:
        code, data = client._Call(api_id, "{}")
        if code == 0 and data:
            return json.loads(data).get("data")
    except Exception:
        pass
    return None


def clamp(v, lim):
    return max(-lim, min(lim, v))


class Nav2LocoBridge(Node):
    def __init__(self):
        super().__init__("nav2_loco_bridge")

        self.declare_parameter("interface", "eth1")
        interface = self.get_parameter("interface").get_parameter_value().string_value

        ChannelFactoryInitialize(0, interface)
        self.robot = LocoClient()
        self.robot.SetTimeout(10.0)
        self.robot.Init()
        # Python wrapper has no SwitchToUserCtrl/SwitchToInternalCtrl
        # bindings (unlike the C++ SDK) -- register manually.
        self.robot._RegistApi(7110, 0)  # SWITCH_TO_USER_CTRL
        self.robot._RegistApi(7111, 0)  # SWITCH_TO_INTERNAL_CTRL (not impl on this fw)
        code = self.robot.SetFsmId(1)  # Damp
        self.get_logger().warn(f"Startup SetFsmId(1) [Damp] -> code={code}")
        self.get_logger().warn(
            f"Bridge started, robot DAMPED. FSM ID={_rpc_get_int(self.robot, ROBOT_API_ID_LOCO_GET_FSM_ID)} "
            f"Mode={_rpc_get_int(self.robot, ROBOT_API_ID_LOCO_GET_FSM_MODE)}. "
            "Publish True on /bridge/enable to allow motion."
        )

        self.enabled = False
        self.balanced = False
        self.last_cmd_time = None
        self.lock = threading.Lock()

        self.create_subscription(Twist, "/cmd_vel", self.cmd_vel_cb, 10)
        self.create_subscription(Bool, "/bridge/enable", self.enable_cb, 10)
        self.create_subscription(Bool, "/bridge/estop", self.estop_cb, 10)

        self.create_timer(0.1, self.watchdog_tick)

    def enter_balancing(self):
        # FSM IDs per the C++ unitree_sdk2 header
        # (include/unitree/robot/g1/loco/g1_loco_client.hpp), which is the
        # authoritative/current mapping for this firmware -- the Python
        # wrapper's convenience methods (Squat2StandUp=706, Start=200) use a
        # stale ID scheme that this firmware silently no-ops on (RPC still
        # returns code=0 even though fsm_id 706 doesn't exist here).
        # Damp=1, Squat=2, Sit=3, StandUp=4, Start=500.
        code = self.robot.SetFsmId(1)  # Damp
        self.get_logger().warn(f"SetFsmId(1) [Damp] -> code={code}")
        time.sleep(0.5)

        # Physical remote confirmed the robot walks fine standalone -- so
        # the internal ai_sport policy (driven by the remote) likely still
        # holds control priority over our SDK client. Hand control to the
        # SDK/user explicitly before issuing FSM/velocity commands.
        code, _ = self.robot._Call(7110, json.dumps({"data": False}))
        self.get_logger().warn(f"SwitchToUserCtrl() -> code={code}")
        time.sleep(0.5)

        code = self.robot.SetFsmId(4)  # StandUp
        self.get_logger().warn(f"SetFsmId(4) [StandUp] -> code={code}")
        time.sleep(2.0)
        fsm_id = _rpc_get_int(self.robot, ROBOT_API_ID_LOCO_GET_FSM_ID)
        self.get_logger().warn(f"After StandUp: FSM ID={fsm_id}")

        # FSM 500 ("Start"/Regular Mode) = 1-DOF-waist variant, known to
        # accept commands (code=0) with no real effect on other robots.
        # FSM 501 = Regular Mode for 3-DOF waist -- tried, cmd_vel still had
        # no visible effect. FSM 801 = "Running Mode", documented as having
        # better balance than 501 -- trying this next.
        # (source: roboticsknowledgebase.com/wiki/common-platforms/unitree-g1/)
        code = self.robot.SetFsmId(801)  # Running Mode
        self.get_logger().warn(f"SetFsmId(801) [Running Mode] -> code={code}")
        time.sleep(1.0)
        fsm_id = _rpc_get_int(self.robot, ROBOT_API_ID_LOCO_GET_FSM_ID)
        fsm_mode = _rpc_get_int(self.robot, ROBOT_API_ID_LOCO_GET_FSM_MODE)
        self.get_logger().warn(f"After FSM 801: FSM ID={fsm_id} Mode={fsm_mode}")
        # NOTE: SwitchToInternalCtrl (api 7111) tried here previously --
        # this firmware returns code=3203 (RPC_ERR_SERVER_API_NOT_IMPL,
        # "Api not implement error"), i.e. it genuinely doesn't exist on
        # this robot. Removed.

    def enable_cb(self, msg: Bool):
        with self.lock:
            if msg.data and not self.enabled:
                self.get_logger().warn("ENABLING bridge -- entering balancing stance now.")
                try:
                    self.enter_balancing()
                    self.balanced = True
                    self.enabled = True
                    self.last_cmd_time = time.time()
                    self.get_logger().warn("Bridge ENABLED. Robot will follow /cmd_vel.")
                except Exception as e:
                    self.get_logger().error(f"Balancing failed: {e}")
                    self.robot.Damp()
                    self.enabled = False
                    self.balanced = False
            elif not msg.data and self.enabled:
                self.get_logger().warn("DISABLING bridge -- stopping and damping.")
                self.robot.StopMove()
                self.robot.Damp()
                self.enabled = False
                self.balanced = False

    def estop_cb(self, msg: Bool):
        if msg.data:
            with self.lock:
                self.get_logger().error("ESTOP -- damping immediately.")
                self.robot.Damp()
                self.enabled = False
                self.balanced = False

    def cmd_vel_cb(self, msg: Twist):
        with self.lock:
            if not self.enabled or not self.balanced:
                return
            self.last_cmd_time = time.time()
            vx = clamp(msg.linear.x, MAX_VX)
            vy = clamp(msg.linear.y, MAX_VY)
            vyaw = clamp(msg.angular.z, MAX_VYAW)
            if abs(vx) < 0.03 and abs(vy) < 0.03 and abs(vyaw) < 0.03:
                code = self.robot.SetVelocity(0.0, 0.0, 0.0)
            else:
                # SetVelocity (not the Move() wrapper) so we get the RPC
                # return code -- Move() discards it, same issue as Damp().
                code = self.robot.SetVelocity(vx, vy, vyaw, 864000.0)
            if code != 0:
                self.get_logger().warn(f"SetVelocity({vx:.2f},{vy:.2f},{vyaw:.2f}) -> code={code}")

    def watchdog_tick(self):
        with self.lock:
            if not self.enabled:
                return
            if self.last_cmd_time is not None and (time.time() - self.last_cmd_time) > STALE_TIMEOUT:
                self.robot.StopMove()


def main(args=None):
    rclpy.init(args=args)
    node = Nav2LocoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.robot.StopMove()
            node.robot.Damp()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
