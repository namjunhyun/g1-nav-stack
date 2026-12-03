#!/usr/bin/env python3
"""Desktop side: /cmd_vel (Jazzy, local, reliable) -> UDP to the Jetson.

Pairs with udp_to_loco.py on the Jetson. This replaces the old scheme
where the Jetson's Foxy rclpy node subscribed to the desktop's Jazzy
/cmd_vel directly -- that cross-version DDS link kept silently dying.
Here the ROS subscription is same-machine same-version (desktop only),
and the cross-machine hop is a dumb UDP datagram that cannot "unsubscribe".

Sends at a fixed 20 Hz (latest target), plus immediately on every
received cmd_vel, so the Jetson-side stale watchdog (0.5 s) never trips
while Nav2 is actively commanding.
"""
import json
import socket
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

JETSON_IP = "192.168.123.174"
UDP_PORT = 9870
SEND_PERIOD = 0.05        # 20 Hz
CMD_STALE_TIMEOUT = 0.3   # stop re-sending a target older than this


class CmdVelUdpSender(Node):
    def __init__(self):
        super().__init__("cmd_vel_udp_sender")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.lock = threading.Lock()
        self.vx = 0.0
        self.vy = 0.0
        self.vyaw = 0.0
        self.last_cmd_time = None
        self.estopped = False

        self.create_subscription(Twist, "/cmd_vel", self.cmd_vel_cb, 10)
        self.create_subscription(Bool, "/bridge/estop", self.estop_cb, 10)
        self.create_timer(SEND_PERIOD, self.tick)
        self.get_logger().info(f"cmd_vel -> UDP {JETSON_IP}:{UDP_PORT} at {1/SEND_PERIOD:.0f} Hz")

    def send(self, payload: dict):
        try:
            self.sock.sendto(json.dumps(payload).encode(), (JETSON_IP, UDP_PORT))
        except OSError as e:
            self.get_logger().warn(f"UDP send failed: {e}")

    def cmd_vel_cb(self, msg: Twist):
        with self.lock:
            if self.estopped:
                return  # latched: ignore commands until the node is restarted
            self.vx = msg.linear.x
            self.vy = msg.linear.y
            self.vyaw = msg.angular.z
            self.last_cmd_time = time.time()
            vx, vy, vyaw = self.vx, self.vy, self.vyaw
        self.send({"vx": vx, "vy": vy, "vyaw": vyaw})
        self._rx_count = getattr(self, "_rx_count", 0) + 1
        if self._rx_count % 20 == 1:
            self.get_logger().info(f"[rx {self._rx_count}] cmd_vel ({vx:.2f},{vy:.2f},{vyaw:.2f})")

    def estop_cb(self, msg: Bool):
        if msg.data:
            with self.lock:
                self.estopped = True
                self.vx = self.vy = self.vyaw = 0.0
            self.get_logger().error("ESTOP latched -- zero+estop will be repeated every tick.")

    def tick(self):
        with self.lock:
            vx, vy, vyaw = self.vx, self.vy, self.vyaw
            last_cmd_time = self.last_cmd_time
            estopped = self.estopped

        if estopped:
            # Repeat every tick: a single UDP datagram can be dropped, and an
            # e-stop that depends on one packet arriving is not an e-stop.
            self.send({"vx": 0.0, "vy": 0.0, "vyaw": 0.0, "estop": True})
            return

        # Don't keep re-transmitting a stale target. Without this, a dead
        # Nav2 (or a silently-stopped local subscription -- the exact failure
        # that motivated the UDP redesign) would leave us broadcasting the
        # last non-zero velocity forever, continuously refreshing the
        # Jetson's stale watchdog and walking the robot away. Failing to
        # zero here converts "robot stops" into "robot runs away".
        if last_cmd_time is None or (time.time() - last_cmd_time) > CMD_STALE_TIMEOUT:
            self.send({"vx": 0.0, "vy": 0.0, "vyaw": 0.0})
            return

        self.send({"vx": vx, "vy": vy, "vyaw": vyaw})


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelUdpSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send({"vx": 0.0, "vy": 0.0, "vyaw": 0.0})
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
