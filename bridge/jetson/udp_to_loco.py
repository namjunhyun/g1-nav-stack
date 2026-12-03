#!/usr/bin/env python3
"""Jetson side: UDP -> loco SetVelocity. NO ROS AT ALL on this side.

Why: the previous bridge subscribed to /cmd_vel via rclpy on ROS2 Foxy,
receiving from a Jazzy desktop. That cross-version DDS link was silently
dying mid-session (constant rmw_cyclonedds serdata.cpp deserialization
errors, subscription stops delivering while the publisher keeps sending),
which looked like "the robot randomly stops obeying." The SDK RPC itself
(SetVelocity) was proven reliable every time it was called directly.

So: desktop now sends velocity targets as tiny JSON UDP packets (port
9870), and this script -- plain Python + unitree_sdk2py only -- runs a
20 Hz control loop that forwards the latest target to the robot. Modeled
on trcp/g1_ws's erasers_g1_common_cpp/src/cmd_vel.cpp control-loop design
(fixed-rate loop decoupled from reception, on-change + 5 Hz heartbeat
resend, stale watchdog).

Run (on Jetson):
  python3 udp_to_loco.py            # uses eth1
"""
import json
import math
import socket
import sys
import threading
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.g1.loco.g1_loco_api import (
    ROBOT_API_ID_LOCO_GET_FSM_ID,
    ROBOT_API_ID_LOCO_GET_FSM_MODE,
)

UDP_PORT = 9870
CONTROL_PERIOD = 0.05   # 20 Hz
HEARTBEAT_PERIOD = 0.2  # resend unchanged target at 5 Hz
STALE_TIMEOUT = 0.5     # no packet for this long -> stop
# 1 s: the 0.2 s heartbeat means expiry can never cause a mid-walk stall,
# while keeping the runaway distance bounded if this process is killed
# outright (~0.25 m at max speed, vs ~2.5 m if this were 10 s).
SETVELOCITY_DURATION = 1.0
# Raised from 0.25/0.15/0.35 after the 08-10 measurements: the minimum gait
# speed is ~0.20, so a 0.25 ceiling left Nav2 almost no usable band between
# "ignored" and "clamped". 0.28 was verified walking; 0.40 rad/s rotation
# verified. Still well inside the pretrained policy's trained range.
MAX_VX = 0.35
MAX_VY = 0.20
MAX_VYAW = 0.60

# Minimum-gait-speed snap ("0 or >= min" invariant). The G1's walking policy
# silently ignores linear commands below its minimum gait speed (RPC still
# returns code=0), so the last hop before the SDK enforces the invariant no
# matter which Nav2 controller/smoother produced the command.
#
# Measured 2026-08-10 on this robot, standing on the floor, commands held for
# 3-5 s each: 0.18 produced no motion; 0.20, 0.24 and 0.28 all walked, and
# 0.24 held for a full commanded 5 s without stopping early. So the boundary
# is between 0.18 and 0.20 -- higher than the 0.15 estimated on 08-07 (that
# session's robot was partly supported by the gantry, which likely lowered
# the apparent threshold). 0.22 leaves margin above 0.20.
# The same pattern held for rotation: 0.30 rad/s moved only ~1.2 s of a 3 s
# command while 0.50 rad/s moved ~2 s, so MIN_ANG is raised too.
ZERO_EPS = 0.03   # below this: treat as an intentional stop
MIN_LIN = 0.22    # measured dead zone (0.18 dead / 0.20 walks) + margin
# 0.50, NOT lower. 0.25 was tried to allow finer heading correction and the
# robot simply stopped responding to in-place rotation: the bridge sat
# sending vyaw=-0.25 indefinitely while the robot stood still. Measured
# behaviour: 0.30 rad/s moved only ~1.2 s of a 3 s command, 0.50 rad/s moved
# ~2 s. Rotation authority is a hardware floor -- fine final heading has to
# come from a wider yaw_goal_tolerance, not from a smaller command.
MIN_ANG = 0.50


def clamp(v, lim):
    return max(-lim, min(lim, v))


def snap_to_gait_min(vx, vy, vyaw):
    """Return velocities that are either zero or above the gait dead zone.

    Linear: scale the (vx, vy) vector up to MIN_LIN preserving direction
    (machida_navigation's approach), and scale vyaw by the SAME factor so
    the commanded path curvature (omega / v) is preserved -- speeding up
    translation without speeding up rotation would turn a tight curve into
    a wide one and cut corners.

    Angular: only snapped up in place, i.e. when there is no translation to
    define a curvature in the first place.
    """
    spd = math.hypot(vx, vy)
    if spd < ZERO_EPS:
        vx = vy = 0.0
    elif spd < MIN_LIN:
        s = MIN_LIN / spd
        vx *= s
        vy *= s
        vyaw *= s
        vyaw = clamp(vyaw, MAX_VYAW)
    if abs(vx) < 1e-3 and abs(vy) < 1e-3:
        if ZERO_EPS < abs(vyaw) < MIN_ANG:
            vyaw = math.copysign(MIN_ANG, vyaw)
        elif abs(vyaw) <= ZERO_EPS:
            vyaw = 0.0
    return vx, vy, vyaw


def get_int(client, api_id):
    code, data = client._Call(api_id, "{}")
    if code == 0 and data:
        return json.loads(data).get("data")
    return None


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.vx = 0.0
        self.vy = 0.0
        self.vyaw = 0.0
        self.last_rx = None
        self.estop_pending = False   # a fresh estop packet to act on
        self.estopped = False        # latched: refuse motion until restart


def rx_thread(sock, st: State):
    while True:
        try:
            data, _addr = sock.recvfrom(512)
            msg = json.loads(data.decode())
            with st.lock:
                if msg.get("estop"):
                    st.estop_pending = True
                    st.estopped = True
                if st.estopped:
                    # Latched: keep velocities at zero no matter what Nav2
                    # is still publishing. Recovering from an e-stop requires
                    # the operator to re-enter Running Mode with the remote,
                    # and without this latch the robot would resume walking
                    # toward the old goal the instant they did.
                    st.vx = st.vy = st.vyaw = 0.0
                else:
                    st.vx = clamp(float(msg.get("vx", 0.0)), MAX_VX)
                    st.vy = clamp(float(msg.get("vy", 0.0)), MAX_VY)
                    st.vyaw = clamp(float(msg.get("vyaw", 0.0)), MAX_VYAW)
                st.last_rx = time.time()
        except Exception as e:
            print(f"rx error: {e}", flush=True)


def main():
    interface = sys.argv[1] if len(sys.argv) > 1 else "eth1"
    ChannelFactoryInitialize(0, interface)
    robot = LocoClient()
    robot.SetTimeout(10.0)
    robot.Init()

    fsm = get_int(robot, ROBOT_API_ID_LOCO_GET_FSM_ID)
    mode = get_int(robot, ROBOT_API_ID_LOCO_GET_FSM_MODE)
    print(f"udp_to_loco started. FSM ID={fsm} Mode={mode}. Listening on UDP {UDP_PORT}.", flush=True)
    print("NOT sending Damp/StandUp -- robot must already be in Running Mode via remote.", flush=True)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", UDP_PORT))

    st = State()
    threading.Thread(target=rx_thread, args=(sock, st), daemon=True).start()

    last_sent = (0.0, 0.0, 0.0)
    last_send_time = 0.0
    is_stopped = True
    count = 0
    last_fsm_check = 0.0
    last_fsm = None

    while True:
        loop_start = time.time()

        # FSM watchdog: the robot can silently drop out of Running Mode
        # (observed tonight: 801 -> 706/squat with no command from us), after
        # which every SetVelocity is accepted (code=0) but ignored -- the
        # single most confusing failure mode of this whole session. Poll the
        # FSM once a second and shout the moment it is not 801.
        if loop_start - last_fsm_check > 1.0:
            last_fsm_check = loop_start
            fsm_now = get_int(robot, ROBOT_API_ID_LOCO_GET_FSM_ID)
            if fsm_now != last_fsm:
                if fsm_now == 801:
                    print(f"FSM -> 801 (Running Mode) -- commands will be obeyed.", flush=True)
                else:
                    print(f"*** FSM -> {fsm_now}: NOT Running Mode! Robot will IGNORE velocity "
                          f"commands until re-entered via remote (R2+A). ***", flush=True)
                last_fsm = fsm_now
        with st.lock:
            vx, vy, vyaw = st.vx, st.vy, st.vyaw
            last_rx = st.last_rx
            estop_pending = st.estop_pending
            estopped = st.estopped
            st.estop_pending = False

        if estop_pending:
            print("ESTOP -- stopping and damping. Motion stays disabled until "
                  "this bridge is restarted.", flush=True)
            robot.SetVelocity(0.0, 0.0, 0.0)
            robot.SetFsmId(1)
            is_stopped = True
            time.sleep(CONTROL_PERIOD)
            continue

        if estopped:
            # Stay latched. Do not touch the robot -- the operator may be
            # re-standing it with the remote, and re-sending Damp would
            # fight them. Restart this bridge to resume autonomy.
            time.sleep(CONTROL_PERIOD)
            continue

        now = time.time()
        stale = last_rx is None or (now - last_rx) > STALE_TIMEOUT
        if stale:
            vx = vy = vyaw = 0.0

        vx, vy, vyaw = snap_to_gait_min(vx, vy, vyaw)

        is_zero = abs(vx) < 1e-3 and abs(vy) < 1e-3 and abs(vyaw) < 1e-3

        if is_zero:
            if not is_stopped:
                code = robot.SetVelocity(0.0, 0.0, 0.0)
                count += 1
                print(f"[{count}] stop -> code={code}" + (" (stale)" if stale else ""), flush=True)
                if code == 0:
                    is_stopped = True
                last_sent = (0.0, 0.0, 0.0)
                last_send_time = now
        else:
            changed = (
                abs(vx - last_sent[0]) > 0.01
                or abs(vy - last_sent[1]) > 0.01
                or abs(vyaw - last_sent[2]) > 0.01
            )
            heartbeat_due = (now - last_send_time) > HEARTBEAT_PERIOD
            if changed or heartbeat_due:
                code = robot.SetVelocity(vx, vy, vyaw, SETVELOCITY_DURATION)
                count += 1
                if code == 0:
                    is_stopped = False
                    last_sent = (vx, vy, vyaw)
                last_send_time = now
                if count % 10 == 1 or code != 0:
                    print(f"[{count}] SetVelocity({vx:.2f},{vy:.2f},{vyaw:.2f}) -> code={code}", flush=True)

        elapsed = time.time() - loop_start
        if elapsed < CONTROL_PERIOD:
            time.sleep(CONTROL_PERIOD - elapsed)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
