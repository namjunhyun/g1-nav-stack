#!/usr/bin/env python3
"""Controlled A/B test: does the physical remote suppress SDK velocity commands?

Standing hypothesis from the 2026-08-07 session: every confirmed SDK-driven
motion happened while the remote was OFF (its battery had died), and most
"robot ignores commands" episodes happened shortly after the remote was
switched back on to enter Running Mode via R2+A. A powered-on remote streams
zero-velocity joystick state continuously, which may take priority over SDK
SetVelocity. This was never controlled for, so it could explain the whole
"sometimes moves, sometimes doesn't" pattern.

This script makes the comparison explicit and logged instead of anecdotal.

Run on the Jetson, robot standing in Running Mode (FSM 801), spotter present,
clear space ahead:

    python3 remote_interference_test.py eth1

It runs one identical 3-second forward command per trial and prints the
odometry-free evidence we can see from here (FSM id/mode + RPC codes); YOU
report whether the legs moved when prompted. Do the whole thing twice:
remote ON (sticks centered) and remote OFF.
"""
import json
import sys
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient
from unitree_sdk2py.g1.loco.g1_loco_api import (
    ROBOT_API_ID_LOCO_GET_FSM_ID,
    ROBOT_API_ID_LOCO_GET_FSM_MODE,
)

TEST_VX = 0.18       # comfortably above the measured ~0.15 dead zone
TEST_VYAW = 0.30     # confirmed-working in-place rotation speed
DURATION_S = 3.0
TICK = 0.2           # resend at 5 Hz, same as the real bridge's heartbeat


def get_int(client, api_id):
    code, data = client._Call(api_id, "{}")
    if code == 0 and data:
        return json.loads(data).get("data")
    return None


def run_trial(robot, label, vx, vy, vyaw):
    fsm = get_int(robot, ROBOT_API_ID_LOCO_GET_FSM_ID)
    mode = get_int(robot, ROBOT_API_ID_LOCO_GET_FSM_MODE)
    print(f"\n--- {label} ---")
    print(f"    FSM={fsm} Mode={mode}  (must be 801 or the test is invalid)")
    if fsm != 801:
        print("    !! NOT in Running Mode -- re-enter with the remote (R2+A) and rerun.")
        return

    print(f"    commanding ({vx}, {vy}, {vyaw}) for {DURATION_S}s ... WATCH THE LEGS")
    codes = set()
    t_end = time.time() + DURATION_S
    while time.time() < t_end:
        codes.add(robot.SetVelocity(vx, vy, vyaw, 2.0))
        time.sleep(TICK)
    robot.SetVelocity(0.0, 0.0, 0.0)

    fsm_after = get_int(robot, ROBOT_API_ID_LOCO_GET_FSM_ID)
    print(f"    RPC codes seen: {codes}   FSM after: {fsm_after}")
    print(f"    -> Did the robot move? (record it; RPC code 0 does NOT mean it moved)")


def main():
    interface = sys.argv[1] if len(sys.argv) > 1 else "eth1"
    ChannelFactoryInitialize(0, interface)
    robot = LocoClient()
    robot.SetTimeout(10.0)
    robot.Init()
    try:
        _run(robot)
    finally:
        # Always stop, including on Ctrl-C -- each trial command carries a
        # 2 s duration, so an operator interrupting *because* the robot is
        # heading somewhere bad would otherwise get 2 more seconds of walk.
        robot.SetVelocity(0.0, 0.0, 0.0)
        print("Stop command sent.")


def _run(robot):
    print("=" * 68)
    print("REMOTE INTERFERENCE A/B TEST")
    print("Robot must already be standing in Running Mode (FSM 801).")
    print("Run this script twice: once with the remote ON (sticks centered),")
    print("once with it fully OFF. Same trials, compare whether legs move.")
    print("=" * 68)
    input("\nPress Enter when the robot is standing, spotter ready, space clear...")

    run_trial(robot, "TRIAL 1: forward", TEST_VX, 0.0, 0.0)
    input("\nPress Enter for the rotation trial...")
    run_trial(robot, "TRIAL 2: in-place rotation", 0.0, 0.0, TEST_VYAW)

    print("\nDone. Robot commanded to stop.")
    print("If forward/rotation work with the remote OFF but not ON, the remote")
    print("is overriding SDK commands -> operating rule becomes: R2+A to enter")
    print("Running Mode, then power the remote OFF before autonomous runs.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nInterrupted.")
