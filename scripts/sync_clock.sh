#!/usr/bin/env bash
# Match the Jetson's clock to this machine, sub-second.
#
# Why this exists as its own command, runnable mid-session:
#
# Nav2's ControllerServer::isGoalReached() transforms the goal pose into the
# local costmap's frame and IGNORES whether the transform succeeded. When the
# TF is older than the costmap's transform_tolerance the transform fails and
# the goal pose is left default-initialised at (0, 0). The robot's odom
# coordinates start at the origin, so it is already inside xy_goal_tolerance of
# that phantom goal: "Reached the goal!" is announced without a step taken,
# bt_navigator reports success, and the trial records an arrival, an
# observation of the room it never reached, and a decision built on both.
# Nothing looks broken.
#
# The Jetson's clock is what pushes the TF over the tolerance. On 2026-09-09 it
# was 1.425 s behind and every goal returned REACHED instantly with /cmd_vel
# pinned at 0.000. start_jetson.sh now syncs sub-second at boot and the
# tolerances are 1.0 s, but the clock drifts, so this is here to be re-run
# between trials -- it takes two seconds and costs nothing.
#
#   scripts/sync_clock.sh
JETSON=${JETSON:-unitree@192.168.123.174}
PW=${JETSON_PW:-123}
for i in 1 2 3 4; do
  a=$(date +%s.%N); j=$(ssh -o ConnectTimeout=6 "$JETSON" 'date +%s.%N' 2>/dev/null); b=$(date +%s.%N)
  if [ -z "$j" ]; then echo "  cannot reach ${JETSON}"; exit 1; fi
  off=$(python3 -c "print(f'{(($a+$b)/2)-$j:.4f}')")
  if [ "$(python3 -c "print(1 if abs($off)<0.10 else 0)")" = "1" ]; then
    echo "  clock ok: Jetson is ${off}s behind (tolerance 1.0s)"; exit 0
  fi
  echo "  Jetson is ${off}s behind -- correcting"
  ssh -o ConnectTimeout=6 "$JETSON" \
    "echo $PW | sudo -S -p '' date -s \"@\$(date +%s.%N | awk -v o=$off '{printf \"%.6f\", \$1+o}')\" >/dev/null 2>&1" \
    >/dev/null 2>&1
done
echo "  WARNING: still ${off}s behind. Goals may come back REACHED without moving."
exit 1
