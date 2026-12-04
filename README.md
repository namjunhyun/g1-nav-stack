*(한국어 버전: [README.ko.md](README.ko.md))*

# G1 Real-Hardware Navigation

Real Unitree G1 + Livox MID360 FAST-LIO mapping, Nav2 waypoint navigation,
and a UDP velocity bridge that turns Nav2's `/cmd_vel` into real robot motion.
This is the low-level execution stack: mapping, localization, waypoint and
room-level navigation, and a status interface an external high-level
decision module can drive.


## Demo

### The robot itself

<img src="docs/media/g1_walking.gif" width="300" alt="The G1 walking across the lab floor" />

The G1 walking on its own legs across the lab. The white cable trailing
behind it is the UTP run direct to the desktop. SLAM and Nav2 run on the
desktop because the Jetson cannot carry them alone, so that cable is what
lidar data goes up and velocity commands come down — see
[Architecture](#architecture).

Everything below happens on this robot. It is worth seeing before the
screen recordings, because it is what the numbers in
[Navigation tuning](#navigation-tuning-current-values) are really about — a
machine that has a minimum walking speed, cannot brake inside one step, and
falls over if you get it wrong.

### Room-level navigation

![Defining rooms and driving to them](docs/media/room_navigation_demo.gif)

Recorded on the real G1, 2026-08-10.

<img src="docs/media/room_zones_abcd.png" width="360" alt="Lab map split into four rooms A-D" /> <img src="docs/media/rviz_rooms_live.png" width="440" alt="RViz on the real G1 showing rooms A-D on the live costmap" />

The lab map split into four rooms, A–D. Each dot is a room's goal pose and the arrow is the heading the robot ends up facing; the red X is the taped start mark (the map origin) and the red bars are obstacle placements. Right: the same four rooms in RViz on the real robot (2026-09-05) -- room outlines and goal arrows drawn over the live costmap and lidar scan, with the robot standing in room D.

- **Defining coordinates**: RViz on the left shows the map FAST-LIO +
  slam_toolbox are building live; the window on the right is the Room
  Manager GUI (`scripts/start_room_gui.sh`, or `ros2 run g1_isaac_nav
  room_manager_gui`). Drive the robot where you want the room to be, press
  **Use robot pose**, and its current (x, y, yaw) is filled in -- no
  transcribing coordinates by hand. Name it, **Add / Update**, and it
  appears in RViz immediately as an arrow labelled `name (x, y)` on
  `/g1_nav/room_markers`; **Save to rooms.yaml** persists it to
  `config/rooms.yaml`.
- **Driving**: select a room and press **Go to selected**. The bottom of the
  window shows the live robot pose and the navigation status --
  `NAVIGATING` / `REACHED` / `BLOCKED_UNREACHABLE` -- which is exactly the
  interface exposed to an external decision layer. A single **Publish Point**
  click in RViz also works as an ad-hoc goal.
- **Two levels of stop**:
  - **Stop here** (amber): publishes `Bool true` on `/g1_nav/cancel`.
    `nav_feedback_server` cancels the active Nav2 goal and the robot
    **stays standing** -- Nav2 stops publishing `/cmd_vel`, the bridge's
    0.5 s stale watchdog zeroes velocity, the robot finishes its step and
    waits. Still in Running Mode, so you can send the next goal
    immediately. Terminal equivalent: `bridge/desktop/stop.sh`.
  - **E-STOP** (red): **damps** the robot -- it goes limp. For when
    something is actually wrong; recovering means standing it back up with
    the remote and restarting the bridge. Terminal equivalent:
    `bridge/desktop/estop.sh`.

### Onboard-camera object detection

![Three classes detected at once on the G1's own camera](docs/media/object_detection_multiclass.png)

Captured 2026-08-10 — the first end-to-end run of the perception path on the
real robot: the G1's RealSense D435i colour stream, encoded on the Jetson and
decoded on the desktop, with YOLO-World's detections drawn back onto it by
`bridge/desktop/object_view.py`.

Three classes were requested in one message —
`person, chair, laptop` — and the detector searches for all of them in a
single pass. Each class gets its own colour, assigned in first-seen order,
and the chips in the black banner use the same colours as the boxes, so
"which class is that box?" is answerable at a glance. The green **FOUND** on
the left is `/g1_perception/verify_object_found`: true whenever *at least
one* requested class is present in the current frame.

In this frame it found two people (0.84, 0.81) and three chairs
(0.32, 0.29, 0.27). Two things in it are worth reading honestly rather than
as a success shot:

- **`laptop` was requested and not detected**, even though laptops are
  plainly visible. `FOUND` was still true because the people matched — the
  flag is a per-frame OR across the requested classes, not "all of them are
  here". Use `/g1_perception/verify_object_result` and check `class_id` when
  you need to know *which* class was seen.
- **The chair scores sit just above `CONF_THRESHOLD` (0.25)** while the
  people are at 0.8+, and the widest "chair 0.27" box encloses a seated
  person rather than a chair. Open-vocabulary detection is markedly weaker on
  the class names it was not effectively supervised on; treat a 0.27 detection
  as a hint, not a fact. Raising the threshold would drop the chairs
  entirely, which is why it is still 0.25.

No training or fine-tuning was involved. YOLO-World is open-vocabulary: the
class names are encoded by a CLIP text encoder at request time, so any noun
can be searched for by publishing a string. See
[Object detection](#object-detection-onboard-camera) for how to run it.

> Room coordinates only survive across sessions against a **frozen (saved)
> map**. Under live SLAM the origin moves every run, so save a map with
> `src/g1_isaac_nav/scripts/save_map.sh` and drive with
> `navigation_frozen.launch.py`.


> **SAFETY: supervised operation only.** Obstacle avoidance is enabled and
> working as of 2026-08-10, but there is no spin/backup recovery and no
> unsupervised run has been done -- see [Safety](#safety).

## Architecture

```
Jetson (robot's onboard compute, eth1-connected to desktop)
  - livox_ros_driver2      -> /livox/lidar, /livox/imu (real MID360 data)
  - bridge/jetson/udp_to_loco.py -- NO ROS: plain Python + unitree_sdk2py.
    Receives JSON UDP velocity datagrams on port 9870 and drives a 20 Hz
    loco_client.SetVelocity() control loop.
  - bridge/jetson/realsense_rgb_stream.py -- colour-only RealSense -> H.264
    RTP, teed to the desktop on UDP 5600 (detector) and 5601 (viewer)

Desktop (heavier compute, direct-wired to robot's internal switch)
  - spark_fast_lio (src/spark-fast-lio, patched -- see below)
  - slam_toolbox    -> /map            (live mapping, or localization against
                                        a frozen map)
  - pointcloud_to_laserscan -> /scan   (fake 2D scan from the 3D cloud)
  - Nav2 (planner/controller/bt_navigator/velocity_smoother)
  - RViz (custom config: top-down view, click-to-set-goal)
  - bridge/desktop/cmd_vel_udp_sender.py -- subscribes /cmd_vel locally and
    forwards it to the Jetson as UDP at 20 Hz
  - bridge/desktop/click_to_goal.py -- single-click "Publish Point" -> Nav2 goal
  - src/g1_isaac_nav/g1_isaac_nav/nav_feedback_server.py -- standardized
    NAVIGATING / REACHED / BLOCKED_UNREACHABLE interface for external callers
  - src/g1_isaac_nav/g1_isaac_nav/room_goal_server.py -- room-name goals
    ("room_b") on top of that same interface
  - src/g1_isaac_nav/g1_isaac_nav/room_manager_gui.py -- operator GUI for
    defining, visualizing and driving to rooms
  - src/g1_isaac_nav/g1_isaac_nav/object_verifier.py -- YOLO-World
    open-vocabulary detector on the RTP stream (UDP 5600)
  - bridge/desktop/object_view.py -- operator window: the same stream (UDP
    5601) with the detector's boxes drawn on it
```

Network: both machines on `ROS_DOMAIN_ID=1`, CycloneDDS pinned to the
`eth1`/`enp3s0` direct-wire interfaces (see `bridge/cyclonedds/`) --
required because both machines also have other network interfaces (home
wifi) that confuse DDS auto-discovery otherwise.

### Why the motion path is UDP, not ROS

The old `bridge/jetson/cmd_vel_passthrough.py` (now deleted) ran an rclpy
node on the Jetson's **ROS 2 Foxy** subscribing to `/cmd_vel` published by
the **Jazzy** desktop. That cross-version DDS link kept dying silently
mid-run (constant `rmw_cyclonedds` `serdata.cpp` deserialization errors; the
subscription stops delivering while the publisher happily keeps sending),
which presented as "the robot randomly stops obeying." The SDK RPC itself
was reliable every single time it was actually called.

The replacement splits the hop in two:

- **`bridge/desktop/cmd_vel_udp_sender.py`** -- the ROS subscription is now
  same-machine, same-ROS-version. Sends the latest target as a small JSON
  datagram to `192.168.123.174:9870`, both immediately on each `/cmd_vel`
  and on a fixed 20 Hz timer (`SEND_PERIOD` 0.05). A target older than
  `CMD_STALE_TIMEOUT` 0.3 s is not re-transmitted -- it sends explicit zeros
  instead, so a dead Nav2 turns into "robot stops", never "robot keeps
  walking on the last command".
- **`bridge/jetson/udp_to_loco.py`** -- no ROS at all, so there is nothing
  left to silently unsubscribe. A 20 Hz control loop (`CONTROL_PERIOD` 0.05)
  calls `SetVelocity`, re-sending an unchanged target every 0.2 s
  (`HEARTBEAT_PERIOD`) and zeroing after 0.5 s without a packet
  (`STALE_TIMEOUT`). `SETVELOCITY_DURATION` is 1.0 s: long enough that the
  heartbeat prevents any mid-walk expiry, short enough that killing the
  process bounds the runaway to roughly one duration at top speed
  (~0.35 m at the current `MAX_VX`; the in-file comment still says ~0.25 m
  from when the ceiling was 0.25 -- the comment is stale, the number here is
  computed from the current constants).
  Limits: `MAX_VX 0.35`, `MAX_VY 0.20`, `MAX_VYAW 0.60`, raised from
  0.25/0.15/0.35 on 2026-08-10 because a 0.25 ceiling left almost no usable
  band above the measured ~0.20 m/s minimum gait.

Two safety behaviours live in `udp_to_loco.py`:

- **FSM watchdog (1 Hz).** The robot can silently drop out of Running Mode
  (observed: 801 -> 706/squat with no command from us), after which every
  `SetVelocity` returns `code=0` and is ignored. The bridge polls
  `GET_FSM_ID` once a second and prints a loud warning the moment it is not
  `801`. **When the robot won't move, read this log line first.**
- **`snap_to_gait_min()`** enforces the "0 or >= `MIN_LIN`" invariant at the
  last hop before the SDK, so it holds no matter which Nav2 controller or
  smoother produced the command. Below `ZERO_EPS` (0.03) it commands a true
  stop; between that and `MIN_LIN` (**0.22**) it scales the `(vx, vy)` vector
  up to 0.22 **and scales `vyaw` by the same factor**, so the commanded path
  curvature (omega/v) is preserved -- speeding up translation alone would
  widen every curve and cut corners. A pure in-place rotation is snapped up
  to `MIN_ANG` (**0.50**). See Known Issues for why 0.50 is a floor and not
  a tuning knob.

## Running it

One command per machine. Both scripts kill stale processes first --
duplicate RViz instances, six leftover `static_transform_publisher`s, and an
old bridge still holding the SDK lease cost a lot of debugging time.

**Jetson** (from the desktop; deploys the current bridge over `scp` first, so
the Jetson can never run a stale copy):
```
scripts/start_jetson.sh
```
It starts the Livox driver and `udp_to_loco.py`, then prints what is running
plus the bridge's startup log -- **check the FSM line reads 801.**

**Robot**: bring it up with the physical remote before/while the bridge runs:
L2+B (Damp) -> L2+UP (Ready) -> feet fully on the ground -> **R2+A (Running
Mode)**. The bridge sends no FSM commands by design. The remote may be left
on afterwards -- it does not interfere (tested 2026-08-10, see Known Issues).

**Desktop**:
```
scripts/start_desktop_nav.sh              # live SLAM + Nav2 (RegulatedPurePursuit)
scripts/start_desktop_nav.sh mppi         # live SLAM + Nav2 (MPPI, untested)
scripts/start_desktop_nav.sh frozen ~/g1_isaac_nav_ws/maps/office   # saved map
```
This starts the chosen Nav2 stack plus `cmd_vel_udp_sender.py`,
`nav_feedback_server`, `room_goal_server` and `click_to_goal.py`, logging
everything to `logs/`.

**Room GUI** (separate on purpose -- it is an operator tool and you want it
to survive stack restarts):
```
scripts/start_room_gui.sh
```

Then in RViz: **Publish Point** tool, single click near the robot on the map
(`click_to_goal.py` derives the goal yaw from the click point and the current
robot pose). A 2D Goal Pose works too.

Stop options at any time: `bridge/desktop/stop.sh` (cancel goal, keep
standing) or `bridge/desktop/estop.sh` (damp).

Useful during a run:
```
ssh unitree@192.168.123.174 "tail -f /tmp/udp_loco.log"   # what the robot is actually commanded
ros2 topic echo /g1_nav/status                            # NAVIGATING / REACHED / BLOCKED_UNREACHABLE
```

Note for future editors: `scripts/start_desktop_nav.sh`,
`scripts/start_room_gui.sh`, `bridge/desktop/stop.sh` and
`src/g1_isaac_nav/scripts/save_map.sh` deliberately do **not** use `set -u`
-- ROS's `setup.bash` reads unset variables (`AMENT_TRACE_SETUP_FILES`) and
would abort the script on its first line. Please don't "fix" that back.

<details>
<summary>Manual commands (fallback if the scripts fail)</summary>

**Jetson** (lidar driver):
```
ssh unitree@192.168.123.174
source /opt/ros/foxy/setup.bash && source ~/cyclonedds_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=~/cyclonedds_eth1.xml
export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH
export ROS_DOMAIN_ID=1
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

**Jetson** (motion bridge -- needs no ROS environment at all):
```
scp bridge/jetson/udp_to_loco.py unitree@192.168.123.174:~/
ssh unitree@192.168.123.174 "export LD_LIBRARY_PATH=/usr/local/lib:\$LD_LIBRARY_PATH; python3 ~/udp_to_loco.py eth1"
```

**Desktop** (mapping + Nav2 + RViz):
```
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$(pwd)/bridge/cyclonedds/cyclonedds_eth1_desktop.xml
export ROS_DOMAIN_ID=1
ros2 launch g1_isaac_nav slam_navigation_real.launch.py
python3 bridge/desktop/cmd_vel_udp_sender.py   # required for any motion
python3 bridge/desktop/click_to_goal.py        # single-click waypoint support
```
</details>

## Navigation tuning (current values)

All from `src/g1_isaac_nav/config/nav2_real.yaml` -- the live config. Read it
rather than trusting a remembered number; these moved several times on
2026-08-10.

| What | Value | Why |
|---|---|---|
| Planner | `nav2_navfn_planner::NavfnPlanner`, `tolerance: 0.5`, `use_astar: false`, `allow_unknown: true` | replaced SmacPlanner2D, see Known Issues |
| Controller | `RegulatedPurePursuitController` @ `controller_frequency: 10.0` | 20 Hz just amplifies odometry noise for a 0.2 m/s walker |
| Cruise speed | `desired_linear_vel: 0.28` | verified walking |
| Speed floors | `min_approach_linear_velocity: 0.22`, `regulated_linear_scaling_min_speed: 0.22` | both above the measured gait dead zone |
| Rotation command | `rotate_to_heading_angular_vel: 0.50` | must be >= the bridge's `MIN_ANG` or turns are ignored |
| Goal tolerance | `xy_goal_tolerance: 0.10`, `yaw_goal_tolerance: 0.175` (10 deg) | tight, at operator request |
| Goal checker | `SimpleGoalChecker`, `stateful: true` | **not** StoppedGoalChecker, see Known Issues |
| Progress checker | `SimpleProgressChecker`, 0.30 m / 30.0 s | with the dead-zone snap in place, "no progress" is a real stall again |
| Collision checking | `use_collision_detection: true`, `max_allowed_time_to_collision_up_to_carrot: 1.2` | re-enabled 2026-08-10 |
| Footprint | `[[0.28,0.30],[0.28,-0.30],[-0.24,-0.30],[-0.24,0.30]]`, padding 0.03 | inscribed ~0.27 m, circumscribed 0.4528 m |
| Inflation (both costmaps) | `inflation_radius: 0.30`, `cost_scaling_factor: 2.5` | just above the inscribed radius; 0.55 walled off indoor passages |
| Global costmap | `plugins: [static_layer, obstacle_layer, inflation_layer]`, `track_unknown_space: false` | obstacle_layer restored 2026-08-10 |
| Local costmap | 10x10 m rolling @ 0.05 m, `plugins: [obstacle_layer, inflation_layer]` | |
| Recoveries | `behavior_plugins: [wait]` only | spin/backup deliberately removed |
| BT | `config/navigate_to_pose_no_spin.xml`, replanning `RateController hz="3.0"` | stock BT minus Spin/BackUp; recovery = clear both costmaps, then `Wait 3.0` |
| Navigators | `[navigate_to_pose]` only | `navigate_through_poses`' stock BT hard-requires the spin server at load time |
| Velocity smoother | `max_velocity: [0.35, 0.20, 0.60]`, `min_velocity: [0.0, -0.20, -0.60]`, `deadband_velocity: [0,0,0]` | vx floor 0.0 because `allow_reversing` is false; deadband left to the bridge snap |

The tolerances are bounded by physics, not by taste: **the robot cannot brake
into a window tighter than about one walking step** (one gait cycle at
~0.22 m/s), and **it cannot settle into a yaw window finer than its rotation
authority allows** (in-place rotation below ~0.5 rad/s is simply not obeyed).
0.10 m / 10 deg is already below one step, so expect the occasional extra
correction step near the goal. Tightening the *tolerance* is safe;
tightening the *command speed* to match is not -- that was tried and broke
in-place rotation entirely.

## Frozen map + MPPI (alternative path, untested on hardware)

Room coordinates are only stable against a saved map (with live SLAM the map
origin is wherever the robot booted), which is the main reason this path
exists:

- `src/g1_isaac_nav/scripts/save_map.sh <base-path>` -- while a mapping
  session runs, serializes the posegraph (`<name>.posegraph` + `<name>.data`,
  what slam_toolbox localization needs) **and** saves an occupancy grid
  (`.pgm`/`.yaml`) for `nav2_map_server`.
- `src/g1_isaac_nav/config/slam_toolbox_localization.yaml` -- slam_toolbox in
  `mode: localization` against the frozen posegraph: scan matching still runs
  and `map->odom` is still published, but the map never changes.
- `src/g1_isaac_nav/launch/navigation_frozen.launch.py` -- FAST-LIO +
  `pointcloud_to_laserscan` + slam_toolbox localization + Nav2 with the MPPI
  params. `map:=` is the base path without extension.
- `src/g1_isaac_nav/config/nav2_real_mppi.yaml` -- MPPI instead of
  RegulatedPurePursuit. Its `VelocityDeadbandCritic`
  (`deadband_velocities: [0.22, 0.0, 0.0]`) makes the controller never
  *produce* a dead-zone forward speed in the first place, rather than
  correcting it at the bridge. The vy deadband is deliberately 0.0 (the
  critic penalizes how deep inside the deadband a velocity sits -- with
  weight 5000 a lateral deadband would become a constant sideways bias); the
  angular deadband is 0.0 so in-place rotation is left to the bridge snap.
  Note the Jazzy spelling `deadband_velocities` (plural); Humble used
  `deadband_velocity`.

**The frozen path now defaults to `nav2_real.yaml`** -- the configuration that
has actually driven the robot -- rather than to the MPPI file. Keeping two
configurations in step by hand is what let the frozen path rot: as of
2026-08-11 it still carried `SmacPlanner2D`, `inflation_radius: 0.55`, a
global costmap with no `obstacle_layer`, and the old narrow scan band, i.e.
every bug fixed on 08-10. All of those are now corrected in both files and
the scan band is shared with `mapping_real.launch.py`.

MPPI remains available and is a better fit for the gait dead zone in
principle, but is opt-in:

```
ros2 launch g1_isaac_nav navigation_frozen.launch.py map:=<path> \
  nav_params_file:=<share>/config/nav2_real_mppi.yaml
```

**Neither MPPI nor the frozen map has ever been run on the robot.** The
configs agree on paper and load cleanly; that is all that has been checked.
Start slow and in open space, and expect to retune.

## Driving this stack from outside

An external high-level decision module gets a JSON-over-TCP API that needs
neither ROS nor a shared DDS domain.

```
python3 bridge/desktop/nav_api.py            # localhost; --host 0.0.0.0 for the LAN
```

| Question it answers | Command | Underlying topic |
|---|---|---|
| what rooms exist | `{"cmd":"list_rooms"}` | `/g1_nav/rooms` |
| where am I, and in which room | `{"cmd":"where"}` | `/g1_nav/current_room` |
| **what can I reach from here, without moving** | `{"cmd":"reachable"}` | `/g1_nav/check_reachable` → `/g1_nav/reachable` |
| go there | `{"cmd":"goto","room":"office","wait":true}` | `/g1_nav/goto_room`, `/g1_nav/status` |
| stop | `{"cmd":"cancel"}` | `/g1_nav/cancel` |
| is this object here, or gone | `{"cmd":"check_object","objects":["pen"]}` | `/g1_perception/check_object` |

Three properties are deliberate, and are the point of the whole interface:

- **Outcomes are distinguished, not collapsed.** `BLOCKED_UNREACHABLE` (the
  planner found no path) is not `BLOCKED_EN_ROUTE` (a path existed but could
  not be followed) is not `FAILED` (our stack broke) is not `CANCELLED`.
  Only the first two say anything about the world. Until 2026-08-11 all of
  these — *including the caller's own cancels* — were reported as
  `BLOCKED_UNREACHABLE`, so a caller reasoning about reachability could draw
  a false conclusion from its own stop command.
- **Reachability can be asked without walking.** `check_reachable` runs Nav2's
  planner alone via `ComputePathToPose` (`use_start: false`) and returns
  reachable/not plus `path_length_m` per candidate — so "none of the places
  that would satisfy this request are reachable" is a query, not something
  discovered by failing at each one in turn.
- **"I could not look" is never reported as "it is not there."** A failed
  query returns `{"ok": false, "error": ...}` with no verdicts; an object
  check with too few frames returns `inconclusive`, never `absent`.

Verified against a mock Nav2 (`test/interface/`, no robot
required); **not yet exercised on hardware** — run
`test/interface/run_tests.sh`.

## Room-name goals

`room_goal_server` gives an external high-level module semantic targets
instead of coordinates, on top of the existing feedback interface:

```
ros2 run g1_isaac_nav room_goal_server
ros2 topic pub -1 /g1_nav/goto_room std_msgs/msg/String "{data: 'room_b'}"
ros2 topic echo /g1_nav/status     # NAVIGATING -> REACHED (or BLOCKED_UNREACHABLE)
```

It looks the name up in `src/g1_isaac_nav/config/rooms.yaml` (re-read
whenever the file's mtime changes, so the GUI's **Save to rooms.yaml** takes
effect without a restart) and republishes it as a `map`-frame `PoseStamped`
on `/g1_nav/goal`, which `nav_feedback_server` already consumes; an unknown
name is reported as `UNKNOWN_ROOM:<name>` on the same `/g1_nav/status`
channel.

Full set of values published on `/g1_nav/status`: `NAVIGATING`, `REACHED`,
`BLOCKED_UNREACHABLE`, `CANCELLED` (in response to `/g1_nav/cancel`) and
`UNKNOWN_ROOM:<name>`. Note that a cancelled goal also produces a trailing
`BLOCKED_UNREACHABLE`, because `nav_feedback_server` maps every non-SUCCEEDED
action result -- ABORTED and CANCELED alike -- onto that one value.

A room entry carries two things of different shape, and mixing them up is
the usual mistake:

```yaml
office:
  x: 1.0            # goal point -- where "go to the office" walks to
  y: 1.0
  yaw: 0.0          # and which way to face on arrival
  polygon:          # region -- which floor area counts as being IN the office
    - [0.0, 0.0]
    - [4.0, 0.0]
    - [4.0, 3.0]
    - [0.0, 3.0]
```

The region drives `/g1_nav/current_room`, i.e. which place an observation is
attributed to; it is never used as a goal. Outlines are preferred over the
`radius` fallback because real rooms are rectangular -- a circle wide enough
to reach the corners of a 4x3 m room also reaches into the corridor, and one
small enough to stay inside misses the corners.

The quickest way to record one is **Draw rectangle in RViz** in the Room
Manager GUI: click two points along one wall, then one point anywhere across
the room. The first two clicks fix both the length and the *angle*, and the
third supplies only the depth -- so rooms at any angle to the map work (the
map's origin is wherever the robot booted, so almost none are axis-aligned),
and the third click does not have to land on a corner, which matters when the
far corner is inside a wall. **Add corner here** remains for odd shapes: walk
the robot to each corner and press once per corner.

Drawing borrows RViz's own Publish Point tool rather than needing a custom
RViz plugin. That tool is shared with `click_to_goal`, so the GUI publishes
`/g1_nav/region_capture` while drawing and `click_to_goal` ignores clicks --
without it, every corner clicked would also walk the robot.

The outline is drawn in RViz as you go, so one that swallows the corridor or
overlaps a neighbour is visible immediately rather than showing up later as
an observation filed under the wrong room. The boundary test lives in
`room_geometry.py`, shared by every consumer so they cannot disagree.

**`rooms.yaml` currently contains PLACEHOLDER coordinates** (`N` at the
origin, `room_b` at `x: -2.0`). Populate it by saving a map, relaunching in
frozen mode, driving the robot to each room centre and pressing **Use robot
pose** in the GUI.

## Object detection (onboard camera)

Three processes, in this order:

```
# 1. Jetson: RealSense colour -> H.264 RTP, teed to UDP 5600 and 5601
scp bridge/jetson/realsense_rgb_stream.py unitree@192.168.123.174:~/
ssh unitree@192.168.123.174 "python3 ~/realsense_rgb_stream.py --client-ip 192.168.123.222"

# 2. Desktop: the detector (reads 5600)
scripts/start_object_verifier.sh

# 3. Desktop: the operator window (reads 5601)
scripts/start_object_view.sh
```

Then ask for whatever you want to find, one name or several separated by
commas:

```
ros2 topic pub -1 /g1_perception/verify_object_request std_msgs/msg/String \
  "{data: 'person, chair, laptop'}"
ros2 topic echo /g1_perception/verify_object_found     # Bool, per frame
ros2 topic echo /g1_perception/verify_object_result    # Detection2DArray
```

Nothing is detected until a request arrives — with no query the detector
holds still rather than burning CPU on classes nobody asked for.

Design points that are not obvious from the code:

- **Two UDP ports, not one.** The streamer tees the *same encoded stream* to
  5600 and 5601 because two local processes cannot both read one unicast UDP
  port: the kernel hands each datagram to a single socket. Running the
  detector and the viewer on the same port made the viewer sit on "waiting
  for video" while the detector ran perfectly.
- **The viewer does not run YOLO.** It subscribes to
  `/g1_perception/verify_object_result`, so what you see on screen is exactly
  what the detector decided — a second inference pass could disagree with the
  first and make debugging meaningless.
- **The stream is 1080p, inference is not.** The operator wants a wide,
  legible picture; YOLO-World on CPU at 1080p does not fit in a frame
  interval. `object_verifier.py` downscales to `INFER_LONG_SIDE` 640 for
  inference and scales the boxes back to full-resolution coordinates, and
  runs at `FPS` 4 rather than the stream's 15 — pulling at stream rate just
  queues work and starves the detector.
- **The detector is pinned to one device** (`device` parameter, default
  `cpu`). `set_classes()` runs a CLIP text encoder that ultralytics leaves
  on the CPU; if the detector is on the GPU, the first `predict()` after any
  class change dies with "Expected all tensors to be on the same device".
  The node re-pins with `.to(device)` after every `set_classes()`.
  Pass `-p device:=cuda:0` to try the GPU.

## Safety

**Supervised operation only** -- but the reason is no longer "nothing avoids
obstacles". As of 2026-08-10 all three mitigations that used to be disabled
are back on, after fixing the root cause that forced them off (self-detection
of the robot's own legs in `/scan`, see Known Issues).

What actually protects the robot right now:

1. **Global costmap `obstacle_layer`** -- `plugins: [static_layer,
   obstacle_layer, inflation_layer]`. The planner routes around live
   obstacles, not just the static SLAM map.
2. **Local costmap `obstacle_layer`** -- unchanged, `plugins:
   [obstacle_layer, inflation_layer]`.
3. **Controller collision checking** -- `use_collision_detection: true` with
   `max_allowed_time_to_collision_up_to_carrot: 1.2`, so the controller
   refuses commands that would collide within 1.2 s of travel.
4. **Inflation on both costmaps** -- `inflation_radius: 0.30`,
   `cost_scaling_factor: 2.5`. That is just above the robot's ~0.27 m
   inscribed radius, so the planner will not route through a gap the robot
   cannot fit. Nav2 warns that 0.30 is under the 0.4528 m circumscribed
   radius; that only means collision checking uses the slower
   full-footprint path, which is fine at these speeds.
5. **Two-level stop** (see Demo above), both from the GUI and from the shell.
6. **Bounded runaway** -- `SETVELOCITY_DURATION` 1.0 s and the desktop
   sender's 0.3 s stale zeroing mean a dead Nav2 or a killed bridge stops
   the robot rather than leaving it walking.

What is still absent, and why a spotter is still the rule:

- **No spin/backup recovery.** `behavior_plugins: [wait]`, and the custom BT
  `config/navigate_to_pose_no_spin.xml` has the Spin and BackUp actions
  removed. On a real humanoid an unprompted in-place spin or backward walk
  reads as "the robot is moving randomly", and BackUp's 0.025 m/s command is
  far below the minimum gait speed anyway, so it did nothing. Recovery is
  limited to clearing both costmaps and a 3 s wait. When the robot is truly
  stuck it will report `BLOCKED_UNREACHABLE` rather than wriggle out.
- **Obstacle avoidance has not been stress-tested.** It was re-enabled and
  goals completed today; it has not been deliberately tested against a
  person stepping into the path.
- **Low obstacles below seat height and anything within `range_min` 0.55 m of
  the pelvis are invisible** to `/scan` by construction.
- **No unsupervised run has been performed.** Keep a person with
  `bridge/desktop/estop.sh` within reach.

E-stop is **latched on both sides**. The desktop sender repeats
`{"estop": true}` with zero velocity on every 20 Hz tick, because a single
UDP datagram can be dropped and an e-stop that depends on one packet arriving
is not an e-stop. The Jetson bridge, on receipt, commands `SetVelocity(0,0,0)`
+ `SetFsmId(1)` (Damp) and then refuses all motion -- it deliberately stops
touching the robot so it doesn't fight an operator re-standing it with the
remote. **Recovery from an e-stop = restart the bridge** (rerun
`scripts/start_jetson.sh` and `scripts/start_desktop_nav.sh`).

Use `stop.sh` / **Stop here** instead whenever the situation is merely "not
what I wanted" -- it leaves the robot standing and immediately reusable, and
recovering from a needless damp costs minutes.

## Known issues / hard-won findings (2026-08-07 and 2026-08-10)

- **`unitree_sdk2py`'s `LocoClient` convenience methods (`Damp()`,
  `StandUp()`, `Squat2StandUp()`, `Move()`...) all silently discard the RPC
  return code.** Call `SetFsmId()`/`SetVelocity()` directly and check the
  code, or failures (including `LEASE_DENIED`) are invisible. And note that
  **`code=0` means "the packet was accepted", not "the robot did it"** --
  only your eyes or `/odom` can confirm motion.
- **FSM ID scheme differs between the Python wrapper and the real
  firmware.** The wrapper's `Start()`/`Squat2StandUp()` use IDs (200/706)
  that don't exist on this robot (`SetFsmId` returns `code=0` but nothing
  happens). The real, working IDs on this G1 (3-DOF waist): `1`=Damp,
  `4`=StandUp, `801`=Running Mode (`501` is Regular Mode for 3-DOF-waist
  robots; `500` is for 1-DOF and is known-jittery). Source:
  `unitree_sdk2/include/.../g1_loco_client.hpp` (C++ SDK, more authoritative
  than the Python wrapper) + roboticsknowledgebase.com/wiki/common-platforms/unitree-g1/.
- **SDK-only FSM transition to Running Mode (801) does not stick** on this
  robot even with correct IDs and code=0 responses -- confirmed via
  `GetFsmId()` staying at 4. The **physical remote's R2+A does work**
  reliably. Root cause not fully identified (checked: lease mode, `ai_sport`
  service status via app -- both fine; ground contact -- robot was fully
  weight-bearing). **Current workaround: bring the robot to Running Mode via
  the physical remote first, then `udp_to_loco.py` (which sends no FSM
  commands, only `SetVelocity`) takes over.**
- **The remote-interference hypothesis is DISPROVED** (tested 2026-08-10,
  `bridge/jetson/remote_interference_test.py`). It used to be the leading
  suspect for "robot ignores commands", on the circumstantial grounds that
  successful SDK motion had all happened while the remote was off. The
  controlled A/B -- identical forward and in-place-rotation trials, once with
  the remote powered on and sticks centred, once fully off -- produced
  **identical behaviour in both arms**. Turning the remote off also does not
  drop the robot out of Running Mode. So: the remote is required for the
  initial stand and R2+A into FSM 801, and after that it can be left on or
  off, whichever is convenient. The real cause of the old "oscillating"
  behaviour was the gait dead zone plus the cross-version DDS link, both
  since fixed.
- **The gait dead zone is higher than first measured: ~0.20 m/s, not
  ~0.15.** Measured 2026-08-10 with the robot standing on the floor,
  commands held 3-5 s each: **0.18 m/s produced no motion at all; 0.20, 0.24
  and 0.28 all walked, and 0.24 held for a full commanded 5 s** without
  stopping early. The 08-07 estimate of ~0.15 came from a session where the
  robot was partly supported by the gantry, which lowered the apparent
  threshold. Every floor in the stack was raised accordingly: the bridge's
  `MIN_LIN` is **0.22** (0.20 plus margin), RPP's
  `min_approach_linear_velocity` and `regulated_linear_scaling_min_speed` are
  both **0.22**, and MPPI's `VelocityDeadbandCritic` is `[0.22, 0.0, 0.0]`.
  **If you see a commanded speed between 0 and 0.22 in the bridge log, that
  is your bug.**
- **Rotation authority is a hardware floor: `MIN_ANG` 0.50 rad/s, and
  lowering it breaks rotation entirely.** Measured: 0.30 rad/s moved the
  robot for only ~1.2 s of a 3 s command; 0.50 rad/s moved ~2 s. An attempt
  to lower `MIN_ANG` to **0.25** -- the idea being to allow finer heading
  correction near the goal -- made the robot **stop responding to in-place
  rotation altogether**: the bridge sat sending `vyaw=-0.25` indefinitely
  while the robot stood still. Fine final heading has to come from the yaw
  *tolerance*, never from a smaller rotation *command*. `nav2_real.yaml`'s
  `rotate_to_heading_angular_vel: 0.50` must stay >= `MIN_ANG` for the same
  reason.
- **`SetVelocity(..., duration=...)` expires** -- a command only holds for
  `duration` seconds unless refreshed. The 0.2 s heartbeat plus a watchdog
  that explicitly zeros on staleness is required; a short duration without a
  heartbeat reads as "robot randomly stops mid-walk."
- **The planner is NavFn, not SmacPlanner2D.** Smac2D treats inflated cells
  as untraversable, and with inflation on, indoor space near any wall or desk
  reads 99-100 -- so it returned "no valid path found" for goals that were
  plainly reachable. Measured during one failure: the robot's own cell cost
  0, the goal cell 99, and the whole second half of the straight line between
  them 99-100. NavFn treats inflation as a cost gradient to prefer avoiding
  rather than a wall, which is what is wanted here: prefer clearance, but go
  through a tight spot instead of refusing to move. The log evidence is
  clean -- across the four SmacPlanner2D runs in `logs/` there are 179 "no
  valid path" lines; across the six NavFn runs there are zero.
- **NavFn can still fail, just not systematically.** In `logs/nav_190601.log`
  a 1.2 m goal produced `GridBased plugin failed to plan from (0.12, 1.93) to
  (-1.11, 2.10): "Failed to create plan with tolerance of: 0.500000"`. If the
  goal cell itself is lethal or inflated beyond the planner's 0.5 m
  tolerance, no planner will save you -- move the goal.
- **Goal checker is `SimpleGoalChecker` (currently xy 0.10, yaw 0.175), NOT
  `StoppedGoalChecker`.** StoppedGoalChecker additionally requires measured
  speed below `trans_stopped_velocity`, but this robot has no reachable speed
  between 0 and its ~0.20 m/s minimum gait -- with every floor in the stack
  at 0.22, reported speed sits at ~0.22 whenever it is moving, so the
  velocity gate could never be satisfied and the robot would orbit the goal
  forever. An `xy` tolerance of 0.06 m was also tried and is physically
  unachievable. The tolerance has moved repeatedly today (0.25 -> 0.10);
  read the config, not this sentence's history.
- **Real MID360 mount is roll=pi (upside-down)** relative to the naive
  URDF-derived static transform -- without this, FAST-LIO's heading is
  offset from the true robot heading and Nav2 walks the robot in a
  consistently *wrong* direction (it still self-localizes fine, just with a
  flipped frame). Current transform in `mapping_real.launch.py`'s
  `lidar_static_tf`: `x -0.00368, y 0.00003, z 0.46018, roll 3.14159265,
  pitch 0.04014257, yaw 0.0`, `base_link -> livox_frame`. There is a copy in
  `navigation_frozen.launch.py` -- keep the two in sync.
- **Self-detection of the robot's own legs is FIXED, and the fix is a range
  cut, not a height cut.** The old `pointcloud_to_laserscan` band was
  `min_height: 0.35 .. max_height: 0.50` -- a thin slice at lidar height,
  chosen to keep the swinging legs out of `/scan`. It worked, but it also
  meant **desks and other low furniture were completely invisible to the
  costmap**, and it did not even fully solve the problem, because live
  `/scan` was still marking the robot's own cell occupied and the planner
  refused to plan ("Start occupied") right after a clear. Frames are
  `base_link` = pelvis, which sits roughly **0.75 m off the floor**, so in
  base_link z: floor ~ -0.75, chair seat ~ -0.30, desk top ~ -0.05, pelvis
  0.00, the lidar itself +0.46. The band in `mapping_real.launch.py` is now
  **`min_height: -0.35`, `max_height: 0.50`** -- seat height up to above the
  lidar, still above the floor so the ground plane is not marked -- and the
  legs are excluded **by range** instead: **`range_min: 0.55`**, outside the
  robot's largest cross-section (~0.45 m) but well inside useful sensing
  distance. Measured result after the change: **~90% of beams valid, nearest
  return ~0.84 m** (i.e. no returns from the robot itself). This is what made
  it possible to turn the global `obstacle_layer` and controller collision
  checking back on. `navigation_frozen.launch.py` carried the old narrow band
  until 2026-08-11 and now shares these values.
- **The Jetson's hardware H.264 encoder emits nothing when fed from
  `appsrc`.** This cost most of a session and presented as "the streamer runs
  and reports frames pushed, but no packets reach the desktop". The pipeline
  reports no error. Isolated by elimination: `videotestsrc +
  nvv4l2h264enc` sends fine, `appsrc + x264enc` sends fine, `appsrc +
  nvv4l2h264enc` silently sends nothing. `realsense_rgb_stream.py` therefore
  **defaults to the software encoder** (`x264enc tune=zerolatency
  speed-preset=ultrafast`), which is cheap enough at this resolution.
  `--hardware-encoder` re-enables it if a future JetPack fixes this.
- **Two processes cannot share one unicast UDP port.** The kernel delivers
  each datagram to exactly one socket unless every listener sets
  `SO_REUSEPORT`, which GStreamer's `udpsrc` does not. With the detector and
  the viewer both on 5600, the viewer sat on "waiting for video" while the
  detector worked. Fixed by teeing in the streamer: one encode, two
  `udpsink`s, ports 5600 and 5601.
- **Duplicate processes break things quietly.** The startup scripts clean up
  every time, but if something behaves strangely, check by hand
  (`pgrep -af rviz2`, `pgrep -af udp_to_loco`).
- **TF extrapolation aborts a goal outright.** Seen once today
  (`logs/nav_185905.log`): FAST-LIO logged `No point, skip this scan!`, the
  `odom -> map` transform went ~2.6 s stale, and RPP aborted with `Unable to
  transform robot pose into global plan's frame`. There is no recovery for
  this in the BT; the goal just fails. Re-sending the goal worked.
- `spark_fast_lio` (`src/spark-fast-lio`, upstream MIT-SPARK) had several
  bugs in its never-before-compiled Livox code path (wrong package name in
  CMake, ROS1 header path, mismatched function names/types) -- fixed here,
  worth upstreaming as a PR.

## Capability status

- [x] SLAM + localization (FAST-LIO + slam_toolbox; frozen-map localization
      mode added but not yet hardware-tested)
- [x] Nav2 waypoint navigation -- first real end-to-end success 2026-08-07;
      re-verified 2026-08-10 with NavFn and obstacle avoidance re-enabled.
      Across the six NavFn runs in `logs/`, **16 goals were issued and 13 reported
"Goal succeeded"**. The three that did not are all worth naming, because none of
them was the robot walking and failing to arrive: one was a SIGKILL during
shutdown (`exit code -9`, the planner and controller processes were killed with
a goal in flight), one a TF extrapolation stall (FAST-LIO logged `No point, skip
this scan!` and `odom -> map` went stale), and one a goal the planner refused to
plan to at all (`GridBased plugin failed to plan ... to (-1.11, 2.10)` -- the
goal cell itself was unplannable). **Of the goals the robot actually set off on,
13 of 13 arrived.**

Do not quote "81%" from this: that figure counted a process kill and a badly
placed goal as walking failures. The honest summary is that point-to-point
navigation to a sent coordinate worked every time it was attempted, on a small
sample, under live SLAM. **Stability across repeated goals is still being
      verified.**
- [x] `NAVIGATING`/`REACHED`/`BLOCKED_UNREACHABLE` feedback
      (`nav_feedback_server.py`), plus room-name goals (`room_goal_server.py`,
      `/g1_nav/goto_room`) and the Room Manager GUI on the same interface --
      `rooms.yaml` still holds placeholder coordinates pending a saved map.
- [x] Obstacle avoidance re-enabled (global + local `obstacle_layer`,
      controller collision detection, inflation on both costmaps) after
      fixing self-detection. Not yet stress-tested against a moving person.
- [x] **Camera streaming to the desktop -- working as of 2026-08-10.**
      `bridge/jetson/realsense_rgb_stream.py`: a colour-only RealSense D435i
      -> H.264 RTP streamer (`appsrc -> x264enc -> rtph264pay pt=96 -> tee ->
      udpsink` on 5600 and 5601), 1920x1080 @ 15 fps by default. Colour-only
      because the older two-branch depth+colour streamer in
      `unitree_g1_vibes` hangs on this robot after `libv4l2: error getting
      capabilities` -- no frames, no packets, no error. The "no packets
      arrive" blocker from earlier in the day was the Jetson's hardware
      encoder, not the network -- see Known Issues.
- [x] Onboard camera object verification -- **hardware-tested end to end on
      2026-08-10** (see the Demo). `object_verifier.py` is a YOLO-World
      open-vocabulary detector (`CONF_THRESHOLD` 0.25, `FPS` 4, inference
      downscaled to 640 on the long side) consuming the RTP stream on UDP
      5600, with a `/g1_perception/verify_object_request` -> `..._result`
      (`vision_msgs/Detection2DArray`) / `..._found` (`std_msgs/Bool`) ROS
      interface; several classes can be requested at once as a
      comma-separated string. `bridge/desktop/object_view.py` renders the
      result. Confirmed detecting `person`, `chair` and `laptop`
      individually, and `person, chair, laptop` together in one pass;
      correctly reported not-found for `bottle` and `monitor`. **Accuracy has
      not been characterized** -- see the caveats under the Demo. Detections
      are 2D image-space only: nothing projects them into the map, so this
      cannot yet answer "where is the chair" in `map` coordinates.
- [ ] Standing up / entering Running Mode via SDK alone (currently needs the
      physical remote as a first step, see Known Issues)

---
*(한국어 버전: [README.ko.md](README.ko.md))*
