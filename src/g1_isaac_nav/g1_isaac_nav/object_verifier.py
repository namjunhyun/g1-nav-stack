#!/usr/bin/env python3
"""Onboard camera object verification.

Receives the G1's RealSense RGB stream (GStreamer RTP, from
bridge/jetson/realsense_rgb_stream.py) and runs an open-vocabulary detector
(YOLO-World, via ultralytics) so a caller can ask for arbitrary object names
("pen", "pencil", ...) without retraining -- COCO-pretrained YOLO does not
include those classes at all.

There are two ways to ask, and they answer different questions.

## Continuous mode -- "what is in front of me right now"

  Subscribe  /g1_perception/verify_object_request  (std_msgs/String)
             object name, or several as "pen, mug, chair"
  Publish    /g1_perception/verify_object_result   (vision_msgs/Detection2DArray)
  Publish    /g1_perception/verify_object_found    (std_msgs/Bool)
             true iff at least one requested class was detected this frame

This is a live view, and it is the wrong tool for concluding that something
is *not* there: a single frame missing the object proves nothing, because the
object may be behind the robot, out of focus, or briefly occluded.

## Checked mode -- "is it here or not, and how sure are you"

  Subscribe  /g1_perception/check_object         (std_msgs/String)
  Publish    /g1_perception/check_object_result  (std_msgs/String, JSON)

A check watches for a fixed dwell time and then reports a verdict with the
evidence behind it. Absence is a decision a caller may act on -- "the pen is
gone, update what that room contains" -- so it has to be earned:

  - `present` requires `min_hits` frames (default 2) containing the class,
    not one. A single frame above threshold is as likely to be a flicker as
    an object; the demo-relevant classes sit near the confidence floor.
  - `absent` requires having actually looked: at least `min_frames` frames
    (default 5) must have been examined. Fewer than that and the verdict is
    `inconclusive`, never `absent`.

The distinction between "absent" and "inconclusive" is the whole point. A
dropped video link produces zero frames, and reporting that as "the object is
not in this room" would have the caller delete a true fact from its map of
the world on the strength of no observation at all.

Query forms on /g1_perception/check_object:
  "pen"                                     one object, default dwell
  "pen, marker"                             several
  {"objects": ["pen"], "dwell": 4.0, "query_id": "q1"}

Answer:
  {"query_id": "q1", "dwell_s": 3.0, "frames": 12, "room": "office",
   "verdict": {"pen": "absent", "marker": "present"},
   "present": ["marker"], "absent": ["pen"], "inconclusive": [],
   "evidence": {"pen":    {"hits": 0, "max_confidence": 0.09},
                "marker": {"hits": 7, "max_confidence": 0.62}}}

`room` is whatever /g1_nav/current_room said when the check finished, so an
observation can be attributed to a place. It is empty if the robot was not
inside any known room, in which case a caller should not attribute the
observation to one.
"""
import json
import math
import threading
import time

import cv2

import gi
import tf2_ros
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose

gi.require_version("Gst", "1.0")
gi.require_version("GstApp", "1.0")
from gi.repository import Gst  # noqa: E402

from ultralytics import YOLO  # noqa: E402
import socket
import struct

RGB_PORT = 5600
# Inference rate, deliberately below the stream's frame rate: YOLO-World on
# CPU at 1080p takes far longer than a frame interval, so pulling at stream
# rate just queues up work and starves the detector. 4 Hz is plenty for
# "is the object there?".
# Match the camera. The stream is 10 fps (the most USB 2.0 carries at
# 1280x720 with depth alongside), and inference at 640 on this GPU is
# well under 100 ms, so pulling slower than the camera only threw frames
# away -- and a check that samples 4 frames a second needs 2.5 s to
# gather what it could have had in one.
FPS = 10
CONF_THRESHOLD = 0.25
# Longest side fed to the detector. The stream is 1080p for the operator's
# view; downscaling here keeps CPU inference tractable without changing what
# the viewer shows. Boxes are scaled back to full-resolution coordinates.
INFER_LONG_SIDE = 640

DEFAULT_DWELL_S = 3.0
DEFAULT_MIN_HITS = 2      # frames containing the class before calling it present
DEFAULT_MIN_FRAMES = 5    # frames examined before absence may be claimed
# Extra wall-clock allowance on top of the dwell, after which a check gives up
# and reports whatever it has. Without it a check whose video never arrives
# would wait forever, since the dwell only advances while frames are seen.
STALL_GRACE_S = 5.0
# Seconds without a decoded frame, while something is being looked for, before
# the receiving pipeline is rebuilt. The camera dropped out three times in one
# session; each time the streamer came back on its own but this node did not,
# because a GStreamer pipeline that loses its RTP source does not recover when
# the source returns -- it sits in PLAYING and yields nothing. The process
# stays alive, so systemd cannot help either. Long enough not to fire on a
# brief hiccup, short enough that a trial is not lost.
STREAM_STALL_S = 8.0
# Colour horizontal field of view, read off the camera rather than a spec
# sheet: 2*atan(width / 2*fx) from the intrinsics of the profile actually
# streamed (1280x720), measured 2026-09-05.
#
#   D455  (on the head now)  fx=644.1  ->  89.6 deg
#   D435i (what this used to be)         ->  69 deg
#
# So one dwell from a standing start examines about 90/360 = 25% of the room
# around the robot, not 19%. The number is not cosmetic: it is added to the
# swept yaw to decide whether a "not there" verdict may be scoped to the room
# or only to what was looked at (see _maybe_finish_check). Left at 69 with a
# D455 fitted, the robot would under-claim its coverage and refuse conclusions
# it had actually earned.
#
# Swapping the camera again means re-reading this. To measure:
#   python3 -c "import pyrealsense2 as rs, math; ..."  (see docs/zones/README.md)
CAMERA_HFOV_DEG = 89.6

# ---------------------------------------------------------------- depth gate
#
# The four zones are one open room with no walls between them. Measured
# 2026-09-05, standing on each zone's goal point and facing its yaw, two or
# three of the other three zones fall inside the 89.6 deg field of view, the
# nearest at 1.9 m. Detections carry no position, and a verdict is filed under
# whichever room /g1_nav/current_room named -- so without a distance, a chair
# standing in zone B is recorded as "chair in zone A" because that is where the
# robot happened to be. Every inventory in the trial specs would be false, and
# nothing would look wrong.
#
# So the Jetson sends a coarse depth grid on UDP 5602 and a detection is kept
# only if the thing it found is closer than MAX_OBJECT_DISTANCE_M. Each zone's
# goal point is 1.0-1.55 m from its own boundary and >= 1.9 m from anything in
# a neighbouring zone, so the two do not overlap.
# Percentile of the valid depths inside a detection's box that counts as its
# distance. Low, because the answer wanted is the front surface; not the
# minimum, because one speckle would then set it.
DEPTH_BOX_PERCENTILE = 25
DEPTH_PORT = 5602
DEPTH_MAGIC = b"G1DG"        # counter, gw, gh, grid
DEPTH_MAGIC_V2 = b"G1D2"     # ...plus fx, fy, ppx, ppy of the colour stream
# 4.0 m, raised from 1.5 on 2026-09-07 -- because 1.5 was not filtering
# distant detections, it was filtering out nearly ALL of them.
#
# A level camera cannot see what is near its own feet. At 1.30 m with pitch 0,
# an object only enters the frame beyond
#
#     d_min = (camera height - object height) * fy / (image height - ppy)
#
# which for the real intrinsics (fy 643.58, ppy 375.62) is:
#
#     object 0.30 m -> 1.87 m      object 0.60 m -> 1.31 m
#     object 0.45 m -> 1.59 m      object 0.90 m -> 0.75 m
#
# Against a 1.5 m gate that leaves a usable window 19 cm wide for a 0.6 m
# object and NOTHING at all below 0.45 m. Measured on the robot the same day:
# two checks in a row rejected 70 and 104 detections as too far while keeping
# none, and the node looked blind rather than misconfigured.
#
# Raising it is safe because the gate is no longer what decides which zone an
# object is in -- object_map_projector back-projects the pixel and its depth
# into map coordinates and asks rooms.yaml which polygon contains the point.
# That is a real answer; a radius never was. What the gate still does is
# reject depth outliers and things outside the working area, and 4.0 m covers
# the whole 5.8 x 4.5 m zoned floor without reaching past it.
#
# The cost of the longer range is projection error, which grows with distance:
# the D455's depth is spec'd within about 2% (8 cm at 4 m), and any unmeasured
# mount angle scales with range too. That is fine against zones metres across,
# and it is the reason camera_mount.yaml has to be measured before an
# attribution near a boundary is trusted.
#
# (An earlier note here argued for 1.5 m from a foreign-floor sweep. That
# sweep was right about contamination and silent about visibility, which is
# the larger of the two effects by an order of magnitude.)
# How far a detection may be and still count as "in the room the robot is
# standing in". Derived from the room polygons, not guessed (2026-09-12):
#
#   a robot at a zone's goal point must see 2.20 m to cover its own widest
#   room (C); the tightest goal-point-to-boundary margin is 0.54 m (C again).
#   Projection error was measured at 29 cm at 1.4 m with pitch assumed zero,
#   and since the range comes from the depth sensor the error grows roughly
#   in proportion to it -- about 46 cm at 2.2 m, still inside 0.54 m.
#
# 2.5 m therefore sees every object in the robot's own room and cannot reach
# far enough for the error to push a neighbouring room's object across a
# boundary. At the old 4.0 m it could: about 83 cm of error against margins
# of 0.54 to 0.79 m, so a chair in C could be recorded as being in D, and the
# module would be handed an inventory that is simply wrong.
#
# This is also why the camera mount pitch is NOT calibrated. The camera is not
# rigidly fixed, so a one-off fit would be stale the moment it moved -- and
# writing `measured: true` would stop downstream marking objects provisional,
# making a wrong number worse than an honest assumption. Bounding the range
# bounds the error instead, and costs nothing the trials need.
MAX_OBJECT_DISTANCE_M = 2.5
# A grid older than this says nothing about the current scene.
DEPTH_STALE_S = 3.0


class DepthGrid:
    """Latest coarse depth grid from the Jetson, in millimetres.

    A background thread owns the socket; readers take the most recent grid.
    No history: a stale reading is worse than none, because it is indexed under
    a room the robot may already have left.
    """

    def __init__(self, port=DEPTH_PORT):
        self._lock = threading.Lock()
        self._grid = None          # numpy uint16, shape (gh, gw)
        self._intr = None          # (fx, fy, ppx, ppy) of the colour stream
        self._stamp = 0.0
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("0.0.0.0", port))
        self._sock.settimeout(1.0)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            try:
                data, _ = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                return
            if len(data) < 12:
                continue
            magic = data[:4]
            if magic == DEPTH_MAGIC_V2:
                if len(data) < 28:
                    continue
                _, gw, gh, fx, fy, ppx, ppy = struct.unpack("<IHHffff", data[4:28])
                body, intr = data[28:], (fx, fy, ppx, ppy)
            elif magic == DEPTH_MAGIC:
                _, gw, gh = struct.unpack("<IHH", data[4:12])
                body, intr = data[12:], None
            else:
                continue
            if len(body) != gw * gh * 2:
                continue
            grid = np.frombuffer(body, dtype="<u2").reshape(gh, gw)
            with self._lock:
                self._grid = grid
                self._intr = intr
                self._stamp = time.monotonic()

    def available(self):
        with self._lock:
            return self._grid is not None and (time.monotonic() - self._stamp) < DEPTH_STALE_S

    def intrinsics(self):
        """(fx, fy, ppx, ppy), or None if the sender is the older format.

        Needed to turn a pixel into a ray. Comes from the camera itself so it
        cannot disagree with the one plugged in.
        """
        with self._lock:
            if self._grid is None or (time.monotonic() - self._stamp) >= DEPTH_STALE_S:
                return None
            return self._intr

    def distance_m(self, u, v, window=1, box=None):
        """Metres to the object, or None if not measurable.

        `box` is the detection's bounding box in normalised image coordinates,
        (u1, v1, u2, v2). Give it whenever there is one.

        Without a box this samples a small window at (u, v) and takes the
        median, which is right for "how far is this pixel" and WRONG for "how
        far is this object". Measured on the robot 2026-09-07, against a chair
        whose true range was known from a click on its lidar return:

            true 2.24 m -> reported 2.43 m   (+0.19)
            true 0.81 m -> reported 1.25 m   (+0.45)

        always over-reading, and worse the closer it got. A chair is mostly
        holes -- gaps between seat and back, between the legs -- so a window at
        the box centre straddles the chair and the floor or wall behind it, and
        the median picks whichever fills more cells. Nearer means a bigger box
        and more background inside it, which is why the error grew.

        No mount parameter can absorb a range error shaped like that, and the
        calibrator tried: it fitted the camera 25 cm BEHIND the pelvis and
        tilted 17 degrees UP, at 13 cm RMS.

        With a box, the distance is a low percentile of the valid depths inside
        it. The front surface of the thing is what "how far away is it" means,
        and a percentile rather than the minimum keeps one stray near cell --
        a depth speckle, a passing edge -- from deciding the answer.
        """
        with self._lock:
            grid = self._grid
            age = time.monotonic() - self._stamp
        if grid is None or age >= DEPTH_STALE_S:
            return None
        gh, gw = grid.shape

        if box is not None:
            u1, v1, u2, v2 = box
            x1 = min(gw - 1, max(0, int(min(u1, u2) * gw)))
            x2 = min(gw,     max(1, int(math.ceil(max(u1, u2) * gw))))
            y1 = min(gh - 1, max(0, int(min(v1, v2) * gh)))
            y2 = min(gh,     max(1, int(math.ceil(max(v1, v2) * gh))))
            cell = grid[y1:max(y1 + 1, y2), x1:max(x1 + 1, x2)]
            valid = cell[cell > 0]
            # A box only a cell or two across carries no distribution to take a
            # percentile of; fall through to the window instead of reading
            # noise as a surface.
            if valid.size >= 6:
                return float(np.percentile(valid, DEPTH_BOX_PERCENTILE)) / 1000.0

        cx = min(gw - 1, max(0, int(u * gw)))
        cy = min(gh - 1, max(0, int(v * gh)))
        cell = grid[max(0, cy - window):cy + window + 1,
                    max(0, cx - window):cx + window + 1]
        valid = cell[cell > 0]
        if valid.size == 0:
            return None
        return float(np.median(valid)) / 1000.0


def build_rgb_sink():
    pipeline = Gst.parse_launch(
        f"udpsrc port={RGB_PORT} caps=application/x-rtp,media=video,encoding-name=H264,payload=96 ! "
        "rtph264depay ! avdec_h264 ! videoconvert ! video/x-raw,format=BGR ! "
        # max-buffers is not optional here. `drop=true` means "discard when the
        # queue is full", and without a bound the queue is never full: the
        # stream pushes 15 fps while this node pulls at FPS (4), so the surplus
        # accumulates. At 1080p that is 6.2 MB a frame and about 68 MB/s, which
        # reached 11.9 GB and was OOM-killed after roughly three minutes --
        # long enough to look healthy in a short test and to die mid-trial.
        # Invisible at the old 640x480 because it accumulated eight times
        # slower. Keep it at 1: this node wants the newest frame, not a
        # backlog, and a stale frame would be judged as if it were current.
        "appsink name=sink emit-signals=true sync=false drop=true max-buffers=1"
    )
    sink = pipeline.get_by_name("sink")
    return sink, pipeline


class ObjectVerifier(Node):
    def __init__(self):
        super().__init__("object_verifier")
        self.declare_parameter("model", "yolov8s-world.pt")
        model_name = self.get_parameter("model").get_parameter_value().string_value

        # 0 disables the gate, for a space where the zones really are separate
        # rooms and anything the camera sees is in the room the robot is in.
        self.declare_parameter("max_object_distance_m", MAX_OBJECT_DISTANCE_M)
        self.max_distance = float(
            self.get_parameter("max_object_distance_m").get_parameter_value().double_value)
        self.depth = DepthGrid()
        self._depth_warned = False
        self._rejected_far = 0
        self._rejected_unknown = 0

        # How often to pull and infer. A constant was wrong: the source rate
        # is a deployment fact, not a property of this node. The streamer
        # pushes 15 fps at 1280x720, and a node polling at 10 both throws
        # frames away and -- because the pull waits 0.9 of ITS OWN interval --
        # sizes that wait off the wrong number.
        self.declare_parameter("infer_hz", float(FPS))
        self.infer_hz = max(1.0, float(self.get_parameter("infer_hz").value))

        self.declare_parameter("device", "cpu")
        device = self.get_parameter("device").get_parameter_value().string_value

        self.get_logger().info(f"Loading {model_name} on {device} ...")
        self.model = YOLO(model_name)
        # Pin to one device. YOLO-World's set_classes() runs a CLIP text
        # encoder that ultralytics leaves on the CPU while the detector may
        # already be on the GPU; mixing the two raises "Expected all tensors
        # to be on the same device" at the first predict() after a class
        # change. CPU by default. Pass -p device:=cuda:0 to try GPU.
        self.model.to(device)
        self.device = device
        self._active_classes = None    # what set_classes() was last given
        self.get_logger().info("Model loaded.")

        self.lock = threading.Lock()
        self.current_query = None      # continuous-mode class list
        self.check = None              # active check, see _start_check
        self.current_room = ""

        # Used only to work out how much of the room a check actually saw.
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.bearing_pub = self.create_publisher(
            String, "/g1_perception/object_bearings", 10)
        self.result_pub = self.create_publisher(
            Detection2DArray, "/g1_perception/verify_object_result", 10)
        self.found_pub = self.create_publisher(
            Bool, "/g1_perception/verify_object_found", 10)
        self.check_pub = self.create_publisher(
            String, "/g1_perception/check_object_result", 10)
        self.create_subscription(
            String, "/g1_perception/verify_object_request", self.on_request, 10)
        self.create_subscription(
            String, "/g1_perception/check_object", self.on_check, 10)
        self.create_subscription(
            String, "/g1_nav/current_room", self.on_current_room, 10)

        Gst.init(None)
        self.sink, self.pipeline = build_rgb_sink()
        self.pipeline.set_state(Gst.State.PLAYING)
        self.last_frame_at = time.monotonic()
        self.last_grab_ros = self.get_clock().now().nanoseconds / 1e9
        self.stream_restarts = 0
        # Rate, wait and inference cost, every ten seconds. "The camera is
        # frozen" has been reported three times in this project and each time
        # the question was which of the three had stalled -- the stream, the
        # pull, or the detector. One line answers it.
        self._wait_ms, self._infer_ms, self._ticks = [], [], 0
        self._stats_at = time.monotonic()
        self.create_timer(1.0 / self.infer_hz, self.on_frame_tick)
        self.create_timer(10.0, self._log_rate)
        self.create_timer(2.0, self.check_stream)
        self.get_logger().info(
            "object_verifier ready. Continuous: publish a name on "
            "/g1_perception/verify_object_request. Checked: publish on "
            "/g1_perception/check_object, answer on "
            "/g1_perception/check_object_result.")

    # --------------------------------------------------------------- requests

    def on_current_room(self, msg: String):
        with self.lock:
            self.current_room = msg.data

    def robot_yaw_deg(self):
        """Heading in the map frame, or None if TF isn't up."""
        try:
            tf = self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return None
        q = tf.transform.rotation
        return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                       1.0 - 2.0 * (q.y * q.y + q.z * q.z)))

    def _ensure_classes(self, names):
        """Point the detector at `names`, skipping the work if already there.

        set_classes() runs the CLIP text encoder, which is far too expensive
        to repeat every frame -- so only call it on an actual change.
        """
        if names == self._active_classes:
            return
        self.model.set_classes(names)
        # set_classes swaps in CLIP-derived weights that land on the CPU;
        # move the whole model back so detector and text embeddings agree.
        self.model.to(self.device)
        self._active_classes = list(names)

    def on_request(self, msg: String):
        """Continuous mode: one object name, or several separated by commas."""
        names = [n.strip() for n in msg.data.split(",") if n.strip()]
        if not names:
            return
        with self.lock:
            self.current_query = names
        self.get_logger().info(f"Now searching for: {names}")

    def on_check(self, msg: String):
        try:
            objects, dwell, min_hits, min_frames, query_id = self._parse_check(msg.data)
        except Exception as e:
            self.check_pub.publish(String(data=json.dumps(
                {"ok": False, "error": "bad_query", "detail": str(e)})))
            return
        if not objects:
            self.check_pub.publish(String(data=json.dumps(
                {"ok": False, "error": "bad_query", "detail": "no objects named"})))
            return

        with self.lock:
            if self.check is not None:
                self.check_pub.publish(String(data=json.dumps(
                    {"query_id": query_id, "ok": False, "error": "check_in_progress",
                     "detail": "another check is still running"})))
                return
            self.check = {
                "objects": objects,
                "query_id": query_id,
                "dwell": dwell,
                "min_hits": min_hits,
                "min_frames": min_frames,
                # The dwell measures time spent *looking*, so it does not
                # start until a frame has actually been examined. Asking for
                # a class the detector has not seen before costs a CLIP text
                # encode first, and the demo always asks about a new object
                # the moment the robot arrives -- charging that startup to
                # the dwell left barely one frame of a five-second watch.
                "deadline": None,
                # ...but a dead video link would then never finish, so cap
                # the whole thing in wall-clock time as well.
                "hard_deadline": time.monotonic() + dwell + STALL_GRACE_S,
                "frames": 0,
                "hits": {o: 0 for o in objects},
                "max_conf": {o: 0.0 for o in objects},
                # How much the robot turned while looking. A caller that
                # rotates the robot during the check legitimately covers more
                # of the room, and the verdict's scope should reflect that
                # instead of being fixed at one camera's worth.
                "yaw_seen": [],
                # Snapshot of the node-lifetime reject counters, so the check
                # can report what IT dropped rather than everything since boot.
                "rejected_far0": self._rejected_far,
                "rejected_unknown0": self._rejected_unknown,
                "rejected_far": 0,
                "rejected_unknown": 0,
            }
        self.get_logger().info(f"check started: {objects} for {dwell:.1f}s")

    @staticmethod
    def _parse_check(text):
        text = text.strip()
        if text.startswith("{"):
            obj = json.loads(text)
            names = obj.get("objects", obj.get("object", []))
            if isinstance(names, str):
                names = [n.strip() for n in names.split(",") if n.strip()]
            return (list(names),
                    float(obj.get("dwell", DEFAULT_DWELL_S)),
                    int(obj.get("min_hits", DEFAULT_MIN_HITS)),
                    int(obj.get("min_frames", DEFAULT_MIN_FRAMES)),
                    obj.get("query_id"))
        names = [n.strip() for n in text.split(",") if n.strip()]
        return names, DEFAULT_DWELL_S, DEFAULT_MIN_HITS, DEFAULT_MIN_FRAMES, None

    # ------------------------------------------------------------------ frames

    def check_stream(self):
        """Rebuild the receiving pipeline if frames have stopped arriving.

        Only while something is actually being looked for: with no query this
        node deliberately pulls nothing, and restarting on that would be a
        restart loop over an idle camera.
        """
        with self.lock:
            wanted = self.current_query or self.check
        if not wanted:
            self.last_frame_at = time.monotonic()
            return
        idle = time.monotonic() - self.last_frame_at
        if idle < STREAM_STALL_S:
            return
        self.stream_restarts += 1
        self.get_logger().warning(
            f"no frames for {idle:.0f}s -- rebuilding the receiver "
            f"(restart #{self.stream_restarts}). The stream probably dropped "
            "and came back; this pipeline does not reconnect on its own.")
        try:
            self.pipeline.set_state(Gst.State.NULL)
        except Exception:
            pass
        self.sink, self.pipeline = build_rgb_sink()
        self.pipeline.set_state(Gst.State.PLAYING)
        self.last_frame_at = time.monotonic()

    def _grab_frame(self):
        # Wait briefly rather than returning empty-handed. With a timeout of 0
        # this asks "is a frame sitting here right now", and at 10 Hz polling
        # against a 10 fps stream the poll and the frame drift past each other:
        # measured 2.75 frames a second reaching the detector out of the 10
        # arriving, with inference costing 7 ms and therefore blameless
        # (2026-09-08). Waiting most of one frame interval turns that into
        # nearly all of them.
        #
        # Not longer than one interval: a tick that blocks past the next frame
        # holds the executor and delays requests for no gain, since the frame
        # it eventually gets is the one the next tick would have had.
        t_wait = time.monotonic()
        sample = self.sink.emit("try-pull-sample", int(0.9e9 / self.infer_hz))
        self._wait_ms.append((time.monotonic() - t_wait) * 1000.0)
        if not sample:
            return None, 1.0
        self.last_frame_at = time.monotonic()
        # When this frame was taken, as near as this side can tell. The stamp
        # used to be written at PUBLISH time, after inference, so the
        # projector had no way to know the picture was older than the pose it
        # was about to pair it with. It has to be set HERE, on every grab: an
        # earlier attempt set it once in __init__ and every detection for ten
        # minutes carried the same stamp (2026-09-09).
        self.last_grab_ros = self.get_clock().now().nanoseconds / 1e9
        buf = sample.get_buffer()
        # Read the frame size from the sample's caps rather than assuming it:
        # the streamer's resolution is a launch option, and a mismatch here
        # would reshape garbage (or throw) instead of failing loudly.
        caps = sample.get_caps().get_structure(0)
        w, h = caps.get_value("width"), caps.get_value("height")
        frame = np.frombuffer(buf.extract_dup(0, buf.get_size()), dtype=np.uint8)
        if frame.size < w * h * 3:
            return None, 1.0
        frame = frame[: w * h * 3].reshape((h, w, 3))

        scale = 1.0
        if max(w, h) > INFER_LONG_SIDE:
            scale = INFER_LONG_SIDE / max(w, h)
            frame_small = cv2.resize(frame, (int(w * scale), int(h * scale)))
        else:
            frame_small = frame
        return frame_small, scale

    def _log_rate(self):
        now = time.monotonic()
        dt = now - self._stats_at
        if dt <= 0:
            return
        mean = lambda xs: sum(xs) / len(xs) if xs else 0.0
        self.get_logger().info(
            f"detector {self._ticks / dt:.1f} fps  "
            f"(cap {self.infer_hz:.0f})  grab wait {mean(self._wait_ms):.0f} ms  "
            f"inference {mean(self._infer_ms):.0f} ms  on {self.device}")
        self._wait_ms, self._infer_ms, self._ticks = [], [], 0
        self._stats_at = now

    def on_frame_tick(self):
        with self.lock:
            check = self.check
            query = self.current_query
        # A running check owns the detector: its classes are what we look for,
        # and continuous mode resumes when it finishes.
        classes = check["objects"] if check else query
        if not classes:
            return

        frame, scale = self._grab_frame()
        if frame is None:
            if check:
                self._maybe_finish_check()
            return

        # With the gate on and no grid arriving, distance_m() returns None for
        # everything and every detection is dropped -- the detector looks
        # blind rather than broken. Say it out loud, once a minute, naming the
        # two ways out.
        if self.max_distance > 0.0 and not self.depth.available():
            now = time.monotonic()
            if now - getattr(self, "_depth_warn_at", 0.0) > 60.0:
                self._depth_warn_at = now
                self.get_logger().error(
                    f"no depth grid on UDP {DEPTH_PORT} -- every detection is "
                    f"being dropped as unmeasurable. Start the Jetson streamer "
                    f"without --no-depth, or set max_object_distance_m:=0.0 to "
                    f"disable the distance gate (region attribution then becomes "
                    f"unreliable in an open-plan space).")

        self._ensure_classes(classes)
        t_inf = time.monotonic()
        results = self.model.predict(frame, conf=CONF_THRESHOLD, verbose=False,
                                     device=self.device)[0]
        self._infer_ms.append((time.monotonic() - t_inf) * 1000.0)
        self._ticks += 1

        det_array = Detection2DArray()
        det_array.header.stamp = self.get_clock().now().to_msg()
        det_array.header.frame_id = "camera_color_optical_frame"

        found = False
        seen_this_frame = set()
        bearings = []
        fh_full, fw_full = frame.shape[:2]
        if scale != 1.0:
            fw_full, fh_full = fw_full / scale, fh_full / scale
        for box in results.boxes:
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            if scale != 1.0:                      # back to full-res coords
                x1, y1, x2, y2 = (v / scale for v in (x1, y1, x2, y2))
            conf = float(box.conf[0])

            cx = (x1 + x2) / 2.0
            cy = (y1 + y2) / 2.0

            # Is this thing in the room the robot is standing in, or in the
            # next zone across the open floor? Without an answer the detection
            # is filed under the wrong region -- see the note by DEPTH_PORT.
            dist_m = None
            if self.max_distance > 0.0:
                fh, fw = fh_full, fw_full
                dist = self.depth.distance_m(
                    cx / fw, cy / fh,
                    box=(x1 / fw, y1 / fh, x2 / fw, y2 / fh))
                dist_m = dist
                if dist is None:
                    # Unmeasurable distance is not evidence of nearness. A
                    # detection kept here would corrupt an inventory; one
                    # dropped here shows up as a perception miss, which the
                    # protocol scores separately. Dropping is the recoverable
                    # error, so drop -- but count it, never silently.
                    self._rejected_unknown += 1
                    continue
                if dist > self.max_distance:
                    self._rejected_far += 1
                    continue

            det = Detection2D()
            det.bbox.center.position.x = cx
            det.bbox.center.position.y = cy
            det.bbox.size_x = x2 - x1
            det.bbox.size_y = y2 - y1

            cls_idx = int(box.cls[0]) if box.cls is not None else 0
            label = classes[cls_idx] if cls_idx < len(classes) else str(cls_idx)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = label
            hyp.hypothesis.score = conf
            det.results.append(hyp)
            det_array.detections.append(det)
            found = True                      # survived the distance gate
            if dist_m is not None:
                bearings.append({"class": label, "confidence": round(conf, 3),
                                 "u": round(cx, 1), "v": round(cy, 1),
                                 "distance_m": round(dist_m, 3),
                                 "box_w": round(x2 - x1, 1),
                                 "box_h": round(y2 - y1, 1)})

            if check is not None:
                seen_this_frame.add(label)
                if conf > check["max_conf"].get(label, 0.0):
                    check["max_conf"][label] = conf

        # Detections with the distance already looked up, for
        # object_map_projector. It cannot read the depth grid itself: the grid
        # arrives on one unicast UDP port and the kernel gives each datagram to
        # exactly one socket, so a second reader would starve this one. The
        # camera parameters ride along for the same reason they ride in the
        # datagram -- so nothing downstream has to be told them separately.
        if bearings:
            self.bearing_pub.publish(String(data=json.dumps({
                "stamp": getattr(self, "last_grab_ros",
                                 self.get_clock().now().nanoseconds / 1e9),
                "frame_id": det_array.header.frame_id,
                "width": int(fw_full), "height": int(fh_full),
                "intrinsics": self.depth.intrinsics(),
                "robot_room": self.current_room,
                "objects": bearings,
            })))

        self.result_pub.publish(det_array)
        self.found_pub.publish(Bool(data=found))

        if check is not None:
            check["frames"] += 1
            check["rejected_far"] = self._rejected_far - check["rejected_far0"]
            check["rejected_unknown"] = self._rejected_unknown - check["rejected_unknown0"]
            if check["deadline"] is None:      # first frame actually examined
                check["deadline"] = time.monotonic() + check["dwell"]
            yaw = self.robot_yaw_deg()
            if yaw is not None:
                check["yaw_seen"].append(yaw)
            for label in seen_this_frame:
                if label in check["hits"]:
                    check["hits"][label] += 1
            self._maybe_finish_check()

    # ------------------------------------------------------------- check verdict

    def _maybe_finish_check(self):
        with self.lock:
            check = self.check
            if check is None:
                return
            now = time.monotonic()
            watched_long_enough = (check["deadline"] is not None
                                   and now >= check["deadline"])
            if not watched_long_enough and now < check["hard_deadline"]:
                return
            timed_out = not watched_long_enough
            self.check = None
            room = self.current_room

        verdict, present, absent, inconclusive = {}, [], [], []
        looked_enough = check["frames"] >= check["min_frames"]
        for name in check["objects"]:
            hits = check["hits"][name]
            if hits >= check["min_hits"]:
                verdict[name] = "present"
                present.append(name)
            elif looked_enough:
                verdict[name] = "absent"
                absent.append(name)
            else:
                verdict[name] = "inconclusive"
                inconclusive.append(name)

        # How much of the surroundings this check actually examined. Turning
        # while looking widens it; standing still gives one camera's worth.
        yaws = check["yaw_seen"]
        if yaws:
            swept = max(yaws) - min(yaws)
            # Unwrap a sweep that crossed +/-180.
            if swept > 180.0:
                shifted = [y % 360.0 for y in yaws]
                swept = min(swept, max(shifted) - min(shifted))
            coverage = min(360.0, abs(swept) + CAMERA_HFOV_DEG)
        else:
            coverage = CAMERA_HFOV_DEG
        # "absent" means absent from what was looked at. Only a full turn
        # earns the right to call it absent from the room -- the camera sees
        # ~90 of 360 degrees, so a verdict from a standing start says nothing
        # about the 75% of the room behind the robot. Reporting that as
        # "not in the office" is exactly the false conclusion an external
        # module would act on.
        scope = "room" if coverage >= 359.0 else "view"

        payload = {
            "query_id": check["query_id"],
            "ok": True,
            "dwell_s": check["dwell"],
            "frames": check["frames"],
            "min_hits": check["min_hits"],
            "min_frames": check["min_frames"],
            "room": room,
            "scope": scope,
            "coverage_deg": round(coverage, 1),
            "verdict": verdict,
            "present": present,
            "absent": absent,
            "inconclusive": inconclusive,
            "evidence": {
                name: {"hits": check["hits"][name],
                       "max_confidence": round(check["max_conf"][name], 3)}
                for name in check["objects"]
            },
            "stamp": self.get_clock().now().nanoseconds / 1e9,
        }

        # What the distance gate did during this check. A caller reading
        # "absent" is entitled to know whether the detector saw nothing or saw
        # things and threw them away, and which of the two reasons applied.
        if self.max_distance > 0.0:
            payload["distance_gate"] = {
                "max_m": self.max_distance,
                "depth_available": self.depth.available(),
                "rejected_too_far": check["rejected_far"],
                "rejected_unmeasurable": check["rejected_unknown"],
            }
            if not self.depth.available():
                payload["distance_gate"]["note"] = (
                    "no depth grid arrived, so every detection was dropped as "
                    "unmeasurable -- this verdict is not evidence about the room")
        if timed_out:
            payload["timed_out"] = True
        if absent and scope == "view":
            payload["scope_note"] = (
                f"'absent' here means absent from the {coverage:.0f} deg the "
                f"robot looked at, not from room '{room or 'unknown'}'. Turn "
                "the robot and check again to widen it.")
        if not looked_enough:
            payload["note"] = (
                f"only {check['frames']} frames examined (min {check['min_frames']}); "
                "absence cannot be concluded -- check the video link")
        self.check_pub.publish(String(data=json.dumps(payload)))
        self.get_logger().info(
            f"check done: {verdict} over {check['frames']} frames in room '{room}'")


def main(args=None):
    rclpy.init(args=args)
    node = ObjectVerifier()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pipeline.set_state(Gst.State.NULL)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
