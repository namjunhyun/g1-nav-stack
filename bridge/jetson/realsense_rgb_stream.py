#!/usr/bin/env python3
"""Jetson: stream the RealSense D435i colour image to the desktop as H.264 RTP.

Feeds object_verifier.py on the desktop (UDP 5600, payload type 96).

Also sends a small DEPTH GRID on UDP 5602, which object_verifier uses to throw
away detections that are further away than the region the robot is standing
in. It has to: the four zones are one open room with no walls between them, so
from any zone's goal point the camera sees two or three of the others (measured
2026-09-05: nearest foreign zone 1.9 m, all but two pairs inside the 89.6 deg
field of view). Without a distance, a chair sitting in zone B is indexed as
"chair in zone A" simply because that is where the robot happened to stand, and
every inventory in the trial specs becomes false.

The grid is NOT a second GStreamer branch. Opening depth as a second appsrc
branch is exactly what made the older unitree_g1_vibes streamer hang silently
on this Jetson (see below), and H.264 would destroy the millimetre values
anyway. It is a raw datagram of uint16 millimetres, coarse (default 80x45) and
slow (5 Hz), which is all that is needed to answer "how far is the thing in
this box".

Why not unitree_g1_vibes/jetson_realsense_stream.py: that one also opens the
depth stream and builds a two-branch appsrc pipeline, and on this robot it
hangs silently after "libv4l2: error getting capabilities" -- no frames, no
packets, no error. The camera itself is fine (verified: pipeline start and
wait_for_frames both succeed for colour alone), so this is a colour-only,
single-branch version. Object verification only needs RGB.

The camera stalls on this Jetson roughly every minute -- USB autosuspend is on
for the device and disabling it needs root. The loop below catches the stall,
hardware-resets the camera and carries on, printing a line each time so the
recoveries are visible rather than silent. A permanent fix, if you have root:

    echo on | sudo tee /sys/bus/usb/devices/2-2.3/power/control

or a udev rule matching 8086:0b3a with ATTR{power/control}="on".

Uses the SOFTWARE encoder (x264enc) by default. The Jetson hardware encoder
is present and the pipeline reports no error with it, but no RTP packets ever
leave the board when it is fed from appsrc -- verified by elimination:
videotestsrc + nvv4l2h264enc sends fine, appsrc + x264enc sends fine, appsrc +
nvv4l2h264enc silently sends nothing. Pass --hardware-encoder to try it again
(e.g. after a JetPack update); at 640x480/15 fps x264enc ultrafast is cheap
enough that this costs little.

Run on the Jetson:
    python3 realsense_rgb_stream.py --client-ip 192.168.123.222
"""
import argparse
import socket
import struct
import sys
import time

import numpy as np
import pyrealsense2 as rs

import gi
gi.require_version("Gst", "1.0")
gi.require_version("GstApp", "1.0")
from gi.repository import Gst  # noqa: E402


def build_pipeline(client_ip, w, h, fps, use_hw, ports=(5600, 5601)):
    caps = f"video/x-raw,format=BGR,width={w},height={h},framerate={fps}/1"
    if use_hw:
        enc = ("videoconvert ! nvvidconv ! "
               "nvv4l2h264enc bitrate=3000000 insert-sps-pps=true idrinterval=15")
    else:
        enc = ("videoconvert ! x264enc tune=zerolatency bitrate=8000 "
               "speed-preset=ultrafast key-int-max=15")
    # One tee, one udpsink per port. Two local processes cannot both read
    # the same unicast UDP port reliably (the kernel hands each datagram to
    # a single socket unless every listener sets SO_REUSEPORT, which
    # GStreamer's udpsrc does not), so the verifier and the viewer get their
    # own port instead of fighting over 5600.
    sinks = " ".join(
        f"t. ! queue ! udpsink host={client_ip} port={p} sync=false" for p in ports
    )
    desc = (
        f"appsrc name=src is-live=true do-timestamp=true format=time caps={caps} ! "
        f"{enc} ! rtph264pay config-interval=1 pt=96 ! tee name=t {sinks}"
    )
    print(f"pipeline: {desc}", flush=True)
    return Gst.parse_launch(desc)


# Header: magic, frame counter, grid width, grid height, then w*h uint16 of
# millimetres, row-major, 0 where the camera returned no reading. One datagram
# (80*45*2 = 7.2 kB) so there is nothing to reassemble.
# v1 "G1DG": counter, gw, gh, then the grid.
# v2 "G1D2": the same plus the colour intrinsics the grid is aligned to, so a
# receiver can back-project a pixel without being told the camera parameters
# separately. Carried in the packet rather than a config file because a config
# file can disagree with the camera that is actually plugged in -- and the
# D435i this replaced had different ones.
DEPTH_MAGIC = b"G1DG"
DEPTH_MAGIC_V2 = b"G1D2"
DEPTH_PORT = 5602


# Percentile of the valid depths in a block that becomes the cell's value.
# 20, so a cell reports the nearest real surface it covers rather than whatever
# fills most of it. See the note in send_depth_grid.
CELL_PERCENTILE = 20


def send_depth_grid(sock, client_ip, depth_frame, gw, gh, counter, intr=None):
    """Downsample the aligned depth frame to a gw x gh grid and send it.

    A LOW PERCENTILE of the valid pixels in each cell, not the median and not
    the centre pixel.

    Not the centre pixel because depth is speckled with zeros at object edges,
    which is exactly where a detection box centre tends to land.

    Not the median because a 6x6 block that straddles an object and the wall
    behind it then reports the wall. Measured on the robot 2026-09-07 against a
    chair, with the lidar as an independent witness in the same bearing:

        lidar nearest 0.859 m, lidar median 0.924 m -> grid said 1.152 m

    a 0.29 m over-read. A chair is mostly holes, so most pixels in most of its
    blocks are background, and the median follows the majority. The error fed
    straight into object_map_projector, which put the chair 30-50 cm past where
    it stood, and into the mount calibration, which tried to absorb it and came
    back with the camera 25 cm behind the pelvis and tilted 17 degrees up.

    A percentile rather than the minimum because a single speckled near pixel
    would otherwise set the cell.

    Vectorised on purpose. The obvious nested loop is 3600 np.median calls per
    grid, and on this Jetson that starved the colour loop badly enough that no
    frames were pushed at all -- the stream came up, announced itself, and then
    sat there.
    """
    d = np.asarray(depth_frame.get_data())          # uint16, millimetres
    h, w = d.shape
    bh, bw = h // gh, w // gw
    if bh < 1 or bw < 1:
        return
    # Whole blocks only; the few leftover rows/columns at the edges are dropped.
    blocks = d[:gh * bh, :gw * bw].reshape(gh, bh, gw, bw).transpose(0, 2, 1, 3)
    blocks = blocks.reshape(gh, gw, bh * bw).astype(np.float32)
    blocks[blocks == 0] = np.nan                    # 0 means "no reading"
    with np.errstate(invalid="ignore"):
        med = np.nanpercentile(blocks, CELL_PERCENTILE, axis=2)
    grid = np.nan_to_num(med, nan=0.0).astype(np.uint16)
    if intr is None:
        payload = (DEPTH_MAGIC + struct.pack("<IHH", counter & 0xFFFFFFFF, gw, gh)
                   + grid.tobytes())
    else:
        # fx, fy, ppx, ppy of the COLOUR stream: the depth frame was aligned to
        # it, so a normalised coordinate on the colour image indexes this grid
        # and these are the parameters that invert it.
        payload = (DEPTH_MAGIC_V2
                   + struct.pack("<IHHffff", counter & 0xFFFFFFFF, gw, gh,
                                 intr.fx, intr.fy, intr.ppx, intr.ppy)
                   + grid.tobytes())
    try:
        sock.sendto(payload, (client_ip, DEPTH_PORT))
    except OSError as e:
        print(f"  depth grid send failed: {e}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--client-ip", default="192.168.123.222")
    # 720p, not 1080p. Measured on this robot at 2 m: every candidate class
    # passed the 80% detection bar at 720p (cup 100%, chair 100%, bottle 100%,
    # backpack 96%), while 848x480 dropped bottle to 66% and backpack to 73%.
    # 1080p detects no better -- inference downscales to 640 either way -- and
    # it is the resolution the camera kept stalling at over USB.
    # 640x480, not 1280x720. MEASURED 2026-09-11: the camera is on a USB 2.0
    # hub (lsusb -t shows 480M all the way down), and 1280x720 colour with
    # depth alongside does not fit -- the wire carried 4.1 fps of a requested
    # 15, with zero packet loss and the Jetson at 33% CPU, so neither the
    # network nor the encoder was the limit. At 640x480 the same pipeline
    # sends 12.8 fps and the detector runs at 9-10.
    #
    # What this costs: horizontal field of view, 89.6 deg -> 79.2 deg, because
    # 640x480 is 4:3 and 1280x720 is 16:9. It costs nothing in detection
    # resolution -- object_verifier resizes to a 640 long side either way --
    # and nothing in projection, since the intrinsics travel with the depth
    # grid rather than being configured.
    #
    # 640x360 and 848x480 would keep 16:9 but neither resolves against the
    # 480x270 depth stream ("Couldn't resolve requests"). A USB 3 port or
    # cable would remove the trade entirely.
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--max-recoveries", type=int, default=100,
                    help="hardware resets to attempt before giving up")
    # Depth: only ever used to answer "how far is this detection", so it is
    # small and slow on purpose. This camera is on USB 2.1 (the D455 went onto
    # a 2.0 port when it was fitted to the head), where 720p15 colour already
    # spends most of the available bandwidth, and asking for more is how the
    # stream starts dropping.
    ap.add_argument("--no-depth", action="store_true",
                    help="colour only; object_verifier then cannot filter by distance")
    ap.add_argument("--depth-width", type=int, default=480)
    ap.add_argument("--depth-height", type=int, default=270)
    ap.add_argument("--depth-fps", type=int, default=5)
    # How often the depth frame is warped onto the colour frame. Separate from
    # the depth stream rate because the two costs are different: the stream is
    # 1.3 MB/s and free, align.process() is the most expensive call in the
    # loop and it runs on the one core that is also doing software H.264.
    # Measured 2026-09-10 on this Jetson: colour reaches the detector at
    # 15.2 fps with depth off and 2.6 fps with depth on, and the difference is
    # this call. Throttling it costs only how quickly a distance estimate
    # refreshes -- the robot stands still while it observes a room anyway.
    ap.add_argument("--align-hz", type=float, default=0.0,
                    help="alignments per second (0 = same as --depth-fps)")
    ap.add_argument("--grid-width", type=int, default=80)
    ap.add_argument("--grid-height", type=int, default=45)
    ap.add_argument("--hardware-encoder", action="store_true",
                    help="use nvv4l2h264enc; known to emit no packets from appsrc on this Jetson")
    args = ap.parse_args()

    Gst.init(None)

    use_hw = args.hardware_encoder and Gst.ElementFactory.find("nvv4l2h264enc") is not None
    print(f"encoder: {'hardware (nvv4l2h264enc)' if use_hw else 'software (x264enc)'}", flush=True)

    pipeline = build_pipeline(args.client_ip, args.width, args.height, args.fps, use_hw)
    src = pipeline.get_by_name("src")

    want_depth = not args.no_depth
    print(f"starting RealSense ({'colour + depth' if want_depth else 'colour only'})...", flush=True)
    cfg = rs.config()
    cfg.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)
    if want_depth:
        cfg.enable_stream(rs.stream.depth, args.depth_width, args.depth_height,
                          rs.format.z16, args.depth_fps)
    pipe = rs.pipeline()
    try:
        pipe.start(cfg)
    except RuntimeError as e:
        if not want_depth:
            raise
        # Better a colour stream with no distance filter than no stream at
        # all -- but say so loudly, because the verifier's region attribution
        # silently gets worse, it does not fail.
        print(f"WARNING: could not start colour+depth ({e}); "
              f"falling back to COLOUR ONLY -- object_verifier will not be "
              f"able to filter detections by distance", flush=True)
        want_depth = False
        cfg = rs.config()
        cfg.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)
        pipe = rs.pipeline()
        pipe.start(cfg)
    print("RealSense started.", flush=True)

    # Depth pixels must line up with colour pixels, because the verifier looks
    # depth up by the normalised centre of a box drawn on the colour image.
    # The two sensors sit a few centimetres apart with different fields of
    # view, so without this the lookup is simply wrong at close range.
    align = rs.align(rs.stream.color) if want_depth else None
    depth_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if want_depth else None
    depth_n = 0
    last_align_t = 0.0
    # Read off the first colour frame rather than hardcoded: swapping the
    # camera changes them, and a stale number puts objects in the wrong room.
    colour_intr = None

    pipeline.set_state(Gst.State.PLAYING)
    print(f"streaming H.264 to {args.client_ip}:5600 (verifier) and :5601 (viewer)", flush=True)
    if want_depth:
        print(f"depth grid {args.grid_width}x{args.grid_height} -> "
              f"{args.client_ip}:{DEPTH_PORT} at {args.depth_fps} Hz", flush=True)

    duration = Gst.util_uint64_scale_int(1, Gst.SECOND, args.fps)
    n = 0
    recoveries = 0
    try:
        while True:
            try:
                frames = pipe.wait_for_frames()
            except RuntimeError as e:
                # The camera stops delivering after a minute or so on this
                # Jetson: USB autosuspend is enabled on the device
                # (power/control = auto, autosuspend = 2 s) and turning it off
                # needs root we do not have here. Exiting means the run dies
                # silently mid-trial, so recover instead -- a hardware reset
                # is the only thing that brings it back once it has stopped,
                # and reopening the RealSense pipeline without one just times
                # out again.
                recoveries += 1
                if recoveries > args.max_recoveries:
                    print(f"ERROR: giving up after {recoveries} recoveries: {e}",
                          file=sys.stderr, flush=True)
                    raise
                print(f"WARNING: camera stalled ({e}); hardware reset "
                      f"#{recoveries} after {n} frames", flush=True)
                try:
                    pipe.stop()
                except Exception:
                    pass
                for d in rs.context().query_devices():
                    d.hardware_reset()
                # The device takes its time to re-enumerate. Eight seconds and
                # six three-second retries was not enough -- the reset landed
                # but start() still failed and the streamer gave up. Measured
                # good recoveries needed about fifteen seconds of quiet first.
                time.sleep(15)
                pipe = rs.pipeline()
                for attempt in range(10):
                    try:
                        pipe.start(cfg)
                        break
                    except RuntimeError:
                        time.sleep(5)
                else:
                    print("ERROR: camera did not come back after the reset",
                          file=sys.stderr, flush=True)
                    raise
                print(f"  camera back after reset #{recoveries}", flush=True)
                continue

            # Align only when a depth grid is actually due. align.process()
            # warps the depth image onto the colour frame and is the most
            # expensive thing in this loop; it was running at the COLOUR rate
            # for a consumer that reads it at depth_fps, so half the work was
            # thrown away. This Jetson runs the whole streamer -- RealSense,
            # alignment, software H.264 -- on one core at 106% CPU, and the
            # colour stream was reaching the detector at 2.6 fps of the 10
            # requested (2026-09-08). The colour frame does not need alignment.
            now_t = time.time()
            align_hz = args.align_hz or args.depth_fps
            due = (now_t - last_align_t) >= (0.9 / max(0.1, align_hz))
            if align is not None and due:
                last_align_t = now_t
                aligned = align.process(frames)
                depth = aligned.get_depth_frame()
                # Depth runs slower than colour, so the same depth frame comes
                # back several times; send it once per new frame number.
                if depth and depth.get_frame_number() != depth_n:
                    depth_n = depth.get_frame_number()
                    if colour_intr is None:
                        c = aligned.get_color_frame()
                        if c:
                            colour_intr = (c.get_profile()
                                           .as_video_stream_profile()
                                           .get_intrinsics())
                            print(f"colour intrinsics: fx={colour_intr.fx:.2f} "
                                  f"fy={colour_intr.fy:.2f} ppx={colour_intr.ppx:.2f} "
                                  f"ppy={colour_intr.ppy:.2f}", flush=True)
                    send_depth_grid(depth_sock, args.client_ip, depth,
                                    args.grid_width, args.grid_height, depth_n,
                                    colour_intr)

            color = frames.get_color_frame()
            if not color:
                continue
            img = np.asarray(color.get_data())
            buf = Gst.Buffer.new_allocate(None, img.nbytes, None)
            buf.fill(0, img.tobytes())
            buf.duration = duration
            src.emit("push-buffer", buf)
            n += 1
            if n % (args.fps * 20) == 0:
                print(f"  {n} frames pushed"
                      + (f", {recoveries} recoveries" if recoveries else ""),
                      flush=True)
    except KeyboardInterrupt:
        print("interrupted", flush=True)
    finally:
        src.emit("end-of-stream")
        pipeline.set_state(Gst.State.NULL)
        try:
            pipe.stop()
        except Exception:
            pass


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr, flush=True)
        sys.exit(1)
