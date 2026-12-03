#!/usr/bin/env python3
"""Live view of what the object verifier sees and decides.

Shows the RealSense stream with the current query's detections drawn on it,
so "is it finding the object?" is answerable by looking rather than by
reading /g1_perception/verify_object_found in a terminal.

Subscribes to the detector's own output rather than re-running YOLO, so what
you see is exactly what object_verifier decided:
  /g1_perception/verify_object_result  (Detection2DArray) -- boxes
  /g1_perception/verify_object_found   (Bool)             -- verdict

The video arrives on UDP 5601. The Jetson streamer tees the same encoded
stream to 5600 (object_verifier) and 5601 (this viewer): two processes
cannot both read one unicast UDP port -- the kernel gives each datagram to
a single socket -- which showed up as this window sitting on "waiting for
video" while the verifier ran happily.

Type an object name in the terminal (or publish to the request topic) to
change what is being looked for.

Run:
    python3 object_view.py
"""
import sys
import threading

import cv2
import gi
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from vision_msgs.msg import Detection2DArray

gi.require_version("Gst", "1.0")
gi.require_version("GstApp", "1.0")
from gi.repository import Gst  # noqa: E402

RGB_PORT = 5601   # verifier uses 5600; the streamer tees to both

# One colour per class, assigned in first-seen order, so several objects
# searched at once stay visually distinct. BGR.
PALETTE = [
    (80, 220, 80),    # green
    (80, 160, 255),   # orange
    (255, 180, 80),   # blue
    (200, 100, 255),  # pink
    (80, 240, 240),   # yellow
    (255, 120, 200),  # violet
]


class ObjectView(Node):
    def __init__(self):
        super().__init__("object_view")
        self.lock = threading.Lock()
        self.dets = []
        self.found = False
        self.query = "(none - publish a name to search)"
        self.class_colours = {}

        self.create_subscription(Detection2DArray, "/g1_perception/verify_object_result",
                                 self.on_result, 10)
        self.create_subscription(Bool, "/g1_perception/verify_object_found",
                                 self.on_found, 10)
        self.create_subscription(String, "/g1_perception/verify_object_request",
                                 self.on_request, 10)
        self.req_pub = self.create_publisher(String, "/g1_perception/verify_object_request", 10)

        Gst.init(None)
        self.pipeline = Gst.parse_launch(
            f"udpsrc port={RGB_PORT} caps=application/x-rtp,media=video,"
            "encoding-name=H264,payload=96 ! rtph264depay ! avdec_h264 ! "
            "videoconvert ! video/x-raw,format=BGR ! "
            "appsink name=sink emit-signals=true sync=false drop=true max-buffers=2"
        )
        self.sink = self.pipeline.get_by_name("sink")
        self.pipeline.set_state(Gst.State.PLAYING)

    def _colour_for(self, label):
        if label not in self.class_colours:
            self.class_colours[label] = PALETTE[len(self.class_colours) % len(PALETTE)]
        return self.class_colours[label]

    def on_result(self, msg: Detection2DArray):
        boxes = []
        for d in msg.detections:
            cx, cy = d.bbox.center.position.x, d.bbox.center.position.y
            w, h = d.bbox.size_x, d.bbox.size_y
            score = d.results[0].hypothesis.score if d.results else 0.0
            label = d.results[0].hypothesis.class_id if d.results else "?"
            boxes.append((int(cx - w / 2), int(cy - h / 2), int(cx + w / 2), int(cy + h / 2),
                          label, score))
        with self.lock:
            self.dets = boxes

    def on_found(self, msg: Bool):
        with self.lock:
            self.found = msg.data

    def on_request(self, msg: String):
        with self.lock:
            self.query = msg.data

    def grab(self):
        sample = self.sink.emit("try-pull-sample", 0)
        if not sample:
            return None
        buf = sample.get_buffer()
        caps = sample.get_caps().get_structure(0)
        w, h = caps.get_value("width"), caps.get_value("height")
        arr = np.frombuffer(buf.extract_dup(0, buf.get_size()), dtype=np.uint8)
        if arr.size < w * h * 3:
            return None
        return arr[: w * h * 3].reshape((h, w, 3)).copy()


def main():
    rclpy.init()
    node = ObjectView()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    print("Object view running. Press 'q' in the window to quit.", flush=True)
    win = "G1 object verification"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(win, 1600, 900)

    import numpy as _np
    waiting = _np.zeros((480, 640, 3), dtype=_np.uint8)
    cv2.putText(waiting, f"waiting for video on UDP {RGB_PORT}...", (30, 240),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
    cv2.imshow(win, waiting)   # show something immediately so the window exists
    cv2.waitKey(1)

    # Hold the last good frame. try-pull-sample returns None between frames
    # (the stream is 15 fps but this loop runs far faster), and redrawing the
    # placeholder on every miss made the window strobe between video and
    # "waiting for video".
    last = None
    try:
        while True:
            frame = node.grab()
            if frame is None:
                frame = last
            else:
                last = frame
            if frame is None:
                cv2.imshow(win, waiting)
                if cv2.waitKey(30) & 0xFF in (27, ord("q")):
                    break
                continue

            with node.lock:
                dets, found, query = list(node.dets), node.found, node.query

            for x1, y1, x2, y2, label, score in dets:
                c = node._colour_for(label)
                cv2.rectangle(frame, (x1, y1), (x2, y2), c, 3)
                tag = f"{label} {score:.2f}"
                (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
                cv2.rectangle(frame, (x1, max(0, y1 - th - 10)), (x1 + tw + 8, y1), c, -1)
                cv2.putText(frame, tag, (x1 + 4, max(14, y1 - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (20, 20, 20), 2)

            # Banner: one coloured chip per searched class, matching its boxes.
            cv2.rectangle(frame, (0, 0), (frame.shape[1], 62), (0, 0, 0), -1)
            verdict = "FOUND" if found else "not found"
            cv2.putText(frame, verdict, (12, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                        (80, 220, 80) if found else (90, 90, 220), 2)
            x = 12
            for name in [q.strip() for q in str(query).split(",") if q.strip()]:
                c = node._colour_for(name)
                (tw, th), _ = cv2.getTextSize(name, cv2.FONT_HERSHEY_SIMPLEX, 0.6, 2)
                cv2.rectangle(frame, (x, 38), (x + tw + 12, 56), c, -1)
                cv2.putText(frame, name, (x + 6, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                            (20, 20, 20), 2)
                x += tw + 20

            cv2.imshow(win, frame)
            if cv2.waitKey(15) & 0xFF in (27, ord("q")):
                break
    finally:
        node.pipeline.set_state(Gst.State.NULL)
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
