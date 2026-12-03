#!/usr/bin/env python3
"""Check object_verifier's present / absent / inconclusive verdicts.

Feeds a synthetic H.264 RTP stream to UDP 5600, so the whole path -- RTP
depayload, decode, detect, accumulate, decide -- runs without the robot.

    python3 test_perception.py                 # videotestsrc
    python3 test_perception.py scene.png       # also test a positive detection

The default source contains no recognisable objects, which is enough to cover
the part that matters most: that "I looked and it is not there" (absent) and
"I could not look" (inconclusive) are never confused. Pass an image
containing a person to additionally exercise the `present` path -- no such
image is committed here, because the obvious candidates are photographs of
identifiable people.
"""
import json
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

PASS, FAIL = [], []

# The desktop has no x264enc (that lives in gst-plugins-ugly, installed on the
# Jetson); openh264enc ships with the base install on both.
ENCODER = "openh264enc"


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  <- {detail}" if detail else ""))


class Harness(Node):
    def __init__(self):
        super().__init__("perception_test_harness")
        self.answers = []
        self.create_subscription(String, "/g1_perception/check_object_result",
                                 lambda m: self.answers.append(json.loads(m.data)), 10)
        self.check_pub = self.create_publisher(String, "/g1_perception/check_object", 10)
        self.room_pub = self.create_publisher(String, "/g1_nav/current_room", 10)

    def ask(self, objects, dwell=4.0, qid=None, timeout=90):
        self.answers.clear()
        self.check_pub.publish(String(data=json.dumps(
            {"objects": objects, "dwell": dwell, "query_id": qid})))
        end = time.time() + timeout
        while time.time() < end:
            if self.answers:
                return self.answers[0]
            time.sleep(0.1)
        return None


def start_stream(image=None):
    if image:
        source = (f"multifilesrc location={image} loop=true "
                  "caps=image/png,framerate=10/1 ! pngdec")
    else:
        source = "videotestsrc pattern=smpte is-live=true"
    desc = (
        f"{source} ! videoconvert ! videoscale ! "
        "video/x-raw,width=1280,height=720,framerate=10/1 ! "
        f"{ENCODER} ! rtph264pay config-interval=1 pt=96 ! "
        "udpsink host=127.0.0.1 port=5600 sync=false"
    )
    return subprocess.Popen(["gst-launch-1.0", "-q"] + desc.split(),
                            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    image = sys.argv[1] if len(sys.argv) > 1 else None
    rclpy.init()
    h = Harness()
    threading.Thread(target=rclpy.spin, args=(h,), daemon=True).start()
    time.sleep(1.5)

    print("\n== no video: absence must NOT be concluded ==")
    a = h.ask(["pen"], dwell=2.0, qid="q1")
    check("a check with no video still answers", a is not None, str(a))
    check("no frames examined", a and a.get("frames") == 0, str(a)[:160])
    check("verdict is inconclusive, NOT absent",
          a and a["verdict"]["pen"] == "inconclusive", str(a and a.get("verdict")))
    check("says why", a and "note" in a, str(a and a.get("note")))
    check("query_id echoed back", a and a.get("query_id") == "q1",
          str(a and a.get("query_id")))

    print("\n== with video ==")
    h.room_pub.publish(String(data="office"))
    proc = start_stream(image)
    time.sleep(6.0)
    try:
        a = h.ask(["elephant"], dwell=5.0, qid="q2")
        check("frames were examined", a and a.get("frames", 0) >= 5,
              f"frames={a.get('frames') if a else None}")
        # The dwell must measure time spent looking. It used to start when the
        # request arrived, so the CLIP encode for a new class ate almost all
        # of it and a 5 s watch saw one frame.
        check("a full dwell yields a full watch (~4 Hz x 5 s)",
              a and a.get("frames", 0) >= 15, f"frames={a.get('frames') if a else None}")
        check("absent: looked and did not find",
              a and a["verdict"].get("elephant") == "absent", str(a)[:200])
        check("observation attributed to a room",
              a and a.get("room") == "office", str(a and a.get("room")))

        if image:
            a = h.ask(["person"], dwell=5.0, qid="q3")
            check("present: found repeatedly",
                  a and a["verdict"].get("person") == "present",
                  str(a and a.get("evidence")))
            a = h.ask(["person", "elephant"], dwell=5.0, qid="q4")
            check("a mixed query splits present from absent",
                  a and a.get("present") == ["person"] and a.get("absent") == ["elephant"],
                  str(a and a.get("verdict")))
        else:
            print("  [skip] present-path checks (no image given)")
    finally:
        proc.terminate()

    print(f"\n{len(PASS)} passed, {len(FAIL)} failed")
    if FAIL:
        print("FAILED: " + ", ".join(FAIL))
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
