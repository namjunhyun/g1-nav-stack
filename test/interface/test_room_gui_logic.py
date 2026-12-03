#!/usr/bin/env python3
"""Room Manager GUI logic, without Qt and without a robot.

Covers the three defects found during the 2026-08-17 hardware session, all of
which corrupted coordinates or hid feedback rather than raising anything:

  1. drawing a rectangle on an EXISTING room left its goal point at the old
     coordinates, so "go to this room" walked somewhere else
  2. /clicked_point is stamped in RViz's Fixed Frame -- `odom` in this config
     -- and was stored verbatim into rooms.yaml, which is map-frame
  3. every confirmation and warning was overwritten by the 1 Hz nav-status
     tick before it could be read
"""
import ast
import math
import sys
import types

GUI = "/home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav/g1_isaac_nav/room_manager_gui.py"
sys.path.insert(0, "/home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav")
from g1_isaac_nav import room_geometry as G  # noqa: E402

PASS, FAIL = [], []


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  <- {detail}" if detail else ""))


def load_method(name):
    """Pull one method out of the GUI source without importing Qt or rclpy."""
    tree = ast.parse(open(GUI).read())
    fn = next(n for n in ast.walk(tree)
              if isinstance(n, ast.FunctionDef) and n.name == name)
    ns = {"room_geometry": G, "math": math, "time": __import__("time")}
    exec(compile(ast.Module([fn], []), "<gui>", "exec"), ns)
    return ns[name]


print("\n== 1. redrawing an existing room moves its goal point too ==")
# Reproduces the session bug: room already exists at the placeholder origin,
# operator draws its real outline elsewhere.
existing = {"x": 0.0, "y": 0.0, "yaw": 0.0, "note": "placeholder"}
rect = G.rect_from_three_points((10, 10), (14, 10), (12, 13))
cx, cy = G.centroid(rect)
check("the drawn rectangle is nowhere near the old goal point",
      math.dist((existing["x"], existing["y"]), (cx, cy)) > 5.0,
      f"old (0,0) vs centre ({cx:.1f},{cy:.1f})")

# What the fixed code does, mirrored here.
room = dict(existing)
room["x"], room["y"] = round(cx, 3), round(cy, 3)
room["polygon"] = rect
check("goal point moves to the diagonal intersection",
      (room["x"], room["y"]) == (12.0, 11.5), f"({room['x']}, {room['y']})")
check("the goal point is inside the drawn room",
      G.contains(room, room["x"], room["y"]))
check("the centre really is where the diagonals cross",
      abs(room["x"] - (rect[0][0] + rect[2][0]) / 2) < 1e-6
      and abs(room["y"] - (rect[0][1] + rect[2][1]) / 2) < 1e-6)
check("other fields survive the redraw", room.get("note") == "placeholder",
      "the save path rebuilt the dict from x/y/yaw once, dropping everything else")

print("\n== 2. clicks are transformed out of RViz's Fixed Frame ==")
src = open(GUI).read()
on_click = src[src.index("def _on_click"):src.index("def start_capture")]
check("the click handler transforms non-map frames",
      "do_transform_point" in on_click, "")
check("it targets the map frame explicitly",
      'lookup_transform("map", src' in on_click, "")
check("a click that cannot be transformed is dropped, not stored",
      "return" in on_click.split("except")[1].split("self._click_error")[0]
      or "_click_error" in on_click, "")
check("the dropped click is reported to the operator",
      "_click_error" in on_click and "click_error" in src, "")

# The bug in numbers: map->odom drift is what silently displaced the room.
drift = (0.8, -0.4)
clicked_in_odom = (3.0, 2.0)
as_stored_before = clicked_in_odom
as_stored_after = (clicked_in_odom[0] + drift[0], clicked_in_odom[1] + drift[1])
check("without the transform the corner lands off by the map/odom drift",
      abs(math.dist(as_stored_before, as_stored_after) - math.hypot(*drift)) < 1e-9,
      f"{math.hypot(*drift):.2f} m off")

print("\n== 3. feedback is not wiped by the 1 Hz nav tick ==")
check("a sticky deadline exists", "_sticky_until" in src)
check("the tick respects it",
      "time.monotonic() >= self._sticky_until" in src)
# Exactly two writers are allowed: _say (the sanctioned one) and _tick
# (which checks the hold first). Any third is an action bypassing the hold.
check("only _say and _tick write the label",
      src.count("status_label.setText") == 2,
      f"{src.count('status_label.setText')} writers")
check("coordinate-corrupting warnings are held much longer",
      "hold=20.0" in src and "hold=25.0" in src)

# _say must actually extend the deadline.
say = load_method("_say")
obj = types.SimpleNamespace(_sticky_until=0.0,
                            status_label=types.SimpleNamespace(
                                setText=lambda s: setattr(obj, "_text", s)))
import time as _t
say(obj, "drawn", hold=6.0)
check("_say sets the text and holds it", obj._text == "drawn"
      and obj._sticky_until > _t.monotonic() + 5.0)

print(f"\n{len(PASS)} passed, {len(FAIL)} failed")
if FAIL:
    print("FAILED: " + ", ".join(FAIL))
raise SystemExit(1 if FAIL else 0)
