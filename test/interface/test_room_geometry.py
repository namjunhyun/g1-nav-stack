#!/usr/bin/env python3
"""Room region tests. Pure geometry -- no ROS, no robot.

Which room a point falls in decides which place an observation is attributed
to, so a wrong answer here silently corrupts an external module's belief
about the world rather than failing loudly.
"""
import sys

sys.path.insert(0, "/home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav")
from g1_isaac_nav import room_geometry as G  # noqa: E402

PASS, FAIL = [], []


def check(name, cond, detail=""):
    (PASS if cond else FAIL).append(name)
    print(f"  [{'PASS' if cond else 'FAIL'}] {name}" + (f"  <- {detail}" if detail else ""))


# A 4 x 3 m room whose centre is NOT the centroid -- the goal point is a
# spot you can stand, the region is the floor area; they are different things.
office = {"x": 1.0, "y": 1.0, "yaw": 0.0,
          "polygon": [[0, 0], [4, 0], [4, 3], [0, 3]]}
corridor = {"x": 6.0, "y": 1.5, "polygon": [[5, 0], [8, 0], [8, 3], [5, 3]]}
# A room someone added with "Use robot pose" and never drew an outline for.
regionless = {"x": 20.0, "y": 20.0, "yaw": 0.0}

print("\n== polygon rooms ==")
check("inside", G.contains(office, 2.0, 1.5))
check("outside, beyond an edge", not G.contains(office, 4.5, 1.5))
check("a far corner counts as inside", G.contains(office, 3.9, 2.9),
      "a circle big enough to hold this would spill into the corridor")
check("just outside the same corner", not G.contains(office, 4.1, 3.1))
check("behind the room", not G.contains(office, -0.1, 1.5))

print("\n== a room with no outline has no region ==")
# The radius fallback was removed on 2026-09-05. It was silent: clearing an
# outline turned the room into a 1.5 m circle that overlapped its neighbours,
# so a point had two answers to "which room is this" and observations were
# filed under whichever came first.
check("a regionless room contains nothing, not even its own goal point",
      not G.contains(regionless, 20.0, 20.0),
      "no outline must mean no region, not a circle nobody drew")
check("and nothing near it either", not G.contains(regionless, 20.5, 20.0))
check("describe() says so out loud", G.describe(regionless) == "NO REGION",
      "the operator has to be able to see which rooms still need drawing")
check("it draws nothing rather than a placeholder shape",
      G.outline(regionless) == [])

print("\n== picking between rooms ==")
rooms = {"office": office, "corridor": corridor, "regionless": regionless}
check("in the office", G.room_containing(rooms, 2.0, 1.5) == "office")
check("in the corridor", G.room_containing(rooms, 6.0, 1.5) == "corridor")
check("between them -> None, not a guess",
      G.room_containing(rooms, 4.5, 1.5) is None,
      "must not attribute an observation to a room merely walked past")
check("far away -> None", G.room_containing(rooms, 50.0, 50.0) is None)
check("a regionless room is never named, even standing on it",
      G.room_containing(rooms, 20.0, 20.0) is None,
      "attributing to it would be inventing a boundary")

print("\n== overlap: nearest centre wins ==")
a = {"x": 0.0, "y": 0.0, "polygon": [[-2, -2], [2, -2], [2, 2], [-2, 2]]}
b = {"x": 1.8, "y": 0.0, "polygon": [[-1, -2], [4, -2], [4, 2], [-1, 2]]}
check("resolves to one room, deterministically",
      G.room_containing({"a": a, "b": b}, 1.5, 0.0) == "b")

print("\n== malformed input degrades, never crashes ==")
check("polygon with 2 points is not a region",
      G.valid_polygon({"polygon": [[0, 0], [1, 1]]}) is None)
check("garbage polygon is not a region",
      G.valid_polygon({"polygon": "not a polygon"}) is None)
check("a room with a broken polygon has no region, and does not crash",
      G.contains({"x": 0.0, "y": 0.0, "polygon": [[0, 0]]}, 0.5, 0.0) is False)
check("missing coordinates -> not inside anything, no exception",
      G.contains({}, 0.0, 0.0) is False)
check("empty room dict is harmless", G.room_containing({"x": {}}, 0.0, 0.0) is None)
check("a leftover radius key is ignored, not honoured",
      G.contains({"x": 0.0, "y": 0.0, "radius": 5.0}, 0.5, 0.0) is False,
      "old rooms.yaml files still carry it")

print("\n== outline, for drawing ==")
o = G.outline(office)
check("polygon outline is closed", o[0] == o[-1] and len(o) == 5, str(o))
check("a room with no outline draws nothing", G.outline(regionless) == [])
check("describe() distinguishes drawn from not-drawn",
      G.describe(office) == "polygon(4)" and G.describe(regionless) == "NO REGION",
      f"{G.describe(office)} / {G.describe(regionless)}")

print("\n== oriented rectangle from three RViz clicks ==")
import math as _m

# axis-aligned: click along the bottom wall, then anywhere across the room
r = G.rect_from_three_points((0, 0), (4, 0), (2.0, 3.0))
check("axis-aligned rectangle", r == [[0,0],[4,0],[4,3],[0,3]], str(r))

# the third click only supplies depth -- it need not be a corner
r2 = G.rect_from_three_points((0, 0), (4, 0), (0.5, 3.0))
check("third click's position along the edge is irrelevant", r2 == r, str(r2))

# clicked on the other side -> rectangle goes the other way
r3 = G.rect_from_three_points((0, 0), (4, 0), (2.0, -3.0))
check("depth follows which side was clicked",
      r3 == [[0,0],[4,0],[4,-3],[0,-3]], str(r3))

# rotated 45 deg: rooms are not axis-aligned with a map whose origin is
# wherever the robot booted
s = _m.sqrt(2) / 2
r4 = G.rect_from_three_points((0, 0), (4 * s, 4 * s), (-s, s))
def close(a, b, tol=1e-3):
    return all(abs(u - v) < tol for p, q in zip(a, b) for u, v in zip(p, q))
check("rotated 45 deg keeps its shape",
      close(r4, [[0,0],[2.828,2.828],[2.121,3.536],[-0.707,0.707]]), str(r4))

# Corners are rounded to the millimetre so rooms.yaml stays readable, which
# makes the shape a rectangle only to within ~1 mm and ~0.05 deg. Asserting
# exactness here would be testing the rounding, not the geometry; the robot's
# own position is uncertain by centimetres, so millimetres cannot matter.
MM = 2e-3
DEG = 0.1

def side_lengths(rect):
    return [_m.hypot(rect[(i+1) % 4][0]-rect[i][0],
                     rect[(i+1) % 4][1]-rect[i][1]) for i in range(4)]
sl = side_lengths(r4)
check("opposite sides equal (to the millimetre)",
      abs(sl[0]-sl[2]) < MM and abs(sl[1]-sl[3]) < MM,
      str([round(v, 4) for v in sl]))

def worst_corner_error_deg(rect):
    worst = 0.0
    for i in range(4):
        a = rect[(i - 1) % 4]; b = rect[i]; c = rect[(i + 1) % 4]
        v1 = (a[0]-b[0], a[1]-b[1]); v2 = (c[0]-b[0], c[1]-b[1])
        n1 = _m.hypot(*v1); n2 = _m.hypot(*v2)
        cos = (v1[0]*v2[0] + v1[1]*v2[1]) / (n1 * n2)
        worst = max(worst, abs(90.0 - _m.degrees(_m.acos(max(-1.0, min(1.0, cos))))))
    return worst
err = worst_corner_error_deg(r4)
check("all four corners are right angles (within rounding)", err < DEG,
      f"worst corner off by {err:.4f} deg")

print("\n== the drawn rectangle works as a region ==")
room = {"x": 2.0, "y": 1.5, "polygon": G.rect_from_three_points((0,0),(4,0),(2,3))}
check("a point inside is inside", G.contains(room, 3.9, 2.9))
check("a point outside is outside", not G.contains(room, 4.2, 1.5))
check("centroid lands inside the room",
      G.contains(room, *G.centroid(room["polygon"])), str(G.centroid(room["polygon"])))

print("\n== degenerate clicks are refused, not silently wrong ==")
check("two identical clicks -> None", G.rect_from_three_points((1,1),(1,1),(2,2)) is None)
check("three collinear clicks -> None",
      G.rect_from_three_points((0,0),(4,0),(2,0)) is None)

print("\n== short baseline is called out, not silently accepted ==")
# 3 clicks fix a rectangle exactly, but all of the angle comes from the first
# two, so clicking them close together skews the opposite side badly.
narrow = G.rect_from_three_points((0, 0), (0.3, 0), (0.15, 4.0))
w = G.baseline_skew_warning(narrow)
check("0.3 m baseline on a 4 m room warns", w is not None, str(w))
check("the warning quantifies the skew", w and "cm" in w, str(w))

wide = G.rect_from_three_points((0, 0), (4.0, 0), (2.0, 3.0))
check("a sensible baseline does not warn",
      G.baseline_skew_warning(wide) is None)

square = G.rect_from_three_points((0, 0), (2.0, 0), (1.0, 3.0))
check("baseline >= depth/2 is accepted quietly",
      G.baseline_skew_warning(square) is None)
check("no rectangle -> no warning, no crash",
      G.baseline_skew_warning(None) is None)

print("\n== a sliver is refused as a room ==")
# Verbatim from the 2026-08-17 session: the third click landed close to the
# line through the first two, giving a 1.19 x 0.11 m "room" that passed every
# check and was saved.
sliver = [[1.718, 2.548], [2.224, 1.471], [2.122, 1.423], [1.616, 2.5]]
w = G.rectangle_warning(sliver)
check("the real 1.19 x 0.11 m misdraw is caught", w is not None, str(w)[:90])
check("it names the robot's own width as the bound",
      w and "0.66" in w, str(w)[:90])
check("a room the robot fits in passes",
      G.rectangle_warning(G.rect_from_three_points((0, 0), (4, 0), (2, 3))) is None)
check("exactly robot-width is accepted",
      G.too_small_warning(G.rect_from_three_points((0, 0), (4, 0), (2, 0.66))) is None)
check("just under robot-width is not",
      G.too_small_warning(G.rect_from_three_points((0, 0), (4, 0), (2, 0.60))) is not None)
check("size is reported before skew when both are wrong",
      "short side" in (G.rectangle_warning(
          G.rect_from_three_points((0, 0), (0.3, 0), (0.15, 0.2))) or ""))
check("no rectangle -> no warning", G.rectangle_warning(None) is None)

print(f"\n{len(PASS)} passed, {len(FAIL)} failed")
if FAIL:
    print("FAILED: " + ", ".join(FAIL))
raise SystemExit(1 if FAIL else 0)
