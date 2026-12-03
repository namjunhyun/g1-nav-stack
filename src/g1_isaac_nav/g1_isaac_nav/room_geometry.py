#!/usr/bin/env python3
"""What a room *is*, in one place.

A room entry in rooms.yaml carries two different things, and conflating them
causes trouble:

  x, y, yaw   the goal pose -- where "go to the office" actually drives to.
              A single point, because navigation needs a target.
  the region  which floor area counts as being *in* that room. Used to answer
              "which room am I in" and therefore to attribute an observation
              to a place.

The region is an outline, and only an outline:

  polygon: [[x, y], [x, y], ...]     a closed outline, >= 3 corners

A room with no polygon has NO region. It can still be walked to -- x, y, yaw
is all navigation needs -- but nothing is ever attributed to it, and
`room_containing` will not name it.

There used to be a `radius` fallback: a circle around (x, y), defaulting to
1.5 m. It was removed on 2026-09-05. A circle cannot describe a share of an
open-plan floor, which is what the zones here are, and it fails in both
directions: one wide enough to cover the corners of a 3x4 m room also reaches
into the corridor, one small enough to stay inside misses the corners. Worse,
it was a *silent* fallback -- delete a room's outline and it quietly became a
1.5 m circle overlapping its neighbours, so a point had two answers to "which
room is this" and observations were filed under whichever came first. No
region at all is the honest answer, and it fails loudly.

Every consumer imports from here rather than reimplementing the test, because
room_goal_server (which publishes current_room), the GUI (which draws the
region) and anything else must agree exactly on the boundary; a disagreement
shows up as an observation filed under the wrong room, which is not an error
anyone would notice until the conclusions were already wrong.
"""
import math

# Corners needed before an outline is an area rather than a point or a line.
MIN_POLYGON_POINTS = 3


def valid_polygon(room):
    """The room's outline as [(x, y), ...], or None if it has none/a broken one.

    Returns None rather than raising on malformed input: a hand-edited
    rooms.yaml with a typo should leave that one room regionless, not take
    down the node that reads it.
    """
    poly = room.get("polygon")
    if not poly:
        return None
    try:
        pts = [(float(p[0]), float(p[1])) for p in poly]
    except (TypeError, ValueError, IndexError):
        return None
    return pts if len(pts) >= MIN_POLYGON_POINTS else None


def point_in_polygon(x, y, pts):
    """Ray casting. Points exactly on an edge may fall either way.

    Boundary behaviour is deliberately not pinned down: rooms are metres
    apart and the robot's own position is uncertain by more than the
    difference, so defining the edge to sub-millimetre precision would be
    false rigour.
    """
    inside = False
    n = len(pts)
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        # Does the edge straddle the horizontal ray at height y?
        if (y1 > y) != (y2 > y):
            x_cross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            if x < x_cross:
                inside = not inside
    return inside


def contains(room, x, y):
    """Is (x, y) inside this room's region?

    False for a room with no usable outline. That is not the same as "the
    point is elsewhere" -- it means the room has no region to be inside of --
    but for every caller the consequence is the same and correct: do not
    attribute anything here.
    """
    pts = valid_polygon(room)
    if pts is None:
        return False
    return point_in_polygon(x, y, pts)


def distance_to_centre(room, x, y):
    """Used only to break ties when regions overlap. inf if unusable."""
    try:
        return math.hypot(x - float(room["x"]), y - float(room["y"]))
    except (KeyError, TypeError, ValueError):
        return math.inf


def room_containing(rooms, x, y):
    """Name of the room whose region contains (x, y), or None.

    If several overlap, the nearest centre wins. Returning None -- rather
    than the nearest room -- when the point is outside every region is the
    important part: a caller updating its belief about what a room contains
    must not be handed a room the robot was merely walking past.
    """
    best, best_d = None, None
    for name, room in rooms.items():
        if not contains(room, x, y):
            continue
        d = distance_to_centre(room, x, y)
        if best_d is None or d < best_d:
            best, best_d = name, d
    return best


def outline(room):
    """The region as a closed list of points, for drawing. Empty if none.

    Drawing nothing for a room with no outline is deliberate: a placeholder
    shape on the map is indistinguishable from a real region, and an operator
    who cannot see that a room has no region will not go and draw one.
    """
    pts = valid_polygon(room)
    return pts + [pts[0]] if pts is not None else []


def rect_from_three_points(p1, p2, p3):
    """An oriented rectangle from three clicks. Returns 4 corners, or None.

    p1 -> p2 is one full edge: it fixes both the length and the rotation of
    the rectangle. p3 then only supplies the depth -- its perpendicular
    distance from that edge, on whichever side it was clicked. So the third
    click does not need to land on a corner, which matters when clicking on a
    map where the far corner may be inside a wall.

        p1 *------------* p2          click 1, then 2 along one wall,
           |            |             then 3 anywhere across the room
           *------------*
                   * p3  (only its distance from the p1-p2 line is used)

    Rooms are rectangles but not necessarily axis-aligned with the map, whose
    origin is wherever the robot happened to boot -- hence taking the angle
    from the clicks rather than assuming it.

    Returns None if the first two clicks coincide (no direction) or the third
    lies on their line (no depth), because neither describes an area.
    """
    (x1, y1), (x2, y2), (x3, y3) = p1, p2, p3
    ex, ey = x2 - x1, y2 - y1
    length = math.hypot(ex, ey)
    if length < 1e-6:
        return None
    ux, uy = ex / length, ey / length      # along the edge
    nx, ny = -uy, ux                       # perpendicular, left of it
    depth = (x3 - x1) * nx + (y3 - y1) * ny
    if abs(depth) < 1e-6:
        return None
    return [
        [round(x1, 3), round(y1, 3)],
        [round(x2, 3), round(y2, 3)],
        [round(x2 + nx * depth, 3), round(y2 + ny * depth, 3)],
        [round(x1 + nx * depth, 3), round(y1 + ny * depth, 3)],
    ]


# Robot footprint width including padding (see nav2_real.yaml). A region
# narrower than this cannot contain the robot, so it can never be the answer
# to "which room am I in" and is almost certainly a misdraw.
ROBOT_WIDTH_M = 0.66


def too_small_warning(rect, min_side=ROBOT_WIDTH_M):
    """Warn when a drawn rectangle is too small to be a room.

    The third click only supplies depth, so landing it near the line through
    the first two produces a sliver: a real session produced a 1.19 x 0.11 m
    "room", which passed every other check and was saved. Anything the robot
    cannot stand inside is a misdraw, not a room.
    """
    if not rect:
        return None
    a = math.dist(rect[0], rect[1])
    b = math.dist(rect[1], rect[2])
    short = min(a, b)
    if short >= min_side:
        return None
    return (f"this rectangle is {a:.2f} x {b:.2f} m -- its short side is "
            f"under the robot's own width ({min_side:.2f} m), so the robot "
            "cannot stand in it. The third click probably landed near the "
            "line through the first two; redraw it well off to one side.")


def rectangle_warning(rect):
    """The most important thing wrong with a drawn rectangle, or None.

    Size first: a sliver is always a mistake, whereas a skewed angle may
    still be usable.
    """
    return too_small_warning(rect) or baseline_skew_warning(rect)


def baseline_skew_warning(rect, click_error=0.05):
    """Warn when the first two clicks were too close together to fix the angle.

    Three clicks determine a rectangle exactly, but the whole rotation comes
    from the p1 -> p2 baseline, so a short baseline amplifies click error
    into a large skew at the opposite side. With a 5 cm click error and a 4 m
    deep room: a 0.3 m baseline puts the far corner 65 cm out, 1 m puts it
    20 cm out, 2 m puts it 10 cm out.

    The rectangle is still returned and used -- it is the operator's call,
    and the outline is drawn on the map where a bad angle is obvious. This
    only says so out loud, because the failure is a slowly-wrong room rather
    than an error.

    Returns a message, or None if the proportions are fine.
    """
    if not rect:
        return None
    base = math.dist(rect[0], rect[1])
    depth = math.dist(rect[1], rect[2])
    if base <= 0 or depth <= 0 or base >= depth / 2:
        return None
    skew = depth * click_error / base
    return (f"the two wall clicks were only {base:.2f} m apart for a "
            f"{depth:.2f} m deep room -- a {click_error * 100:.0f} cm click "
            f"error skews the far side by about {skew * 100:.0f} cm. "
            "Redraw with the first two clicks as far apart as the wall allows.")


def centroid(pts):
    """Mean of the corners -- a reasonable default goal point inside a room."""
    if not pts:
        return None
    return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))


def describe(room):
    """Short human-readable region description, for GUIs and logs."""
    pts = valid_polygon(room)
    return f"polygon({len(pts)})" if pts is not None else "NO REGION"

def nearest_room(rooms, x, y, max_m):
    """The zone a point belongs to, allowing for projection error.

    Returns (name, snap_distance_m). `snap_distance_m` is 0.0 when the point is
    genuinely inside the polygon, positive when it fell outside and was
    attributed to the nearest zone within `max_m`, and the name is None when
    nothing is that close.

    Why this exists. An object standing well inside a zone can still project
    outside it: the mount has an unmeasured tilt, the depth grid quantises
    range, and together those are worth a few tens of centimetres. Measured
    2026-09-09, a chair placed in A came out 7.5 cm past A's edge and was
    filed under no zone at all -- which drops it from the inventory entirely
    and breaks the trial, a worse error than putting it in A.

    Why it is BOUNDED, and tightly. Snapping without a limit turns this back
    into the radius test that object_map_projector exists to replace: a
    detection three metres from every zone would be filed under one of them,
    writing a fact into the inventory that nothing observed. `max_m` should
    be about the size of the projection error and no larger. It cannot be
    derived from the gaps between zones -- these four nearly touch, the
    closest pair 8.6 cm apart -- so a point in the seam between two zones is
    genuinely ambiguous and goes to whichever is nearer, which is the right
    answer for a boundary case either way.

    The caller is expected to record the returned distance. An object that had
    to be snapped 30 cm is a different kind of evidence from one that was
    inside, and the trial log should be able to tell them apart afterwards.
    """
    inside = room_containing(rooms, x, y)
    if inside is not None:
        return inside, 0.0
    best, best_d = None, float(max_m)
    for name, room in (rooms or {}).items():
        poly = valid_polygon(room)
        if not poly or len(poly) < 3:
            continue
        d = min(_point_segment_distance((x, y), poly[i], poly[(i + 1) % len(poly)])
                for i in range(len(poly)))
        if d <= best_d:
            best, best_d = name, d
    return (best, round(best_d, 3)) if best else (None, None)


def _point_segment_distance(p, a, b):
    px, py = p
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    if dx == 0.0 and dy == 0.0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))
