#!/usr/bin/env python3
"""Draw rooms by dragging boxes on the saved map.

The RViz route wants three clicks with the Publish Point tool, in a view whose
fixed frame is not the frame the coordinates are stored in, while the map slides
under the cursor at every loop closure. It works, but it is fiddly, and a
misplaced third click silently produces a sliver instead of a room.

Here the saved map is just an image with a known origin and resolution, so a
dragged box converts straight to map coordinates. You can see the walls you are
drawing against, nothing moves while you work, and the robot does not need to be
switched on.

    scripts/draw_rooms.py                          # maps/office
    scripts/draw_rooms.py ~/g1_isaac_nav_ws/maps/lab

  drag           a new room (asks for a name)
  r / R          rotate the selected room, for a room that is not square to the map
  click a room   select it
  delete         remove the selected room
  s              save to rooms.yaml
  q              quit

A dragged box is axis-aligned with the map. Real rooms often are not, so `r`
rotates the selected one; the outline is stored as four corners either way, and
the goal point always sits at the centre.
"""
import argparse
import math
import pathlib
import sys

import numpy as np
import yaml

WS = pathlib.Path(__file__).resolve().parent.parent
ROOMS = WS / "src/g1_isaac_nav/config/rooms.yaml"

HEADER = """# Named rooms. Drawn with scripts/draw_rooms.py on the saved map.
#
# Coordinates are in the FROZEN map frame -- only meaningful against the map
# they were drawn on. x, y, yaw is the goal point (where "go to this room"
# walks to); polygon is the region (which floor area counts as being IN it,
# used for /g1_nav/current_room). See room_geometry.py.
"""


def load_map(base):
    base = pathlib.Path(base)
    meta = yaml.safe_load((base.with_suffix(".yaml")).read_text())
    img_path = base.parent / meta["image"]
    from PIL import Image
    img = np.array(Image.open(img_path))
    return img, float(meta["resolution"]), meta["origin"][:2]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map", nargs="?", default=str(WS / "maps/office"),
                    help="map base path, without extension")
    a = ap.parse_args()

    try:
        img, res, origin = load_map(a.map)
    except Exception as e:
        print(f"  cannot read map {a.map}: {e}")
        return 1
    h, w = img.shape[:2]
    ox, oy = origin

    import matplotlib.pyplot as plt
    from matplotlib.widgets import RectangleSelector
    from matplotlib.patches import Polygon as MplPolygon

    def px2map(cx, cy):
        """Image column/row -> map metres. Rows run the other way."""
        return ox + cx * res, oy + (h - 1 - cy) * res

    rooms = {}
    existing = {}
    if ROOMS.exists():
        existing = (yaml.safe_load(ROOMS.read_text()) or {}).get("rooms", {}) or {}

    fig, ax = plt.subplots(figsize=(11, 9))
    ax.imshow(img, cmap="gray", origin="upper")
    ax.set_title("drag = new room   r/R = rotate   del = remove   s = save   q = quit")
    ax.set_xticks([]); ax.set_yticks([])

    patches, labels = {}, {}
    selected = [None]

    def redraw():
        for p in patches.values():
            p.remove()
        for t in labels.values():
            t.remove()
        patches.clear(); labels.clear()
        for name, r in rooms.items():
            pts = [((x - ox) / res, h - 1 - (y - oy) / res) for x, y in r["polygon"]]
            sel = (name == selected[0])
            poly = MplPolygon(pts, closed=True, fill=True,
                              facecolor=("tab:orange" if sel else "tab:cyan"),
                              alpha=0.30, edgecolor=("tab:orange" if sel else "tab:cyan"),
                              linewidth=2.0)
            ax.add_patch(poly); patches[name] = poly
            cx = sum(p[0] for p in pts) / 4; cy = sum(p[1] for p in pts) / 4
            labels[name] = ax.text(cx, cy, name, ha="center", va="center",
                                   fontsize=11, weight="bold", color="black")
        fig.canvas.draw_idle()

    for name, r in existing.items():
        poly = r.get("polygon")
        if poly and len(poly) == 4:
            rooms[name] = {"x": r["x"], "y": r["y"], "yaw": r.get("yaw", 0.0),
                           "polygon": [list(map(float, p)) for p in poly]}
    if rooms:
        print(f"  loaded {len(rooms)} existing room(s): {sorted(rooms)}")
    redraw()

    def on_drag(eclick, erelease):
        x0, y0 = eclick.xdata, eclick.ydata
        x1, y1 = erelease.xdata, erelease.ydata
        if None in (x0, y0, x1, y1):
            return
        if abs(x1 - x0) * res < 0.5 or abs(y1 - y0) * res < 0.5:
            print("  too small to be a room (under 0.5 m); ignored")
            return
        corners = [px2map(x0, y0), px2map(x1, y0), px2map(x1, y1), px2map(x0, y1)]
        cx = sum(c[0] for c in corners) / 4
        cy = sum(c[1] for c in corners) / 4
        name = input("  name for this room: ").strip()
        if not name:
            print("  no name, discarded")
            return
        rooms[name] = {"x": round(cx, 3), "y": round(cy, 3), "yaw": 0.0,
                       "polygon": [[round(px, 3), round(py, 3)] for px, py in corners]}
        selected[0] = name
        wm = math.dist(corners[0], corners[1]); hm = math.dist(corners[1], corners[2])
        print(f"  {name}: {wm:.2f} x {hm:.2f} m, centre ({cx:.2f}, {cy:.2f})")
        redraw()

    sel = RectangleSelector(ax, on_drag, useblit=False, button=[1],
                            minspanx=5, minspany=5, spancoords="pixels",
                            interactive=False)

    def rotate(name, deg):
        r = rooms[name]
        c = (r["x"], r["y"]); t = math.radians(deg)
        ct, st = math.cos(t), math.sin(t)
        r["polygon"] = [[round(c[0] + (px - c[0]) * ct - (py - c[1]) * st, 3),
                         round(c[1] + (px - c[0]) * st + (py - c[1]) * ct, 3)]
                        for px, py in r["polygon"]]
        r["yaw"] = round((r["yaw"] + math.radians(deg)) % (2 * math.pi), 4)

    def on_key(ev):
        if ev.key == "q":
            plt.close(fig)
        elif ev.key == "s":
            ROOMS.write_text(HEADER + yaml.safe_dump({"rooms": rooms},
                                                     default_flow_style=False,
                                                     sort_keys=True))
            print(f"  saved {len(rooms)} room(s) -> {ROOMS}")
        elif ev.key in ("delete", "backspace"):
            if not selected[0]:
                print("  nothing selected -- click inside a room first")
            else:
                print(f"  removed {selected[0]}  ('s' writes it to rooms.yaml)")
                rooms.pop(selected[0], None); selected[0] = None; redraw()
        elif ev.key in ("r", "R") and selected[0]:
            rotate(selected[0], 5 if ev.key == "r" else -5)
            redraw()

    def inside(poly, x, y):
        """True if (x, y) is in the polygon. Ray cast, not a bounding box.

        The bounding-box test this replaced picked whichever room came first
        in the dict whose *box* contained the click. These rooms are irregular
        shares of a floor that sits about 10 degrees off the map axes, so
        their boxes overlap heavily: clicking inside D selected A, and delete
        then removed the wrong room -- or appeared to do nothing at all where
        the click landed.
        """
        n = len(poly)
        hit = False
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                hit = not hit
        return hit

    def on_click(ev):
        if ev.inaxes is not ax or ev.xdata is None:
            return
        mx, my = px2map(ev.xdata, ev.ydata)
        for name, r in rooms.items():
            if inside([tuple(q) for q in r["polygon"]], mx, my):
                selected[0] = name
                print(f"  selected {name}  (delete removes it, then 's' saves)")
                redraw()
                return
        # Saying nothing here reads as "the click did not register", which is
        # what sends an operator looking for a broken delete key.
        selected[0] = None
        print(f"  ({mx:.2f}, {my:.2f}) is not inside any room -- nothing selected")
        redraw()

    fig.canvas.mpl_connect("key_press_event", on_key)
    fig.canvas.mpl_connect("button_press_event", on_click)
    print("  drag a box to make a room. 's' saves, 'q' quits.")
    plt.show()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
