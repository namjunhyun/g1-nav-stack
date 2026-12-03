#!/usr/bin/env python3
"""Is the robot where slam_toolbox says it is? And if not, where is it?

This failure is invisible. On 2026-09-08 the stack reported the robot 1.6 m
away and rotated 98 degrees from where it stood, held that pose with 0.6 cm of
jitter, and the walls looked fine in RViz. The room is near-rectangular, so a
quarter-turn lock costs the scan matcher almost nothing -- an earlier session
logged a 163 degree version of the same thing.

Nothing in the stack scores its own fit, so this does:

    fit = the fraction of laser returns that land on a wall in the saved map
          (within 10 cm)

    >= 80%   localised
    <= 40%   locked onto the wrong pose; the number is confident and wrong

    scripts/check_localization.py           score the current pose
    scripts/check_localization.py --search  also find the pose that fits best
    scripts/check_localization.py --fix     find it, publish it, re-score

`--fix` is not the same act as dragging a 2D Pose Estimate arrow in RViz.
Injecting a GUESS makes things worse -- measured 1.24 -> 8.05 -> 9.26 degrees
of error over three tries on 2026-09-07, each injection landing in a worse
basin. What makes this safe is that the pose was found by a global search and
scored first, and that the result is scored again afterwards. Never publish a
pose you have not scored.
"""
import argparse
import math
import pathlib
import time

import numpy as np
import rclpy
import rclpy.executors
import yaml
from PIL import Image
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

WS = pathlib.Path("/home/junhyun/g1_isaac_nav_ws")
TOLERANCE_M = 0.10          # a return this close to a mapped wall counts as a hit
GOOD, BAD = 80.0, 40.0


def load_map(base):
    meta = yaml.safe_load((WS / "maps" / f"{base}.yaml").read_text())
    img = np.array(Image.open(WS / "maps" / meta["image"]).convert("L"))
    res = float(meta["resolution"])
    ox, oy = meta["origin"][0], meta["origin"][1]
    p = (img / 255.0) if int(meta.get("negate", 0)) else (1.0 - img / 255.0)
    occ = p > float(meta.get("occupied_thresh", 0.65))
    # Dilate once instead of testing a neighbourhood per beam per pose: the
    # search evaluates ~50k poses and the inner loop has to be one lookup.
    k = int(round(TOLERANCE_M / res))
    pad = occ.copy()
    for dy in range(-k, k + 1):
        for dx in range(-k, k + 1):
            pad |= np.roll(np.roll(occ, dy, 0), dx, 1)
    return pad, res, ox, oy


class Loc(Node):
    def __init__(self):
        super().__init__("check_localization")
        self.scans = []
        self.create_subscription(LaserScan, "/scan",
                                 lambda m: self.scans.append(m), 10)
        self.pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10)
        self.buf = Buffer()
        TransformListener(self.buf, self)

    def spin(self, secs):
        end = time.time() + secs
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def pose(self):
        try:
            t = self.buf.lookup_transform(
                "map", "base_link", rclpy.time.Time()).transform
        except Exception:
            return None
        q = t.rotation
        return (t.translation.x, t.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y),
                           1 - 2 * (q.y * q.y + q.z * q.z)))

    def points(self, max_range=8.0, stride=2):
        """The latest scan as body-frame xy, thinned. Far returns are dropped:
        past 8 m a small angular error moves the endpoint further than the
        tolerance, so they add noise to the score rather than evidence."""
        sc = self.scans[-1]
        out = []
        for i, r in enumerate(sc.ranges):
            if sc.range_min < r < min(sc.range_max, max_range) and math.isfinite(r):
                a = sc.angle_min + i * sc.angle_increment
                out.append((r * math.cos(a), r * math.sin(a)))
        return np.array(out[::stride])

    def publish(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z = math.sin(yaw / 2)
        m.pose.pose.orientation.w = math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.02
        m.pose.covariance[35] = 0.01
        for _ in range(4):
            m.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(m)
            self.spin(0.4)


def scorer(pad, res, ox, oy, pts):
    H, W = pad.shape

    def fit(x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        mx = x + pts[:, 0] * c - pts[:, 1] * s
        my = y + pts[:, 0] * s + pts[:, 1] * c
        px = ((mx - ox) / res).astype(int)
        py = (H - 1 - ((my - oy) / res)).astype(int)
        ok = (px >= 0) & (px < W) & (py >= 0) & (py < H)
        return pad[py[ok], px[ok]].mean() * 100 if ok.sum() else 0.0
    return fit


def search(fit, around=(0.0, 0.0), span=0.6, prior=None, band=3.0):
    """Coarse full-circle sweep, then refine. The sweep is over the whole
    circle on purpose: the failure being looked for IS a rotation.

    `prior` breaks ties towards a pose already believed. Taking the plain
    argmax over the whole circle has no notion of where the robot was, and
    this room scores well at more than one orientation: on 2026-09-12 a
    belief that was 27% was replaced by one 124 degrees away that scored
    96.5%, which read as the tool rotating a robot that had not moved. When
    several poses fit almost equally, the one nearest what was already
    believed is the better answer, and when the robot really is lost the
    prior is far from everything and the band is empty anyway.

    `band` is how many points below the best a candidate may score and still
    count as "almost equally". Within it, distance to the prior decides.
    """
    cands = []
    for deg in range(0, 360, 3):
        yaw = math.radians(deg)
        for dx in np.arange(around[0] - span, around[0] + span + 1e-9, span / 2):
            for dy in np.arange(around[1] - span, around[1] + span + 1e-9, span / 2):
                cands.append((fit(dx, dy, yaw), dx, dy, yaw))
    top = max(c[0] for c in cands)
    near = [c for c in cands if c[0] >= top - band]
    if prior is not None:
        def cost(c):
            dyaw = abs((c[3] - prior[2] + math.pi) % (2 * math.pi) - math.pi)
            return math.hypot(c[1] - prior[0], c[2] - prior[1]) + dyaw
        best = min(near, key=cost)
        if best[0] < top - 1e-9:
            print(f"  (전역 최고 {top:.1f}% 대신, 현재 믿음에 가까운 "
                  f"{best[0]:.1f}% 를 택함 -- {len(near)}개가 {band:.0f}%p 안에 있음)")
    else:
        best = max(cands, key=lambda c: c[0])
    f, bx, by, byaw = best
    for _ in range(3):
        for deg in np.arange(math.degrees(byaw) - 4, math.degrees(byaw) + 4.01, 0.8):
            for dx in np.arange(bx - 0.24, bx + 0.241, 0.08):
                for dy in np.arange(by - 0.24, by + 0.241, 0.08):
                    v = fit(dx, dy, math.radians(deg))
                    if v > f:
                        f, bx, by, byaw = v, dx, dy, math.radians(deg)
    return f, bx, by, byaw


def verdict(f):
    if f >= GOOD:
        return "정상"
    if f <= BAD:
        return "잘못 물림"
    return "의심"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="lab2")
    ap.add_argument("--search", action="store_true")
    ap.add_argument("--fix", action="store_true")
    # The operator knows where the robot is; the score does not always.
    #
    # `--fix` refuses to act when the current belief scores above GOOD, which
    # is right when the score means what it says. In this room it does not
    # always: several poses metres apart fit the walls nearly as well, and on
    # 2026-09-12 a belief 2.5 m from the taped mark scored 81% and was left
    # alone as "normal" while the robot stood on the mark. No amount of
    # scoring fixes that -- the missing fact is one only the operator has.
    #
    # `--at START` supplies it: search near that room's own coordinates
    # instead of over the whole map, and inject what is found without asking
    # the score for permission.
    ap.add_argument("--at", metavar="ROOM",
                    help="the robot is standing at this room; localise there")
    a = ap.parse_args()

    rclpy.init()
    n = Loc()
    n.spin(6.0)
    if not n.scans:
        print("  /scan 이 없습니다. 라이다와 스택이 떠 있습니까?")
        return 1
    if n.pose() is None:
        print("  map -> base_link 변환이 없습니다.")
        return 1

    pad, res, ox, oy = load_map(a.map)
    fit = scorer(pad, res, ox, oy, n.points())
    cur = n.pose()
    f_cur = fit(*cur)
    print(f"  현재 자세  ({cur[0]:+.3f}, {cur[1]:+.3f}, "
          f"{math.degrees(cur[2]):+.1f}deg)   적합도 {f_cur:.1f}%  {verdict(f_cur)}")

    if not (a.search or a.fix or a.at):
        if f_cur < GOOD:
            print(f"  --search 로 맞는 자세를 찾고, --fix 로 고칩니다.")
        return 0 if f_cur >= GOOD else 1

    if a.at:
        import yaml as _yaml
        rooms = (_yaml.safe_load(pathlib.Path(
            "/home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav/config/rooms.yaml"
        ).read_text()) or {}).get("rooms", {})
        if a.at not in rooms:
            print(f"  rooms.yaml 에 {a.at} 이 없습니다. 아는 방: {sorted(rooms)}")
            return 1
        r = rooms[a.at]
        anchor = (float(r["x"]), float(r["y"]))
        print(f"  {a.at} ({anchor[0]:+.2f}, {anchor[1]:+.2f}) 부근만 탐색합니다 "
              f"-- 조작자가 위치를 단언했으므로 점수로 거부하지 않습니다.")
        f_best, bx, by, byaw = search(fit, around=anchor, span=0.5)
        print(f"  최적 자세  ({bx:+.3f}, {by:+.3f}, "
              f"{math.degrees(byaw):+.1f}deg)   적합도 {f_best:.1f}%")
        n.publish(bx, by, byaw)
        n.spin(12.0)
        after = n.pose()
        fit2 = scorer(pad, res, ox, oy, n.points())
        f_after = fit2(*after)
        print(f"  주입 후    ({after[0]:+.3f}, {after[1]:+.3f}, "
              f"{math.degrees(after[2]):+.1f}deg)   적합도 {f_after:.1f}%  {verdict(f_after)}")
        return 0 if f_after >= GOOD else 1

    print("  전역 탐색 중 (한 바퀴 전부) ...")
    f_best, bx, by, byaw = search(fit, prior=cur)
    print(f"  최적 자세  ({bx:+.3f}, {by:+.3f}, "
          f"{math.degrees(byaw):+.1f}deg)   적합도 {f_best:.1f}%")

    if not a.fix:
        return 0 if f_cur >= GOOD else 1
    if f_best < GOOD:
        print(f"  최적조차 {f_best:.1f}% 입니다. 자세 문제가 아니라 맵이 다른 방이거나")
        print("  방이 크게 바뀐 것입니다. 주입하지 않습니다.")
        return 1
    if f_cur >= GOOD:
        print("  이미 정상입니다. 건드리지 않습니다.")
        return 0

    n.publish(bx, by, byaw)
    n.spin(12.0)
    after = n.pose()
    fit2 = scorer(pad, res, ox, oy, n.points())
    f_after = fit2(*after)
    print(f"  주입 후    ({after[0]:+.3f}, {after[1]:+.3f}, "
          f"{math.degrees(after[2]):+.1f}deg)   적합도 {f_after:.1f}%  {verdict(f_after)}")
    if f_after < GOOD:
        print("  주입이 먹지 않았습니다. 스캔매칭이 다시 끌고 갔습니다 --")
        print("  로컬라이제이션을 재시작하고 (로봇을 테이프에 세운 채) 다시 재십시오.")
        return 1
    print("  복구됨.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
