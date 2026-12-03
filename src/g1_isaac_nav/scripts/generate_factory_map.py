#!/usr/bin/env python3
"""Generate a ROS occupancy map from Full Warehouse collider bounds."""

import argparse
from pathlib import Path

from isaaclab.app import AppLauncher


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument(
    "--usd",
    default="/home/junhyun/Downloads/isaac_env/Simple_Warehouse/full_warehouse.usd",
)
parser.add_argument("--output", default=str(Path(__file__).parents[1] / "maps" / "g1_factory"))
parser.add_argument("--resolution", type=float, default=0.10)
parser.add_argument("--xmin", type=float, default=-28.5)
parser.add_argument("--xmax", type=float, default=8.5)
parser.add_argument("--ymin", type=float, default=-41.9)
parser.add_argument("--ymax", type=float, default=33.9)
parser.add_argument("--zmin", type=float, default=0.12)
parser.add_argument(
    "--zmax",
    type=float,
    default=1.40,
    help="Highest collider point projected into the 2D map; excludes clear overhead fixtures.",
)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.headless = True

app_launcher = AppLauncher(args)
simulation_app = app_launcher.app

import numpy as np
from pxr import Usd, UsdGeom, UsdPhysics


def save_ros_map(grid: np.ndarray) -> None:
    output = Path(args.output).expanduser().resolve()
    output.parent.mkdir(parents=True, exist_ok=True)

    # ROS map_server expects the first image row to be the largest world-y value.
    pixels = np.where(np.flipud(grid), 0, 254).astype(np.uint8)
    pgm_path = output.with_suffix(".pgm")
    with pgm_path.open("wb") as stream:
        stream.write(f"P5\n{pixels.shape[1]} {pixels.shape[0]}\n255\n".encode("ascii"))
        stream.write(pixels.tobytes())

    yaml_path = output.with_suffix(".yaml")
    yaml_path.write_text(
        "\n".join(
            [
                f"image: {pgm_path.name}",
                "mode: trinary",
                f"resolution: {args.resolution:.6f}",
                f"origin: [{args.xmin:.6f}, {args.ymin:.6f}, 0.0]",
                "negate: 0",
                "occupied_thresh: 0.65",
                "free_thresh: 0.25",
                "",
            ]
        ),
        encoding="utf-8",
    )
    print(f"[MAP] wrote {pgm_path} and {yaml_path}", flush=True)


def main() -> None:
    if not Path(args.usd).is_file():
        raise FileNotFoundError(f"Full Warehouse USD not found: {args.usd}")

    width = int(np.ceil((args.xmax - args.xmin) / args.resolution))
    height = int(np.ceil((args.ymax - args.ymin) / args.resolution))
    grid = np.zeros((height, width), dtype=np.bool_)
    stage = Usd.Stage.Open(args.usd)
    if stage is None:
        raise RuntimeError(f"Could not open USD stage: {args.usd}")
    cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy],
        useExtentsHint=True,
    )
    colliders = [
        prim
        for prim in stage.Traverse()
        if prim.IsA(UsdGeom.Boundable)
        and UsdPhysics.CollisionAPI(prim)
        and UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is not False
    ]
    print(
        f"[MAP] projecting {len(colliders)} collider bounds into {width} x {height} "
        f"cells at {args.resolution:.2f} m over z=[{args.zmin:.2f}, {args.zmax:.2f}]",
        flush=True,
    )
    used = 0
    overhead_excluded = 0
    for index, prim in enumerate(colliders):
        box = cache.ComputeWorldBound(prim).ComputeAlignedBox()
        lower = np.asarray(box.GetMin(), dtype=np.float64)
        upper = np.asarray(box.GetMax(), dtype=np.float64)
        if not np.isfinite(lower).all() or not np.isfinite(upper).all():
            continue
        if lower[2] > args.zmax:
            overhead_excluded += 1
            continue
        if upper[2] < args.zmin:
            continue
        col0 = max(0, int(np.floor((lower[0] - args.xmin) / args.resolution)))
        col1 = min(width, int(np.ceil((upper[0] - args.xmin) / args.resolution)))
        row0 = max(0, int(np.floor((lower[1] - args.ymin) / args.resolution)))
        row1 = min(height, int(np.ceil((upper[1] - args.ymin) / args.resolution)))
        if col0 < col1 and row0 < row1:
            grid[row0:row1, col0:col1] = True
            used += 1
        if index % 500 == 0:
            print(f"[MAP] collider {index}/{len(colliders)}", flush=True)

    origin_col = int((0.0 - args.xmin) / args.resolution)
    origin_row = int((0.0 - args.ymin) / args.resolution)
    origin_occupied = bool(grid[origin_row, origin_col])
    print(
        f"[MAP] used {used} colliders; excluded {overhead_excluded} overhead-only colliders; "
        f"occupied {int(grid.sum())}/{grid.size} cells; "
        f"origin occupied={origin_occupied}",
        flush=True,
    )
    save_ros_map(grid)
    simulation_app.close()


if __name__ == "__main__":
    main()
