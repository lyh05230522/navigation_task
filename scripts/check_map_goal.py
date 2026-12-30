#!/usr/bin/env python3
"""核验任务一目标点在 rmuc_2025 地图中的自由/空旷程度。

用法：
  python3 scripts/check_map_goal.py
  python3 scripts/check_map_goal.py --goal 5 0 --origin -3.58 -9.44 0 --resolution 0.05
"""

import argparse
import os

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--map",
        default=os.path.expanduser(
            "~/ros2_ws/src/pb2025_sentry_nav/pb2025_nav_bringup/map/simulation/rmuc_2025.pgm"
        ),
        help="rmuc_2025.pgm 路径",
    )
    ap.add_argument("--goal", nargs=2, type=float, default=[5.0, 0.0], metavar=("X", "Y"))
    ap.add_argument("--origin", nargs=3, type=float, default=[-3.58, -9.44, 0.0], metavar=("X", "Y", "YAW"))
    ap.add_argument("--resolution", type=float, default=0.05)
    args = ap.parse_args()

    with open(args.map, "rb") as f:
        magic = f.readline().strip()
        tokens = []
        while len(tokens) < 3:
            line = f.readline()
            if line.startswith(b"#"):
                continue
            tokens += line.split()
        w, h, maxval = map(int, tokens[:3])
        img = np.frombuffer(f.read(), dtype=np.uint8)[: w * h].reshape(h, w)

    ox, oy = args.origin[0], args.origin[1]
    res = args.resolution
    gx, gy = args.goal
    col = int(round((gx - ox) / res))
    row_b = int(round((gy - oy) / res))
    row = h - 1 - row_b
    value = int(img[row, col])

    ys, xs = np.where(img == 0)
    mx = ox + (xs + 0.5) * res
    my = oy + ((h - 1 - ys) + 0.5) * res
    d = np.hypot(mx - gx, my - gy)
    i = int(d.argmin())

    print(f"map={args.map}")
    print(f"header={magic.decode()} {w}x{h} maxval={maxval}")
    print(f"goal=({gx}, {gy}) pixel(row,col)=({row}, {col}) value={value}")
    print(f"nearest_occupied={float(d[i]):.3f} m at ({float(mx[i]):.3f}, {float(my[i]):.3f})")


if __name__ == "__main__":
    main()
