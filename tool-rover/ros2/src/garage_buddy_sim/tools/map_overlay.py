"""Draws a SLAM map from rover_tour --snap over the garage plan, to see what the lidar found (2026-12-14).

The map's black cells are what the lidar hit at 116 mm; the plan's outlines are what is really there. Where an outline
has no black inside it (the cars, the Levrack shelves, the hoist), the lidar saw under or past it.

Run:  python tool-rover/ros2/src/garage_buddy_sim/tools/map_overlay.py DIR [OUT.png]
      DIR holds map.pgm and map.yaml (rover_tour --snap DIR); OUT defaults to tool-rover/ros2/docs/garage_map.png
"""
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make_garage_world as g  # noqa: E402


def read_pgm(path):
    d = open(path, "rb").read()
    parts, i = [], 0
    while len(parts) < 4:                                   # P5, width, height, maxval
        while d[i:i + 1].isspace():
            i += 1
        j = i
        while not d[j:j + 1].isspace():
            j += 1
        parts.append(d[i:j])
        i = j
    w, h = int(parts[1]), int(parts[2])
    px = d[i + 1:i + 1 + w * h]
    return w, h, px


def main():
    src = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.normpath(os.path.join(g.PKG, "..", "..", "docs", "garage_map.png"))
    w, h, px = read_pgm(os.path.join(src, "map.pgm"))
    y = open(os.path.join(src, "map.yaml")).read()
    res = float(y.split("resolution:")[1].split()[0])
    ox, oy = [float(v) for v in y.split("origin: [")[1].split("]")[0].split(",")[:2]]
    home = json.loads(y.split("in the world: ")[1].strip())
    hx, hy, hyaw = home["x"], home["y"], home["yaw"]
    c, s = math.cos(hyaw), math.sin(hyaw)

    occ_x, occ_y, free_x, free_y = [], [], [], []
    for row in range(h):
        for col in range(w):
            v = px[row * w + col]
            if v == 205:
                continue
            mx = ox + (col + 0.5) * res                     # PGM row 0 is the map's top (+y) edge
            my = oy + (h - row - 0.5) * res
            wx, wy = hx + mx * c - my * s, hy + mx * s + my * c
            ix, iy = (wx + g.S / 2) / g.IN, (wy + g.S / 2) / g.IN
            (occ_x if v == 0 else free_x).append(ix)
            (occ_y if v == 0 else free_y).append(iy)

    fig, ax = plt.subplots(figsize=(9, 9), dpi=110)
    ax.scatter(free_x, free_y, s=1.2, c="#d8e8d8", marker="s", linewidths=0, label="seen free")
    ax.scatter(occ_x, occ_y, s=2.5, c="k", marker="s", linewidths=0, label="lidar hit (116 mm up)")
    ax.add_patch(Rectangle((0, 0), g.SIDE, g.SIDE, fill=False, lw=1, ec="0.5", ls="--"))
    for name, label, (x0, x1, y0, y1), col, low in g.footprints():
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec=col, lw=1.6))
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, label.replace("_", "\n", 1), ha="center", va="center", fontsize=7, color=col)
    ax.plot(g.DOCK[0], g.DOCK[1], "o", color="tab:blue", ms=7, label="dock")
    ax.set_xlim(-24, g.SIDE + 24)
    ax.set_ylim(-20, g.SIDE + 14)
    ax.set_aspect("equal")
    ax.set_xticks(range(0, g.SIDE + 1, 24))
    ax.set_yticks(range(0, g.SIDE + 1, 24))
    ax.tick_params(labelsize=7)
    ax.grid(alpha=0.2)
    ax.set_title("SLAM map after rover_tour (black) over the garage plan (outlines), inches", fontsize=9)
    from matplotlib.lines import Line2D
    keys = [Line2D([], [], ls="", marker="s", ms=6, color="#d8e8d8", label="seen free"),
            Line2D([], [], ls="", marker="s", ms=6, color="k", label="lidar hit (116 mm up)"),
            Line2D([], [], ls="", marker="o", ms=7, color="tab:blue", label="dock")]
    ax.legend(handles=keys, loc="upper center", bbox_to_anchor=(0.5, -0.04), ncol=3, fontsize=8, frameon=False)
    fig.savefig(out, bbox_inches="tight")
    print(f"{len(occ_x)} hit cells, {len(free_x)} free cells -> {out}")


if __name__ == "__main__":
    main()
