#!/usr/bin/env python3
"""06_report/figures/worlds.pdf: top view of one test world per set, drawn from the generator."""
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

H = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(H, "../ros2_ws/src/bump_memory"))
from bump_memory.core.suite import ROOM as R, spec  # noqa: E402

plt.rcParams.update({"font.size": 8, "axes.titlesize": 9})
fig, axes = plt.subplots(1, 4, figsize=(12.5, 2.75), gridspec_kw=dict(wspace=.06))
for ax, (w, title) in zip(axes, (("S1-21", "S1: static glass"), ("S2-14", "S2: glass door that opens"),
                                 ("S3-16", "S3: wind, no contact"), ("S4-31", "S4: fixed-speed contact"))):
    s = spec(w)
    ax.add_patch(Rectangle((R["xmin"], R["ymin"]), R["xmax"] - R["xmin"], R["ymax"] - R["ymin"], fc="#f7f7f7", ec="#333333", lw=2))
    for q in s["walls"]:
        e = [R["ymin"]] + [y for o in sorted(q["openings"]) for y in o] + [R["ymax"]]
        for a, b in zip(e[::2], e[1::2]):
            ax.add_patch(Rectangle((q["x"] - .08, a), .16, b - a, color="#333333"))
    for p in s["panes"]:
        if "center" in p:
            (x, y), h, t = p["center"], p["width"] / 2, p["yaw"]
            ax.plot([x + math.sin(t) * h, x - math.sin(t) * h], [y - math.cos(t) * h, y + math.cos(t) * h], color="#2f9be0", lw=3, solid_capstyle="butt")
        else:
            ax.plot([p["x"]] * 2, [p["y0"], p["y1"]], color="#2f9be0", lw=3, ls="-" if p["opens"] is None else (0, (1.5, .7)), solid_capstyle="butt")
    if s.get("waypoints"):
        x, y = zip(*(s["waypoints"] + s["waypoints"][:1]))
        ax.plot(x, y, "o-", color="#888888", ms=3, lw=1)
        wx, wy, _ = s["wind"]["mean"]
        ax.annotate("", (3.5 + .45 * wx, 3.3 + .45 * wy) if wy < 0 else (3.5 + .45 * wx, 2.0 + .45 * wy), (3.5, 3.3 if wy < 0 else 2.0),
                    arrowprops=dict(arrowstyle="-|>", color="#f47230", lw=2))
    else:
        ax.plot(*s["goal"], "*", color="#2a9d4a", ms=11, zorder=3) if not s.get("approach") else ax.annotate(
            "", s["goal"], s["start"], arrowprops=dict(arrowstyle="-|>", color="#888888", lw=1.2, ls="--"))
    ax.plot(*s["start"], "o", color="#f47230", ms=7, zorder=3)
    ax.set(xlim=(-1.7, 8.7), ylim=(-2.7, 4.2), aspect="equal", xticks=[], yticks=[])
    ax.set_title(title, loc="left")
    for k in ax.spines.values():
        k.set_visible(False)
fig.savefig(os.path.join(H, "../../06_report/figures/worlds.pdf"), bbox_inches="tight", pad_inches=.03)
