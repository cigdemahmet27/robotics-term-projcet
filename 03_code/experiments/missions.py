#!/usr/bin/env python3
"""Mission results (E4, E5, v_safe) with TRUE contacts from the cage sensor (protocol: ../EXPERIMENTS.md).

  python3 experiments/missions.py collect OUT.csv DIR [DIR ...]    one row per flight
"""
import csv
import glob
import json
import os
import re
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np


def row(d):
    name = os.path.basename(d)
    m = re.fullmatch(r"(S\d-\d+)_(?:(b1|c1)_)?(permanent|c2)(?:_tau(\d+))?_s(\d+)", name)
    s = json.load(open(d + "/summary.json"))
    z = np.load(d + "/telemetry.npz")
    con, odom, al = z["contacts"], z["odom"], z["collision_events"]
    con = con[np.argsort(con[:, 0])]
    start = odom[np.argmax(odom[:, 3] > 1.0), 0]
    con = con[con[:, 0] >= start]
    ev = []
    for r in con:
        if ev and r[0] - ev[-1][1] <= 0.5:
            ev[-1][1] = r[0]
        else:
            ev.append([r[0], r[0], r[1:3]])
    rep = sum(any(np.linalg.norm(e[2] - q[2]) <= 0.5 for q in ev[:i]) for i, e in enumerate(ev))
    t = np.sort(al[:, 0])
    t = t[t >= start]
    false = sum(not any(e[0] - 0.05 <= a <= e[1] + 2.0 for e in ev) for a in t)
    missed = sum(not np.any((t >= e[0] - 0.05) & (t <= e[0] + 2.0)) for e in ev)
    return dict(group=os.path.basename(os.path.dirname(d)), world=m[1], detector=m[2] or "oracle", memory=m[3], seed=int(m[5]),
                goal=int(s["goal_reached"]), time_to_goal=300.0 if s["time_to_goal"] is None else s["time_to_goal"], legs=s["legs"],
                contacts=len(ev), repeat_contacts=rep, touch_s=round(sum(e[1] - e[0] for e in ev), 2),
                longest_touch_s=round(max((e[1] - e[0] for e in ev), default=0), 2), missed=missed, alarms=len(t), false_alarms=int(false),
                blocked_s=s["blocked_time"], phantom_m3s=s["phantom_m3s"], wall_hits=s["wall_hits"], crashed=int(s["crashed"]),
                max_tilt=s["max_tilt_deg"], hours=round((odom[-1, 0] - start) / 3600, 4), rtf=s["rtf"])


if __name__ == "__main__":
    out, dirs = sys.argv[2], sys.argv[3:]
    paths = sorted(os.path.dirname(p) for d in dirs for p in glob.glob(d + "/*/summary.json"))
    with ProcessPoolExecutor(6) as ex:
        rows = list(ex.map(row, paths))
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys())
        w.writeheader()
        w.writerows(rows)
    print(len(rows), "flights ->", out)
    keys = ["goal", "time_to_goal", "legs", "contacts", "repeat_contacts", "touch_s", "missed", "false_alarms", "blocked_s", "phantom_m3s", "wall_hits", "crashed"]
    print("group set detector memory n " + " ".join(keys))
    for g in sorted({(r["group"], r["world"][:2], r["detector"], r["memory"]) for r in rows}):
        sub = [r for r in rows if (r["group"], r["world"][:2], r["detector"], r["memory"]) == g]
        print(*g, len(sub), *[f"{np.mean([r[k] for r in sub]):.2f}" for k in keys])
