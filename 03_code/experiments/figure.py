#!/usr/bin/env python3
"""e_results/results.png: E2, E3 and E5 in one figure (from the files in e_results/)."""
import csv
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

D = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../e_results/")
BLUE, ORANGE, AQUA, INK, INK2 = "#257de0", "#f47230", "#00b894", "#191919", "#666666"
plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#cccccc", "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
                     "axes.spines.top": False, "axes.spines.right": False, "text.color": INK, "axes.titlesize": 9.5, "axes.titlelocation": "left"})
fig, (a, b, c) = plt.subplots(1, 3, figsize=(12.5, 3.7), gridspec_kw=dict(wspace=.3))

R = json.load(open(D + "e2.json"))
speeds = [.1, .2, .3, .5, 1.0]
for k, (n, col, lab) in enumerate((("C1@5", BLUE, "C1"), ("B1@paper", ORANGE, "B1, 20 m/s² (paper)"), ("B1@5", AQUA, "B1, retuned"))):
    y = [np.mean([bool(h) and h["delay"] <= 1 for r in R if r["approach"]["speed"] == s for h in r["det"][n]["hits"][:1]]) * 100 for s in speeds]
    x = np.arange(5) + (k - 1) * .27
    a.bar(x, y, .24, color=col, label=lab)
    if n == "B1@paper":
        for i in (0, 1):
            a.text(x[i], y[i] + 1.5, f"{y[i]:.0f}", ha="center", fontsize=8)
a.set(xticks=range(5), xticklabels=speeds, xlabel="impact speed (m/s)", ylabel="contacts found within 1 s (%)", ylim=(0, 108))
a.set_title("E2: gentle contacts (60 per speed)", pad=30)
a.legend(frameon=False, fontsize=8, ncol=3, loc="lower left", bbox_to_anchor=(-.03, .99), handlelength=1, columnspacing=1)

R = json.load(open(D + "e3.json"))
gust = {"S3-14": 1.59, "S3-15": 2.27, "S3-16": 2.32, "S3-17": 1.50, "S3-18": 2.40, "S3-19": 1.88}
for n, col, m, lab in (("C1@5", BLUE, "o", "C1"), ("B1@5", AQUA, "s", "B1, retuned")):
    W = sorted(gust, key=gust.get)
    y = [sum(r["det"][n]["false_impact"] + r["det"][n]["false_stall"] for r in R if r["world"] == w) / sum(r["hours"] for r in R if r["world"] == w) for w in W]
    b.plot([gust[w] + (-.018 if n == "C1@5" else .018) for w in W], y, m, color=col, ms=8, mec="white", mew=1.5, label=lab, zorder=3, clip_on=False)
b.axhline(5, color=INK2, lw=1, ls="--")
b.text(1.45, 7, "target 5/h", color=INK2, fontsize=8)
b.axvspan(1.31, 2.23, color="#efefef", zorder=0, lw=0)
b.text(1.34, 88, "gusts seen in\ncalibration", color=INK2, fontsize=8, va="top")
b.set(xlabel="gust strength of the test world (std, m/s)", ylabel="false alarms per hour", xlim=(1.31, 2.5), ylim=(0, 95))
b.set_title("E3: false alarms, 10 h without contact", pad=30)
b.legend(frameon=False, fontsize=8, ncol=2, loc="lower left", bbox_to_anchor=(-.03, .99), handletextpad=.3)

rows = [r for r in csv.DictReader(open(D + "e5.csv")) if r["world"][:2] == "S2"]
W = sorted({r["world"] for r in rows}, reverse=True)
for i, w in enumerate(W):
    t = {d: np.mean([float(r["time_to_goal"]) for r in rows if r["world"] == w and r["detector"] == d]) for d in ("b1", "c1")}
    c.plot([t["b1"], t["c1"]], [i + .14, i - .14], color="#cccccc", lw=2, zorder=1)
    c.plot(t["b1"], i + .14, "s", color=ORANGE, ms=8, mec="white", mew=1.5, clip_on=False, zorder=2, label="B1 + permanent memory" if i == 0 else None)
    c.plot(t["c1"], i - .14, "o", color=BLUE, ms=8, mec="white", mew=1.5, clip_on=False, zorder=3, label="C1 + C2 (ours)" if i == 0 else None)
c.set(yticks=range(len(W)), yticklabels=W, xlabel="time to goal (s), mean of 3; not reached counts as 300", xlim=(0, 300), ylim=(-.5, 5.5))
c.set_title("E5: doors and other changing obstacles", pad=30)
c.legend(frameon=False, fontsize=8, ncol=2, loc="lower left", bbox_to_anchor=(-.03, .99), handletextpad=.3)
fig.savefig(D + "results.png", dpi=200, bbox_inches="tight")
