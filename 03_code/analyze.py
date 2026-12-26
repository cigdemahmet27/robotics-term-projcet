#!/usr/bin/env python3
"""Tables, statistics and figures for tau calibration, E4, and E5.

  ./ros.sh python3 analyze.py cal      # chooses tau_invisible, writes results/cal_table.md
  ./ros.sh python3 analyze.py e4       # writes results/e4_table.md and results/e4.png
  ./ros.sh python3 analyze.py e5       # compares B1 (b1+permanent) vs Ours (c1+c2) -> results/e5_table.md, e5.png
"""
import itertools
import json
import re
import sys
from math import comb
from pathlib import Path

import numpy as np

RES = Path(__file__).resolve().parent / "results"
HORIZON = 300.0
METRICS = [("goal_reached", "Goal reached (share)"), ("time_to_goal", "Time to goal [s]"), ("legs", "Legs flown"),
           ("repeats", "Repeated collisions"), ("collisions", "All collisions"), ("blocked_time", "Blocked time [s]"),
           ("blocked_events", "Blocked events"), ("phantom_m3s", "Phantom volume [m³·s]"),
           ("phantom_weighted_m3s", "Phantom volume × belief [m³·s]"), ("wall_hits", "Visible-wall hits"), ("crashed", "Crashed (share)")]
TESTED = ["time_to_goal", "legs", "repeats", "blocked_time", "phantom_m3s"]


def load(folder):
    rows = []
    for f in sorted((RES / folder).glob("*/summary.json")):
        m = re.fullmatch(r"(S\d-\d+)_(?:(oracle|b1|c1)_)?(\w+?)(?:_tau(\d+))?_s(\d+)", f.parent.name)
        if not m:
            continue
        w, det, mem, tau, seed = m.groups()
        det = det or "oracle"
        s = json.loads(f.read_text())
        s["time_to_goal"] = HORIZON if s["time_to_goal"] is None else s["time_to_goal"]
        rows.append(dict(s, world=w, det=det, mem=mem, tau=tau and int(tau), seed=int(seed)))
    return rows


def per_world(rows, metric):
    out = {}
    for r in rows:
        out.setdefault(r["world"], []).append(float(r[metric]))
    return {w: float(np.mean(v)) for w, v in sorted(out.items())}


def boot(x, n=10000):
    x = np.asarray(x, float)
    m = x[np.random.default_rng(0).integers(0, len(x), (n, len(x)))].mean(1)
    return np.percentile(m, [2.5, 97.5])


def wilcoxon(d):
    """Exact two-sided signed-rank test by enumerating the signs (zeros dropped, ties averaged)."""
    d = np.asarray(d, float)
    d = d[np.abs(d) > 1e-9]
    if len(d) == 0:
        return 1.0
    a = np.round(np.abs(d), 9)
    rank = np.array([(a < v).sum() + ((a == v).sum() + 1) / 2 for v in a])
    signs = np.array(list(itertools.product([0, 1], repeat=len(d))))
    w, mid = signs @ rank, rank.sum() / 2
    return float(np.mean(np.abs(w - mid) >= abs(rank[d > 0].sum() - mid) - 1e-9))


def mcnemar(a, b):
    n01, n10 = sum(y and not x for x, y in zip(a, b)), sum(x and not y for x, y in zip(a, b))
    n = n01 + n10
    return 1.0 if n == 0 else min(1.0, 2 * sum(comb(n, k) for k in range(min(n01, n10) + 1)) / 2**n)


def holm(p):
    order, out, worst = np.argsort(p), [0.0] * len(p), 0.0
    for i, k in enumerate(order):
        worst = max(worst, min(1.0, (len(p) - i) * p[k]))
        out[k] = worst
    return out


def cal():
    rows, lines, score = load("cal"), [], {}
    lines += ["| τ_invisible [s] | worlds | " + " | ".join(n for _, n in METRICS) + " |", "|" + "---|" * (len(METRICS) + 2)]
    for tau in sorted({r["tau"] for r in rows}):
        sub = [r for r in rows if r["tau"] == tau]
        m = {k: np.mean(list(per_world(sub, k).values())) for k, _ in METRICS}
        score[tau] = (-round(m["goal_reached"], 6), round(m["repeats"], 6), -tau)
        lines.append(f"| {tau} | {len({r['world'] for r in sub})} | " + " | ".join(f"{m[k]:.2f}" for k, _ in METRICS) + " |")
    best = min(score, key=score.get)
    text = "\n".join(lines) + f"\n\nChosen by the rule in E4.md: **τ_invisible = {best} s**\n"
    (RES / "cal_table.md").write_text(text)
    print(text)


def _compare(rows, scopes, pred_a, pred_b, name_a, name_b, out_prefix):
    out, pvals = [], []
    present = [s for s in scopes if any(r["world"].startswith(s) for r in rows)]
    for scope in present:
        sub = [r for r in rows if r["world"].startswith(scope)]
        a, b = [r for r in sub if pred_a(r)], [r for r in sub if pred_b(r)]
        n = len({r["world"] for r in a})
        assert {(r["world"], r["seed"]) for r in a} == {(r["world"], r["seed"]) for r in b}, f"unpaired episodes in {scope}"
        out += [f"\n**{scope}: {n} test worlds, {len(a)} episodes per config**\n",
                f"| Metric | {name_a} | {name_b} | {name_b} − {name_a} [95 % CI] | p (Holm) |", "|---|---|---|---|---|"]
        for k, name in METRICS:
            x, y = np.array(list(per_world(a, k).values())), np.array(list(per_world(b, k).values()))
            lo, hi = boot(y - x)
            tag = ""
            if k in TESTED or k == "goal_reached":
                pvals.append(mcnemar(x > 0.5, y > 0.5) if k == "goal_reached" else wilcoxon(y - x))
                tag = f"@{len(pvals) - 1}@"
            out.append(f"| {name} | {x.mean():.2f} | {y.mean():.2f} | {(y - x).mean():+.2f} [{lo:+.2f}, {hi:+.2f}] | {tag} |")
    text = "\n".join(out)
    for i, p in enumerate(holm(pvals)):
        text = text.replace(f"@{i}@", f"{pvals[i]:.3f} ({p:.3f})")
    (RES / f"{out_prefix}_table.md").write_text(text + "\n")
    print(text)
    return present


def e4():
    rows = load("e4")
    _compare(rows, ("S1", "S2"), lambda r: r["mem"] == "permanent", lambda r: r["mem"] == "c2",
             "Permanent", "C2", "e4")
    figure(rows, ("S1", "S2"), lambda r: r["mem"] == "permanent", lambda r: r["mem"] == "c2",
           "Permanent (Air Bumper)", "C2 (ours)", "e4.png")


def e5():
    rows = load("e5")
    present = _compare(rows, ("S1", "S2", "S3"),
                       lambda r: r["det"] == "b1" and r["mem"] == "permanent",
                       lambda r: r["det"] == "c1" and r["mem"] == "c2",
                       "B1 (Air Bumper)", "Ours (C1+C2)", "e5")
    figure(rows, present,
           lambda r: r["det"] == "b1" and r["mem"] == "permanent",
           lambda r: r["det"] == "c1" and r["mem"] == "c2",
           "B1 (Air Bumper)", "Ours (C1+C2)", "e5.png")


def figure(rows, scopes, pred_a, pred_b, label_a, label_b, filename):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    labels = {"S1": "S1 static glass", "S2": "S2 transient", "S3": "S3 stress"}
    show = [("goal_reached", "Goal reached"), ("blocked_time", "Blocked time [s]"),
            ("phantom_m3s", "Phantom volume [m³·s]"), ("repeats", "Repeated collisions")]
    fig, axes = plt.subplots(1, 4, figsize=(13, 3.6))
    for ax, (k, title) in zip(axes, show):
        for i, scope in enumerate(scopes):
            v = [np.array(list(per_world([r for r in rows if r["world"].startswith(scope) and p(r)], k).values()))
                 for p in (pred_a, pred_b)]
            for j, (x, c, lab) in enumerate(zip(v, ("#d95f02", "#1b6ca8"), (label_a, label_b))):
                pos, (lo, hi) = i + (j - 0.5) * 0.38, boot(x)
                ax.bar(pos, x.mean(), 0.34, color=c, alpha=0.75, label=lab if i == 0 else None)
                ax.plot([pos, pos], [lo, hi], color="black", lw=1.2)
                ax.scatter(pos + np.linspace(-0.09, 0.09, len(x)), x, s=9, color="black", alpha=0.5, zorder=3)
        ax.set_xticks(range(len(scopes)), [labels[s] for s in scopes])
        ax.set_title(title, fontsize=11)
        ax.spines[["top", "right"]].set_visible(False)
    fig.legend(*axes[0].get_legend_handles_labels(), loc="lower center", ncol=2, frameon=False)
    fig.tight_layout(rect=(0, 0.08, 1, 1))
    fig.savefig(RES / filename, dpi=180)


if __name__ == "__main__":
    {"cal": cal, "e4": e4, "e5": e5}[sys.argv[1]]()
