#!/usr/bin/env python3
"""Tables with intervals and paired tests from e_results/ (protocol: ../EXPERIMENTS.md).

  python3 experiments/stats.py missions CSV A B      paired comparison, A and B = detector_memory (e.g. b1_permanent c1_c2)
  python3 experiments/stats.py contacts JSON         detection per speed (S4)
  python3 experiments/stats.py falsealarms JSON      false alarms per hour (S3)
  python3 experiments/stats.py alldet JSON           all contacts of closed-loop flights (S1, S2)
"""
import csv
import json
import sys
from itertools import product
from math import comb, exp, lgamma, log

import numpy as np


def solve(f, lo, hi):
    """Root of an increasing function."""
    for _ in range(200):
        m = (lo + hi) / 2
        lo, hi = (m, hi) if f(m) < 0 else (lo, m)
    return (lo + hi) / 2


def binom_ci(k, n, a=0.05):
    up = lambda p: sum(comb(n, i) * p**i * (1 - p)**(n - i) for i in range(k, n + 1))   # P(X >= k)
    dn = lambda p: sum(comb(n, i) * p**i * (1 - p)**(n - i) for i in range(0, k + 1))   # P(X <= k)
    return (0.0 if k == 0 else solve(lambda p: up(p) - a / 2, 0, 1)), (1.0 if k == n else solve(lambda p: a / 2 - dn(p), 0, 1))


def poisson_ci(k, a=0.05):
    def cdf(m, n):          # terms in logs: exp(-m) alone underflows for large counts
        return sum(exp(i * log(m) - m - lgamma(i + 1)) for i in range(n + 1)) if m > 0 else 1.0
    hi = solve(lambda m: a / 2 - cdf(m, k), 0, 10 * k + 50)
    return (0.0 if k == 0 else solve(lambda m: 1 - cdf(m, k - 1) - a / 2, 0, 10 * k + 50)), hi


def wilcoxon(d):
    """Exact two-sided signed-rank test, zeros dropped, average ranks for ties."""
    d = np.round(np.asarray(d, float), 9)
    d = d[d != 0]
    n = len(d)
    if n == 0:
        return 1.0
    a = np.abs(d)
    ranks = np.array([(a < x).sum() + ((a == x).sum() + 1) / 2 for x in a])
    w, r2 = ranks[d > 0].sum(), np.round(2 * ranks).astype(int)
    c = np.zeros(r2.sum() + 1)
    c[0] = 1
    for r in r2:
        c[r:] = c[r:] + c[:-r]
    c /= c.sum()
    k = int(round(2 * w))
    return float(min(1.0, 2 * min(c[:k + 1].sum(), c[k:].sum())))


def mcnemar(b, c):
    n = b + c
    return 1.0 if n == 0 else min(1.0, 2 * sum(comb(n, i) for i in range(min(b, c) + 1)) / 2**n)


def holm(p):
    o, out, m = np.argsort(p), np.zeros(len(p)), 0.0
    for i, j in enumerate(o):
        m = max(m, min(1.0, (len(p) - i) * p[j]))
        out[j] = m
    return out


def missions(path, A, B):
    rows = list(csv.DictReader(open(path)))
    metrics = [("goal", "goal reached (share)"), ("time_to_goal", "time to goal (s), 300 if not reached"), ("legs", "legs flown"),
               ("contacts", "true contacts"), ("repeat_contacts", "repeated contacts (within 0.5 m)"), ("touch_s", "time in contact (s)"),
               ("missed", "missed contacts"), ("false_alarms", "false alarms"), ("blocked_s", "goal blocked (s)"),
               ("phantom_m3s", "phantom volume (m³·s)"), ("wall_hits", "wall hits"), ("crashed", "crashes")]
    rng = np.random.default_rng(0)
    for st in sorted({r["world"][:2] for r in rows}):
        W = sorted({r["world"] for r in rows if r["world"][:2] == st})
        v = {(c, w, m): np.mean([float(r[m]) for r in rows if r["world"] == w and f'{r["detector"]}_{r["memory"]}' == c])
             for c, w, (m, _) in product((A, B), W, metrics)}
        out, ps = [], []
        for m, label in metrics:
            if st == "S3" and m in ("goal", "time_to_goal", "blocked_s"):
                continue
            a, b = np.array([v[A, w, m] for w in W]), np.array([v[B, w, m] for w in W])
            idx = rng.integers(0, len(W), (10000, len(W)))
            lo, hi = np.percentile((b - a)[idx].mean(1), [2.5, 97.5])
            p = wilcoxon(b - a)
            if m == "goal":   # a world counts as solved when most seeds reach the goal
                p = mcnemar(int(((a > .5) & (b <= .5)).sum()), int(((a <= .5) & (b > .5)).sum()))
            ps.append(p)
            out.append((label, a.mean(), b.mean(), (b - a).mean(), lo, hi, p))
        h = holm(np.array(ps))
        n = sum(r["world"][:2] == st for r in rows) // 2
        print(f"\n**{st}** ({len(W)} worlds, {n} flights per system)\n\n| Metric | {A} | {B} | Difference [95% CI] | p | p (Holm) |\n|---|---|---|---|---|---|")
        for (l, a, b, d, lo, hi, p), q in zip(out, h):
            print(f"| {l} | {a:.2f} | {b:.2f} | {d:+.2f} [{lo:+.2f}, {hi:+.2f}] | {p:.3f} | {q:.3f} |")


NAMES = ["B1@paper", "B1@5", "B1@20", "C1@5", "C1@20"]


def contacts(path):
    R = json.load(open(path))
    speeds = sorted({r["approach"]["speed"] for r in R})
    print(f"{len(R)} flights, without contact: {sum(not r['contacts'] for r in R)}\n\n| Detector | " + " | ".join(f"{s} m/s" for s in speeds) + " | all |\n|" + "---|" * (len(speeds) + 2))
    for n in NAMES:
        cells = []
        for s in speeds + [None]:
            h = [r["det"][n]["hits"][0] for r in R if r["contacts"] and s in (None, r["approach"]["speed"])]
            ok = [x for x in h if x and x["delay"] <= 1]
            lo, hi = binom_ci(len(ok), len(h))
            cells.append(f"{len(ok)}/{len(h)} [{lo:.2f}, {hi:.2f}]" + (f", {1000 * np.median([x['delay'] for x in ok]):.0f} ms" if ok else ""))
        print(f"| {n} | " + " | ".join(cells) + " |")
    print("\n| Direction error, first contact | median | 90th percentile | contacts |\n|---|---|---|---|")
    for n in NAMES:
        e = [r["det"][n]["hits"][0]["angle"] for r in R if r["contacts"] and r["det"][n]["hits"][0] and r["det"][n]["hits"][0]["delay"] <= 1]
        print(f"| {n} | {np.median(e):.1f}° | {np.percentile(e, 90):.1f}° | {len(e)} |")
    both = [(r["det"]["B1@5"]["hits"][0], r["det"]["C1@5"]["hits"][0], r["world"]) for r in R if r["contacts"]]
    both = [(b["angle"] - c["angle"], w) for b, c, w in both if b and c]
    W = sorted({w for _, w in both})
    d = [np.mean([x for x, v in both if v == w]) for w in W]
    print(f"\nB1@5 minus C1@5 direction error, mean per world: {np.mean(d):+.2f}° (Wilcoxon over {len(W)} worlds p = {wilcoxon(d):.3f})")
    d2 = [np.mean([r['det']['B1@5']['hits'][0]['delay'] - r['det']['C1@5']['hits'][0]['delay'] for r in R if r['contacts'] and r['world'] == w and r['det']['B1@5']['hits'][0] and r['det']['C1@5']['hits'][0]]) for w in W]
    print(f"B1@5 minus C1@5 delay, mean per world: {1000 * np.mean(d2):+.0f} ms (p = {wilcoxon(d2):.3f})")
    print("False alarms before contact:", {n: sum(r["det"][n]["false_impact"] + r["det"][n]["false_stall"] for r in R) for n in NAMES})


def falsealarms(path):
    R = json.load(open(path))
    H = sum(r["hours"] for r in R)
    print(f"{len(R)} flights, {H:.2f} h, true contacts {sum(r['contacts'] for r in R)}\n\n| Detector | target /h | alarms | measured /h [95% CI] | 95% CI over worlds | impact | stall | per world |\n|---|---|---|---|---|---|---|---|")
    rng = np.random.default_rng(0)
    W = sorted({r["world"] for r in R})
    for n in NAMES:
        i, s = (sum(r["det"][n][k] for r in R) for k in ("false_impact", "false_stall"))
        lo, hi = poisson_ci(i + s)
        pw = [sum(r["det"][n]["false_impact"] + r["det"][n]["false_stall"] for r in R if r["world"] == w) for w in W]
        hw = np.array([sum(r["hours"] for r in R if r["world"] == w) for w in W])
        idx = rng.integers(0, len(W), (10000, len(W)))
        b = np.percentile(np.array(pw)[idx].sum(1) / hw[idx].sum(1), [2.5, 97.5])
        print(f"| {n} | {n.split('@')[1] if n[-1].isdigit() else '-'} | {i + s} | {(i + s) / H:.2f} [{lo / H:.2f}, {hi / H:.2f}] | [{b[0]:.1f}, {b[1]:.1f}] | {i} | {s} | {', '.join(map(str, pw))} |")
    print("\nWorlds:", ", ".join(W))


def alldet(path):
    R = json.load(open(path))
    H = sum(r["hours"] for r in R)
    print(f"{len(R)} flights, {H:.2f} h, {sum(r['contacts'] for r in R)} contacts\n\n| Detector | set | within 1 s | within 2 s | median direction error | false alarms (/h) |\n|---|---|---|---|---|---|")
    for n in NAMES:
        for st in sorted({r["world"][:2] for r in R}):
            Q = [r for r in R if r["world"][:2] == st]
            h = [x for r in Q for x in r["det"][n]["hits"]]
            if not h:
                continue
            k = sum(x is not None and x["delay"] <= 1 for x in h)
            lo, hi = binom_ci(k, len(h))
            f = sum(r["det"][n]["false_impact"] + r["det"][n]["false_stall"] for r in Q)
            e = [x["angle"] for x in h if x]
            print(f"| {n} | {st} | {k}/{len(h)} [{lo:.2f}, {hi:.2f}] | {sum(x is not None for x in h)}/{len(h)} | {np.median(e) if e else float('nan'):.1f}° | {f} ({f / sum(r['hours'] for r in Q):.1f}) |")


if __name__ == "__main__":
    globals()[sys.argv[1]](*sys.argv[2:])
