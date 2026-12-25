"""Scenario suite S1 (static glass, 30 worlds) and S2 (transient, 20 worlds), proposal Sec. 2.

Pure functions with fixed seeds: spec("S1-07") always gives the same world. Split by world
50/20/30 % into train / calibration / test. A spec has
  walls : [dict(x, openings=[(y0, y1)])]        partition walls across the room
  panes : [dict(x, y0, y1, opens, axis)]        glass; `opens` = delay after the first hit or None
  mover : None or dict(kind, x, y, ...)         something that touches the drone and leaves
"""
import numpy as np

ROOM = dict(xmin=-1.5, xmax=8.5, ymin=-2.5, ymax=4.0, height=2.4)
COUNTS = {"S1": 30, "S2": 20}
SPLIT = {"S1": (15, 6), "S2": (10, 4)}            # train, calibration; the rest is test
# S2 kinds, chosen so that calibration and test both contain every kind. "+" = a detour exists.
S2_KINDS = (["door", "door+", "panel", "panel+", "pole_below", "pole_above+", "door", "panel+", "pole_below+", "pole_above"]
            + ["door", "door+", "panel", "pole_below"]
            + ["door", "door+", "panel", "panel+", "pole_below", "pole_above+"])

DEMOS = {
    "door": dict(start=(0.0, 0.0), goal=(7.0, 0.0), walls=[dict(x=4.0, openings=[(-0.8, 0.8)])],
                 panes=[dict(x=3.88, y0=-0.8, y1=0.8, opens=30.0, axis="y")], mover=None),
    "detour": dict(start=(0.0, 0.0), goal=(7.0, 0.0), walls=[dict(x=4.0, openings=[(-0.8, 0.8), (2.0, 3.6)])],
                   panes=[dict(x=3.88, y0=-0.8, y1=0.8, opens=None, axis="y")], mover=None),
}


def worlds(set_name, split):
    a, b = SPLIT[set_name]
    r = {"train": range(a), "cal": range(a, a + b), "test": range(a + b, COUNTS[set_name])}[split]
    return [f"{set_name}-{i:02d}" for i in r]


def _place(rng, first, widths):
    """Openings: the first one at `first`, the others anywhere with >= 0.5 m of wall between."""
    lo, hi = ROOM["ymin"] + 0.3, ROOM["ymax"] - 0.3
    for k in range(5000):                         # no room next to it: move the first one, too
        c = [np.clip(first + rng.normal(0, 1e-3 * k), lo + widths[0] / 2, hi - widths[0] / 2)]
        c += [rng.uniform(lo + w / 2, hi - w / 2) for w in widths[1:]]
        o = [(float(m - w / 2), float(m + w / 2)) for m, w in zip(c, widths)]
        s = sorted(o)
        if all(b[0] - a[1] >= 0.5 for a, b in zip(s, s[1:])):
            return [(round(a, 2), round(b, 2)) for a, b in o]
    raise RuntimeError("openings do not fit")


def spec(name):
    if name in DEMOS:
        return DEMOS[name]
    set_name, i = name.split("-")
    i = int(i)
    rng = np.random.default_rng([{"S1": 1, "S2": 2}[set_name], i])
    start = (0.0, round(rng.uniform(-1.0, 2.0), 2))
    goal = (7.0, round(rng.uniform(-1.0, 2.0), 2))
    line = lambda x: start[1] + (goal[1] - start[1]) * x / 7.0
    if set_name == "S1":
        xs = [4.0 + rng.uniform(-0.6, 0.6)] if rng.random() < 0.5 else [2.5 + rng.uniform(-.2, .2), 5.3 + rng.uniform(-.2, .2)]
        walls, panes = [], []
        for x in (round(float(x), 2) for x in xs):
            n = int(rng.integers(1, 3))           # 1-2 panes per wall, 1-4 per world
            kinds = [str(rng.choice(["door", "window"] + (["wall"] if n == 1 else []))) for _ in range(n)]
            w = [rng.uniform(2.2, 2.8) if k == "wall" else rng.uniform(1.4, 1.6) for k in kinds]
            o = _place(rng, line(x) + rng.uniform(-0.3, 0.3), w + [1.5])     # last one is open
            walls.append(dict(x=x, openings=o))
            for k, (y0, y1) in zip(kinds, o):
                panes.append(dict(x=round(x - 0.12, 2), y0=y0, y1=y1, opens=None, axis="z", kind=k,
                                  sill=round(rng.uniform(0.3, 0.6), 2) if k == "window" else 0.0))
        return dict(start=start, goal=goal, walls=walls, panes=panes, mover=None)
    kind = S2_KINDS[i]
    detour, kind = kind.endswith("+"), kind.rstrip("+")
    x = round(4.0 + rng.uniform(-0.5, 0.5), 2)
    o = _place(rng, line(x) + rng.uniform(-0.3, 0.3), [rng.uniform(1.4, 1.6)] + [1.5] * detour)
    y0, y1 = o[0]
    delay = round(rng.uniform(20, 120), 1)
    s = dict(start=start, goal=goal, walls=[dict(x=x, openings=o)], panes=[], mover=None)
    if kind == "door":
        s["panes"] = [dict(x=round(x - 0.12, 2), y0=y0, y1=y1, opens=delay, axis="z")]
    else:
        s["mover"] = dict(kind=kind, x=round(x + 0.45, 2) if kind == "panel" else x, y=round((y0 + y1) / 2, 2),
                          half=(y1 - y0) / 2)
    return s


def true_obstacles(s, opened, mover_out):
    """Ground-truth boxes (xmin, xmax, ymin, ymax) that are in the way right now."""
    boxes = []
    for w in s["walls"]:
        e = [ROOM["ymin"]] + [y for o in sorted(w["openings"]) for y in o] + [ROOM["ymax"]]
        boxes += [(w["x"] - .08, w["x"] + .08, a, b) for a, b in zip(e[::2], e[1::2])]
    boxes += [(p["x"] - .03, p["x"] + .03, p["y0"], p["y1"]) for p in s["panes"] if not (opened and p["opens"] is not None)]
    m = s["mover"]
    if m and mover_out:
        h = m["half"] if m["kind"] == "panel" else 0.05
        boxes.append((m["x"] - .05, m["x"] + .05, m["y"] - h, m["y"] + h))
    return boxes


def is_phantom(center, boxes, tol=0.3):
    """A mark with no real obstacle within `tol` of its centre (horizontally)."""
    x, y = center[:2]
    return all(np.hypot(max(a - x, 0, x - b), max(c - y, 0, y - d)) > tol for a, b, c, d in boxes)
