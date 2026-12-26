#!/usr/bin/env python3
"""Offline detector experiments on recorded flights (protocol: ../EXPERIMENTS.md).

  python3 experiments/detect.py calibrate OUT.json S3_CAL_DIR [DIR ...]
  python3 experiments/detect.py evaluate  THRESHOLDS.json OUT.json DIR [DIR ...]
"""
import glob
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from math import ceil

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../ros2_ws/src/collision_detection"))
from collision_detection.b1_detector import B1Detector  # noqa: E402
from collision_detection.c1_detector import C1Detector  # noqa: E402
from collision_detection.frames import inverse_rotate_vector, rotate_vector  # noqa: E402

STEP = 0.1  # one decision every 0.1 s
G = np.array([0.0, 0.0, 9.80665])


def load(path):
    z = np.load(path)
    imu, odom, cmd, con = z["imu"], z["odom"], z["cmd_vel"], z["contacts"]
    con = con[np.argsort(con[:, 0])]
    start = odom[np.argmax(odom[:, 3] > 1.0), 0]          # the flight starts when z passes 1 m
    o = np.searchsorted(odom[:, 0], imu[:, 0], "right") - 1
    c = np.searchsorted(cmd[:, 0], imu[:, 0], "right") - 1
    ok = (o >= 0) & (c >= 0)
    return imu[ok], odom[o[ok]], cmd[c[ok]], con, start


def feed(det, imu, odom, cmd):
    for r, o, c in zip(imu, odom, cmd):
        yield r[0], o, det.update(r[0], r[1:4], r[4:7], c[1:4], inverse_rotate_vector(o[8:11], o[4:8]))


# ---------------------------------------------------------------- calibration
def decisions(path):
    """Highest score per 0.1 s decision: C1 impact, C1 stall, B1."""
    imu, odom, cmd, con, start = load(path)
    det = C1Detector(impact_threshold=1e9, stall_threshold=1e9)
    s = []
    for t, _, _ in feed(det, imu, odom, cmd):
        s.append((t, det.last_impact_score if det.last_impact_ready else 0.0,
                  det.last_stall_score if det.last_stall_ready else 0.0))
    s = np.array(s)
    s = np.column_stack([s, np.abs(imu[:, 1:4] - G).max(1)])[s[:, 0] > start]
    k = ((s[:, 0] - start) / STEP).astype(int)
    out = np.zeros((k[-1] + 1, 3))
    for j in range(3):
        np.maximum.at(out[:, j], k, s[:, j + 1])
    return out[:-1], len(con)


def conformal(scores, per_hour):
    n, alpha = len(scores), per_hour * STEP / 3600
    rank = ceil((n + 1) * (1 - alpha))
    if rank > n:
        raise SystemExit(f"too few decisions ({n}) for {per_hour}/h")
    return float(np.sort(scores)[rank - 1])


def calibrate(out, dirs):
    paths = sorted(sum((glob.glob(d + "/*/telemetry.npz") for d in dirs), []))
    with ProcessPoolExecutor(8) as ex:
        rows = list(ex.map(decisions, paths))
    used = [r for r, n in rows if n == 0]
    d = np.vstack(used)
    res = dict(flights=len(used), dropped_flights_with_contact=len(rows) - len(used), decisions=len(d), hours=len(d) * STEP / 3600,
               max_score=dict(zip(("impact", "stall", "b1"), d.max(0).tolist())), thresholds={})
    for target in (5, 20):
        res["thresholds"][str(target)] = dict(impact=conformal(d[:, 0], target / 2), stall=conformal(d[:, 1], target / 2),
                                              b1=conformal(d[:, 2], target))
    json.dump(res, open(out, "w"), indent=2)
    print(json.dumps(res, indent=2))


# ---------------------------------------------------------------- evaluation
def angle(d, n):
    return float(np.degrees(np.arccos(np.clip(d @ n / max(np.linalg.norm(d), 1e-9), -1, 1))))


def one(job):
    path, th = job
    imu, odom, cmd, con, start = load(path)
    meta = json.load(open(os.path.join(os.path.dirname(path), "metadata.json")))
    events = []
    for r in con:
        if r[0] < start:
            continue
        if events and r[0] - events[-1][1] <= 0.5:
            events[-1][1] = r[0]
        else:
            events.append([r[0], r[0], r])
    normals = []
    for t0, _, r in events:
        n, pos = r[4:7], odom[max(np.searchsorted(odom[:, 0], t0) - 1, 0), 1:4]
        n = r[1:4] - pos if np.linalg.norm(n) < 0.5 else (n if n @ (r[1:4] - pos) > 0 else -n)
        normals.append(n / np.linalg.norm(n))
    configs = {"C1@5": ("c1", th["5"]), "C1@20": ("c1", th["20"]), "B1@paper": ("b1", 20.0), "B1@5": ("b1", th["5"]["b1"]),
               "B1@20": ("b1", th["20"]["b1"])}
    res = dict(name=os.path.basename(os.path.dirname(path)), world=meta["scenario"], seed=meta["seed"], hours=float(imu[-1, 0] - start) / 3600,
               approach=meta.get("approach"), contacts=len(events), touch_s=float(sum(e[1] - e[0] for e in events)), det={})
    for name, (kind, p) in configs.items():
        al = []
        if kind == "b1":
            det = B1Detector(threshold=p)
            for r, o in zip(imu, odom):
                d = det.update(r[1:4], r[0])
                if d:
                    al.append((r[0], "impact", np.array(rotate_vector(d.direction, o[4:8]))))
        else:
            det = C1Detector(impact_threshold=p["impact"], stall_threshold=p["stall"])
            for t, o, d in feed(det, imu, odom, cmd):
                if d:
                    al.append((t, d.channel, np.array(rotate_vector(d.direction, o[4:8]))))
        al = [a for a in al if a[0] > start]
        hits = []
        for (t0, t1, _), n in zip(events, normals):
            h = next((a for a in al if t0 - 0.02 <= a[0] <= max(t0 + 2.0, t0)), None)
            hits.append(None if h is None else dict(delay=float(h[0] - t0), channel=h[1], angle=angle(h[2], n)))
        fa = [a for a in al if not any(e[0] - 0.02 <= a[0] <= e[1] + 2.0 for e in events)]
        res["det"][name] = dict(hits=hits, false_impact=sum(a[1] == "impact" for a in fa), false_stall=sum(a[1] == "stall" for a in fa))
    return res


def evaluate(thresholds, out, dirs):
    th = json.load(open(thresholds))["thresholds"]
    paths = sorted(sum((glob.glob(d + "/*/telemetry.npz") for d in dirs), []))
    with ProcessPoolExecutor(8) as ex:
        rows = list(ex.map(one, [(p, th) for p in paths]))
    json.dump(rows, open(out, "w"))
    print(f"{len(rows)} flights, {sum(r['hours'] for r in rows):.2f} h, {sum(r['contacts'] for r in rows)} contacts")
    for name in rows[0]["det"]:
        h = [x for r in rows for x in r["det"][name]["hits"][:1]]
        f = [(r["det"][name]["false_impact"], r["det"][name]["false_stall"]) for r in rows]
        print(f"  {name:9s} first contacts within 1 s {sum(x is not None and x['delay'] <= 1 for x in h)}/{len(h)}, within 2 s "
              f"{sum(x is not None for x in h)}, false impact {sum(a for a, _ in f)}, stall {sum(b for _, b in f)}")


if __name__ == "__main__":
    {"calibrate": lambda a: calibrate(a[0], a[1:]), "evaluate": lambda a: evaluate(a[0], a[1], a[2:])}[sys.argv[1]](sys.argv[2:])
