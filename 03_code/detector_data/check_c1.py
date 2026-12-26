"""Pass/fail numbers for C1 on recorded flights: first contacts, delay, direction error, false alarms.

  ./ros.sh python3 detector_data/check_c1.py detector_data/s3_cal detector_data/s4_cal detector_data/logs/s4_stuck
  ./ros.sh python3 detector_data/check_c1.py --calibration detector_data/c1_calibration.json detector_data/s4_cal

Without --calibration it uses the defaults of C1Detector(). Ground truth = cage contact sensor.
False alarm = no contact in the 2 s before it. Direction error = angle to the true contact normal.
"""
import argparse
import glob
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../ros2_ws/src/collision_detection"))
from collision_detection.c1_detector import C1Detector, ResponseModel  # noqa: E402
from collision_detection.frames import inverse_rotate_vector, rotate_vector  # noqa: E402


def make(cfg):
    if cfg is None:
        return C1Detector()
    t = cfg["thresholds"]
    return C1Detector(response_model=ResponseModel(gain=cfg["response_gain"]),
                      impact_threshold=t["impact"]["threshold"], stall_threshold=t["stall"]["threshold"])


def one(job):
    path, cfg = job
    z = np.load(path)
    imu, odom, cmd, con = z["imu"], z["odom"], z["cmd_vel"], z["contacts"]
    con = con[np.argsort(con[:, 0])]
    start = odom[np.argmax(odom[:, 3] > 1.0), 0]  # flight starts when z passes 1 m
    det, alarms = make(cfg), []
    oi = np.searchsorted(odom[:, 0], imu[:, 0], "right") - 1
    ci = np.searchsorted(cmd[:, 0], imu[:, 0], "right") - 1
    for r, o, c in zip(imu, oi, ci):
        if o < 0 or c < 0:
            continue
        q = odom[o, 4:8]
        d = det.update(r[0], r[1:4], r[4:7], cmd[c, 1:4], inverse_rotate_vector(odom[o, 8:11], q))
        if d and r[0] > start:
            alarms.append((r[0], d.channel, np.array(rotate_vector(d.direction, q))))
    false = [a[1] for a in alarms if not np.any((con[:, 0] > a[0] - 2.0) & (con[:, 0] < a[0] + 0.05))]
    res = dict(name=os.path.basename(os.path.dirname(path)), min=(imu[-1, 0] - start) / 60, false=false, contact=len(con) > 0, hit=None)
    hit = next((a for a in alarms if len(con) and a[0] >= con[0, 0] - 0.02), None)
    if hit:
        n = con[0, 4:7] / np.linalg.norm(con[0, 4:7])
        pos = odom[np.searchsorted(odom[:, 0], con[0, 0]) - 1, 1:4]
        n = n if n @ (con[0, 1:4] - pos) > 0 else -n
        res["hit"] = (hit[0] - con[0, 0], hit[1], float(np.degrees(np.arccos(np.clip(hit[2] @ n, -1, 1)))))
    return res


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("data", nargs="+")
    ap.add_argument("--calibration", help="JSON from calibrate.py")
    a = ap.parse_args()
    cfg = json.load(open(a.calibration)) if a.calibration else None
    for folder in a.data:
        paths = sorted(glob.glob(os.path.join(folder, "*", "telemetry.npz")))
        with ProcessPoolExecutor(3) as ex:
            rows = list(ex.map(one, [(p, cfg) for p in paths]))
        touched = [r for r in rows if r["contact"]]
        hits = [r["hit"] for r in touched if r["hit"]]
        false = sum((r["false"] for r in rows), [])
        print(f"{folder}: {len(rows)} flights, {sum(r['min'] for r in rows):.1f} min")
        if touched:
            print(f"  first contact found {len(hits)}/{len(touched)} ({sum(h[1] == 'stall' for h in hits)} by stall), "
                  f"slowest {max((h[0] for h in hits), default=0):.2f} s, wrong direction (>30 deg) {sum(h[2] > 30 for h in hits)}, "
                  f"missed {[r['name'] for r in touched if not r['hit']]}")
        print(f"  false alarms: impact {false.count('impact')}, stall {false.count('stall')}")
