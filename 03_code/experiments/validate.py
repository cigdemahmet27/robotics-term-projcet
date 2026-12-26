#!/usr/bin/env python3
"""Moves flights with missing sensor data to <dir>_invalid/, so batch.py flies them again.

  python3 experiments/validate.py DIR      exit code 1 if something was moved
Looks only at the amount of IMU, odometry and command data, never at the result."""
import os
import shutil
import sys

import numpy as np

root, bad = sys.argv[1].rstrip("/"), 0
for name in sorted(os.listdir(root)):
    d = os.path.join(root, name)
    if not os.path.exists(d + "/summary.json"):
        continue
    try:
        z = np.load(d + "/telemetry.npz")
        t = z["odom"][:, 0]
        ok = len(z["imu"]) > 0.95 * 250 * (t[-1] - t[0]) and len(z["cmd_vel"]) > 0.8 * len(t) and len(t) > 100
    except Exception:
        ok = False
    if not ok:
        bad += 1
        os.makedirs(root + "_invalid", exist_ok=True)
        k = 0
        while os.path.exists(f"{root}_invalid/{name}_{k}"):
            k += 1
        shutil.move(d, f"{root}_invalid/{name}_{k}")
        print("invalid:", name)
print(f"{root}: {bad} invalid")
sys.exit(bad > 0)
