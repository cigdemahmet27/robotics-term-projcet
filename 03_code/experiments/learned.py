#!/usr/bin/env python3
"""Fixed formula of C1 against the proposal's logistic regression, and ROC (E1). Offline only.

  python3 experiments/learned.py OUT.json RESULTS_DIR CAL_DIR
Train: S3/S4 train worlds. Threshold: S3 calibration worlds. Test: S3/S4 test worlds, once.
One decision per 0.1 s. A decision is positive if a true contact starts in it or up to 0.2 s before it;
decisions during and up to 2 s after a contact are otherwise left out. Fixed settings, nothing tuned: L2 = 1e-3."""
import glob
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from detect import G, STEP, C1Detector, conformal, feed, load  # noqa: E402

FEATURES = ["|a residual|", "jerk", "angular rate", "horizontal |a|", "stall share", "commanded speed", "speed"]


def flight(path):
    imu, odom, cmd, con, start = load(path)
    det = C1Detector(impact_threshold=1e9, stall_threshold=1e9)
    sc = np.array([(det.last_impact_score * det.last_impact_ready, det.last_stall_score * det.last_stall_ready) for _ in feed(det, imu, odom, cmd)])
    t, a = imu[:, 0], imu[:, 1:4] - G
    jerk = np.r_[0, np.linalg.norm(np.diff(imu[:, 1:4], axis=0), axis=1) / np.maximum(np.diff(t), 1e-3)]
    f = np.column_stack([np.linalg.norm(a, axis=1), jerk, np.linalg.norm(imu[:, 4:7], axis=1), np.linalg.norm(a[:, :2], axis=1), sc[:, 1],
                         np.linalg.norm(cmd[:, 1:3], axis=1), np.linalg.norm(odom[:, 8:10], axis=1), sc[:, 0], np.abs(a).max(1)])
    keep = t > start
    k = ((t[keep] - start) / STEP).astype(int)
    X = np.zeros((k[-1] + 1, f.shape[1]))
    for j in range(f.shape[1]):
        np.maximum.at(X[:, j], k, f[keep, j])
    tc = np.sort(con[con[:, 0] > start, 0])
    y = np.zeros(len(X), int)
    if len(tc):
        c0 = int((tc[0] - start) / STEP)          # first contact only: later ones follow a recovery
        y[c0:c0 + 3] = 1
        y[c0 + 3:] = -1
    return X[:-1], y[:-1], os.path.basename(os.path.dirname(path))


def read(d):
    with ProcessPoolExecutor(6) as ex:
        return list(ex.map(flight, sorted(glob.glob(d + "/*/telemetry.npz"))))


def auc(pos, neg):
    s = np.sort(neg)
    return float((np.searchsorted(s, pos, "left") + np.searchsorted(s, pos, "right")).mean() / 2 / len(s))


def main(out, root, *cal):
    tr = read(root + "/s4_train") + read(root + "/s3_train")
    X = np.vstack([x[y >= 0] for x, y, _ in tr])
    y = np.concatenate([y[y >= 0] for _, y, _ in tr])
    F = len(FEATURES)
    g = lambda M: np.log1p(np.abs(M[:, :F]))
    mu, sd = g(X).mean(0), g(X).std(0) + 1e-9
    Z = np.column_stack([np.ones(len(X)), (g(X) - mu) / sd])
    w, sw = np.zeros(F + 1), np.where(y == 1, .5 / (y == 1).mean(), .5 / (y == 0).mean())
    reg = np.r_[0, np.full(F, 1e-3)] * len(X)
    for _ in range(50):                            # Newton steps
        p = 1 / (1 + np.exp(-np.clip(Z @ w, -30, 30)))
        w -= np.linalg.solve((Z * (sw * p * (1 - p))[:, None]).T @ Z + np.diag(reg + 1e-9), Z.T @ (sw * (p - y)) + reg * w)
    logit = lambda M: np.column_stack([np.ones(len(M)), (g(M) - mu) / sd]) @ w
    S = {"C1 formula (impact)": lambda M: M[:, F], "|a| alone (B1 score)": lambda M: M[:, F + 1], "logistic regression": logit}
    c = np.vstack([x for d in [root + "/s3_cal", *cal] for x, y, _ in read(d) if not (y != 0).any()])
    s4, s3 = read(root + "/s4_test"), read(root + "/s3_test")
    n3 = np.vstack([x[y == 0] for x, y, _ in s3])
    res = dict(train=dict(decisions=len(y), positive=int(y.sum()), weights=dict(zip(["bias"] + FEATURES, w.tolist()))), test_hours=len(n3) * STEP / 3600, scores={})
    for name, f in S.items():
        hit = np.array([f(x[y == 1]).max() for x, y, _ in s4 if (y == 1).any()])
        neg = f(n3)
        r = dict(auc=auc(hit, neg), lowest_contact=float(hit.min()), highest_collision_free=float(neg.max()), contacts=len(hit))
        for target in (5, 20):
            th = conformal(f(c), target)
            r[f"at_{target}"] = dict(threshold=th, tpr=float((hit >= th).mean()), false_decisions_per_h=float((neg >= th).sum() / res["test_hours"]))
        res["scores"][name] = r
    json.dump(res, open(out, "w"), indent=2)
    print(json.dumps(res, indent=2))


if __name__ == "__main__":
    main(*sys.argv[1:])
