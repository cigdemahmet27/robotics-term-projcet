"""Fit the collision-free C1 response and conformal score thresholds."""

import argparse
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(
    0,
    os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..",
        "ros2_ws",
        "src",
        "collision_detection",
    ),
)
from collision_detection.c1_detector import C1Detector
from collision_detection.calibration import ConformalCalibrator
from collision_detection.frames import inverse_rotate_vector
from collision_detection.imu_residual import corrected_acceleration


def flights(root):
    return sorted(glob.glob(os.path.join(root, "*", "telemetry.npz")))


def aligned(path):
    z = np.load(path)
    imu, odom, cmd = z["imu"], z["odom"], z["cmd_vel"]
    oi = np.searchsorted(odom[:, 0], imu[:, 0], side="right") - 1
    ci = np.searchsorted(cmd[:, 0], imu[:, 0], side="right") - 1
    valid = (oi >= 0) & (ci >= 0)
    return imu[valid], odom[oi[valid]], cmd[ci[valid]]


def fit_gain(paths):
    numerator = 0.0
    denominator = 0.0
    for path in paths:
        imu, odom, cmd = aligned(path)
        for row, o, c in zip(imu, odom, cmd):
            q = o[4:8]
            measured = inverse_rotate_vector(o[8:11], q)
            error = np.asarray(c[1:4]) - measured
            acceleration = np.asarray(corrected_acceleration(row[1:4]))
            numerator += float(np.dot(error, acceleration))
            denominator += float(np.dot(error, error))
    if denominator <= 0.0:
        raise ValueError("collision-free logs contain no usable velocity error")
    return max(0.0, min(10.0, numerator / denominator))


def collect_scores(paths, gain):
    impact, stall, seconds = [], [], 0.0
    for path in paths:
        imu, odom, cmd = aligned(path)
        detector = C1Detector()
        detector.response_model.gain = gain
        for row, o, c in zip(imu, odom, cmd):
            q = o[4:8]
            measured = inverse_rotate_vector(o[8:11], q)
            detector.update(
                row[0],
                row[1:4],
                row[4:7],
                c[1:4],
                measured,
            )
            if detector.last_impact_ready:
                impact.append(detector.last_impact_score)
            if detector.last_stall_ready:
                stall.append(detector.last_stall_score)
        if len(imu):
            seconds += float(imu[-1, 0] - imu[0, 0])
    return impact, stall, seconds


def collect_b1_scores(paths):
    scores, seconds = [], 0.0
    for path in paths:
        z = np.load(path)
        imu = z["imu"]
        for row in imu:
            corrected = np.asarray(corrected_acceleration(row[1:4]))
            scores.append(float(np.max(np.abs(corrected))))
        if len(imu):
            seconds += float(imu[-1, 0] - imu[0, 0])
    return scores, seconds


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("data", help="collision-free calibration directory")
    parser.add_argument("output", help="output JSON path")
    args = parser.parse_args()

    paths = flights(args.data)
    if not paths:
        raise SystemExit("no telemetry.npz files found")
    fitted_gain = fit_gain(paths)
    gain_warning = None
    if fitted_gain <= 0.0:
        gain = 0.0
        gain_warning = (
            "collision-free command/odometry data did not identify a positive "
            "instantaneous response gain; the command term is switched off (gain 0)"
        )
    else:
        gain = fitted_gain
    impact, stall, seconds = collect_scores(paths, gain)
    b1_scores, b1_seconds = collect_b1_scores(paths)
    hours = max(seconds / 3600.0, 1e-9)
    thresholds = {}
    for name, scores, target in (
        ("impact", impact, 5.0),
        ("stall", stall, 20.0),
    ):
        alpha = min(0.5, target * hours / max(len(scores), 1))
        thresholds[name] = {
            "threshold": ConformalCalibrator(alpha).fit(scores),
            "alpha": alpha,
            "samples": len(scores),
            "target_false_alarms_per_hour": target,
        }
    b1_alpha = min(0.5, 5.0 * max(b1_seconds / 3600.0, 1e-9) / max(len(b1_scores), 1))
    result = {
        "method": "split_conformal_collision_free",
        "calibration_flights": [os.path.basename(os.path.dirname(p)) for p in paths],
        "response_gain": gain,
        "fitted_response_gain": fitted_gain,
        "response_gain_warning": gain_warning,
        "duration_seconds": seconds,
        "thresholds": thresholds,
        "b1_threshold": ConformalCalibrator(b1_alpha).fit(b1_scores),
        "b1_threshold_alpha": b1_alpha,
        "b1_threshold_target_false_alarms_per_hour": 5.0,
    }
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w") as handle:
        json.dump(result, handle, indent=2)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
