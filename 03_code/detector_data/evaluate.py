"""Generate E1-E3 detector metrics from recorded flights."""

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
from collision_detection.b1_detector import B1Detector
from collision_detection.c1_detector import C1Detector
from collision_detection.frames import inverse_rotate_vector
from collision_detection.imu_residual import ResponseModel


def event_intervals(contacts):
    events = []
    for timestamp in sorted(float(row[0]) for row in contacts):
        if events and timestamp - events[-1][1] <= 0.5:
            events[-1][1] = timestamp
        else:
            events.append([timestamp, timestamp])
    return events


def evaluate_flight(path, config):
    z = np.load(path)
    imu, odom, cmd, contacts = z["imu"], z["odom"], z["cmd_vel"], z["contacts"]
    oi = np.searchsorted(odom[:, 0], imu[:, 0], side="right") - 1
    ci = np.searchsorted(cmd[:, 0], imu[:, 0], side="right") - 1
    b1 = B1Detector(threshold=config.get("b1_threshold", 20.0))
    c1 = C1Detector(
        response_model=ResponseModel(config.get("response_gain", 2.0)),
        alarm_threshold=config.get("alarm_threshold", 1.0),
        impact_threshold=config.get("impact_threshold"),
        stall_threshold=config.get("stall_threshold"),
    )
    alarms = {"B1": [], "C1": []}
    for row, o, c in zip(imu, oi, ci):
        if o < 0 or c < 0:
            continue
        timestamp = float(row[0])
        b = b1.update(row[1:4], timestamp)
        if b:
            alarms["B1"].append(timestamp)
        q = odom[o, 4:8]
        measured = inverse_rotate_vector(odom[o, 8:11], q)
        d = c1.update(
            timestamp,
            row[1:4],
            row[4:7],
            cmd[c, 1:4],
            measured,
        )
        if d:
            alarms["C1"].append(timestamp)

    flight_start = float(imu[0, 0])
    if len(odom) and np.any(odom[:, 3] > 1.0):
        flight_start = float(odom[np.argmax(odom[:, 3] > 1.0), 0])
    events = event_intervals(contacts)
    metadata_path = os.path.join(os.path.dirname(path), "metadata.json")
    with open(metadata_path) as handle:
        metadata = json.load(handle)
    approach = metadata.get("approach") or {}
    result = {
        "name": os.path.basename(os.path.dirname(path)),
        "scenario_group": os.path.basename(os.path.dirname(path)).split("-", 1)[0],
        "duration": float(imu[-1, 0] - flight_start),
        "events": len(events),
        "speed": approach.get("speed"),
        "angle_deg": approach.get("angle_deg"),
    }
    for detector, times in alarms.items():
        times = [t for t in times if t > flight_start]
        hits = [
            next((t for t in times if start - 0.02 <= t <= start + 1.0), None)
            for start, _ in events
        ]
        false_alarms = sum(
            all(not (start - 0.02 <= t <= end + 1.0) for start, end in events)
            for t in times
        )
        latencies = [hit - start for (start, _), hit in zip(events, hits) if hit is not None]
        result[detector] = {
            "detected": sum(hit is not None for hit in hits),
            "events": len(events),
            "false_alarms": false_alarms,
            "latency_mean_seconds": float(np.mean(latencies)) if latencies else None,
        }
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("data", nargs="+", help="one or more flight directories")
    parser.add_argument("--calibration", help="calibration JSON produced by calibrate.py")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    config = {}
    if args.calibration:
        with open(args.calibration) as handle:
            calibration = json.load(handle)
        config["response_gain"] = calibration["response_gain"]
        config["b1_threshold"] = calibration.get("b1_threshold", 20.0)
        config["impact_threshold"] = calibration["thresholds"]["impact"]["threshold"]
        config["stall_threshold"] = calibration["thresholds"]["stall"]["threshold"]

    paths = []
    for root in args.data:
        paths.extend(sorted(glob.glob(os.path.join(root, "*", "telemetry.npz"))))
    if not paths:
        raise SystemExit("no telemetry.npz files found")
    rows = [evaluate_flight(path, config) for path in paths]
    total_seconds = sum(row["duration"] for row in rows)
    output = {
        "configuration": config,
        "flights": rows,
        "duration_seconds": total_seconds,
        "E1": {"detectors": {}},
        "E2": {},
        "E3": {},
    }
    e1_rows = [row for row in rows if row["scenario_group"] != "S4"]
    for detector in ("B1", "C1"):
        detected = sum(row[detector]["detected"] for row in e1_rows)
        events = sum(row[detector]["events"] for row in e1_rows)
        false = sum(row[detector]["false_alarms"] for row in e1_rows)
        e1_seconds = sum(row["duration"] for row in e1_rows)
        output["E1"]["detectors"][detector] = {
            "detected": detected,
            "events": events,
            "TPR": detected / events if events else None,
            "false_alarms": false,
            "false_alarms_per_hour": false / e1_seconds * 3600 if e1_seconds else None,
        }
    e2 = {}
    for row in rows:
        if row["scenario_group"] != "S4" or row["speed"] is None or row["angle_deg"] is None:
            continue
        key = f"{float(row['speed']):g}mps_{float(row['angle_deg']):g}deg"
        group = e2.setdefault(key, {"speed": row["speed"], "angle_deg": row["angle_deg"], "detectors": {}})
        for detector in ("B1", "C1"):
            metrics = group["detectors"].setdefault(detector, {"detected": 0, "events": 0, "latencies": []})
            metrics["detected"] += row[detector]["detected"]
            metrics["events"] += row[detector]["events"]
            if row[detector]["latency_mean_seconds"] is not None:
                metrics["latencies"].append(row[detector]["latency_mean_seconds"])
    for group in e2.values():
        for metrics in group["detectors"].values():
            metrics["TPR"] = metrics["detected"] / metrics["events"] if metrics["events"] else None
            metrics["latency_mean_seconds"] = (
                float(np.mean(metrics.pop("latencies"))) if metrics["latencies"] else None
            )
    output["E2"] = e2
    speed_groups = {}
    for group in e2.values():
        c1_metrics = group["detectors"].get("C1", {})
        speed = float(group["speed"])
        speed_groups.setdefault(speed, []).append(
            c1_metrics.get("TPR") if c1_metrics.get("events") else None
        )
    eligible_speeds = [
        speed
        for speed, tprs in speed_groups.items()
        if len(tprs) == 3 and all(tpr is not None and tpr >= 0.95 for tpr in tprs)
    ]
    output["v_safe"] = min(eligible_speeds) if eligible_speeds else None
    output["v_safe_rule"] = "lowest speed with TPR >= 0.95 at every tested angle"

    e3 = {}
    for detector in ("B1", "C1"):
        s3_rows = [row for row in rows if row["scenario_group"] == "S3"]
        false = sum(row[detector]["false_alarms"] for row in s3_rows)
        seconds = sum(row["duration"] for row in s3_rows)
        rate = false / seconds * 3600 if seconds else None
        ci = None
        try:
            from scipy.stats import chi2

            if seconds and false >= 0:
                lo = 0.5 * chi2.ppf(0.025, 2 * false) / seconds if false else 0.0
                hi = 0.5 * chi2.ppf(0.975, 2 * (false + 1)) / seconds
                ci = [lo * 3600, hi * 3600]
        except ImportError:
            pass
        e3[detector] = {
            "false_alarms": false,
            "duration_hours": seconds / 3600 if seconds else 0.0,
            "false_alarms_per_hour": rate,
            "exact_poisson_95_ci_per_hour": ci,
            "targets_per_hour": [5, 20],
        }
    output["E3"] = e3
    os.makedirs(os.path.dirname(os.path.abspath(args.output)), exist_ok=True)
    with open(args.output, "w") as handle:
        json.dump(output, handle, indent=2)
    print(json.dumps(output, indent=2))


if __name__ == "__main__":
    main()
