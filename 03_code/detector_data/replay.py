"""Runs C1 and B1 on recorded flights, without a simulator. Ground truth = cage contact sensor.

  ./ros.sh python3 detector_data/replay.py detector_data/s3_cal      (or detector_data/s4_cal)

An alarm within 1 s after a contact starts = detected. Alarms > 1 s away from any contact = false."""
import glob, json, os, sys
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../ros2_ws/src/collision_detection"))
from collision_detection.b1_detector import B1Detector
from collision_detection.c1_detector import C1Detector
from collision_detection.frames import inverse_rotate_vector, rotate_vector

tot = {}
for d in sorted(glob.glob(os.path.join(sys.argv[1], "*", "telemetry.npz"))):
    z = np.load(d); name = os.path.basename(os.path.dirname(d))
    imu, od, cmd, con = z["imu"], z["odom"], z["cmd_vel"], z["contacts"]
    con = con[np.argsort(con[:, 0])]
    up = od[np.argmax(od[:, 3] > 1.0), 0]                     # flight starts when z passes 1 m
    ev = []
    for t in con[:, 0]:
        if ev and t - ev[-1][1] <= 0.5: ev[-1][1] = t
        else: ev.append([t, t])
    # C1 and B1 with their default parameters: change them here to try others
    b1, c1, alarms = B1Detector(), C1Detector(), {"B1": [], "C1": []}
    io, ic = np.searchsorted(od[:, 0], imu[:, 0], "right") - 1, np.searchsorted(cmd[:, 0], imu[:, 0], "right") - 1
    for r, o, k in zip(imu, io, ic):
        a = b1.update(r[1:4], r[0])
        if a: alarms["B1"].append((r[0], rotate_vector(a.direction, od[max(o, 0), 4:8])))
        q = od[max(o, 0), 4:8]
        vb = inverse_rotate_vector(od[o, 8:11], q) if o >= 0 else None
        a = c1.update(r[0], r[1:4], r[4:7], cmd[k, 1:4] if k >= 0 else None, vb)
        if a: alarms["C1"].append((r[0], rotate_vector(a.direction, q)))
    T = imu[-1, 0] - up; meta = json.load(open(os.path.join(os.path.dirname(d), "metadata.json")))
    row = f"{name:26s} {T:5.0f}s contacts={len(ev)}"
    if meta["approach"]: row += f" v={meta['approach']['speed']} a={meta['approach']['angle_deg']:.0f}"
    corr = np.abs(imu[:, 1:4] - [0, 0, 9.80665]).max(1)
    if ev: row += f" peak={corr[(imu[:,0]>=ev[0][0]-.05)&(imu[:,0]<=ev[0][0]+1)].max():.1f}"
    else: row += f" peak={corr[imu[:,0]>up].max():.1f}"
    for n, al in alarms.items():
        al = [x for x in al if x[0] > up]
        hit = [next((x for x in al if s - .02 <= x[0] <= s + 1), None) for s, e in ev]
        fa = sum(all(not (s - .02 <= x[0] <= e + 1) for s, e in ev) for x in al)
        row += f" | {n}: hit {sum(h is not None for h in hit)}/{len(ev)} false {fa}"
        t = tot.setdefault(n, [0, 0, 0, 0.0]); t[0] += sum(h is not None for h in hit); t[1] += len(ev); t[2] += fa; t[3] += T
    print(row)
for n, (h, e, f, T) in tot.items(): print(f"TOTAL {n}: detected {h}/{e}, false {f} in {T/60:.1f} min = {f/T*3600:.0f}/h")
