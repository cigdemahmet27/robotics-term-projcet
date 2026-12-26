# Recorded flights for tuning the detectors (26.12.2026)

19 flights in Egemen's S3 and S4 **training** worlds, with IMU, odometry, commands and true contacts. C1 can be tuned on them in seconds, without a simulator:

```bash
cd 03_code
./ros.sh python3 detector_data/replay.py detector_data/s3    # collision-free: counts false alarms
./ros.sh python3 detector_data/replay.py detector_data/s4    # glass hits at 0.1-1.0 m/s
```

On Windows, run the same `python` command in a shell where ROS 2 is active. New recordings: `batch.py ... --log-data`.

## Results with the current code (commit `0598bed`)

| | B1 (Air Bumper, 20 m/s²) | C1 (current parameters) |
|---|---|---|
| **S3**: 4 flights, 6 min, wind + sharp turns, no contact | ✅ 0 false alarms | ❌ 721 false alarms (2 per second, the lockout limit) |
| **S4**: first contact in 15 flights | ⚠️ 9/15 detected | ⚠️ alarm in 15/15, but see below |

Per flight: [`results_s3.txt`](results_s3.txt), [`results_s4.txt`](results_s4.txt). These count every contact (18 in S4), so the totals there are 11/18 and 18/18.

- ⚠️ **5 of C1's 15 alarms are misleading** (S4-00, 04, 07, 08, 09). The IMU shows no impact there, and the alarm comes with the oracle's recovery command, not before it.
- ⚠️ **The IMU misses some impacts.** Peak acceleration was 0.5 m/s² in one 0.5 m/s hit but 115 m/s² in a 0.3 m/s hit. Likely cause (not proven): the impact is shorter than the time between two IMU samples (4 ms). Fix this before E2, otherwise E2 measures luck.
- ⚠️ **B1 gave no false alarm in S3.** Peak acceleration was at most 1.9 m/s², far below 20. So far this does not support the claim that wind triggers Air Bumper's threshold.

**Do not report these numbers as E1–E3 results.** They come from training worlds, with one flight each and an uncalibrated C1.

E4 results (memory): [`../e4_results/`](../e4_results/), explained in [`../E4.md`](../E4.md).
