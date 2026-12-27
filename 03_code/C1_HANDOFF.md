# C1: what is left to do (for Cumali and Cumali's Claude)

> ✅ **Update 27.12.2026: all fixes below are in `main`, the calibration is done and E1–E6 are finished.** Results and thresholds (impact 6.90, stall 0.501): [`EXPERIMENTS.md`](EXPERIMENTS.md). The rest of this file is the history. `c1_calibration.json` and `e1_e3_results.json` are outdated; use `e_results/`.

Written 26.12.2026, 22:15, against `main` at `c6a4064`. Submission closes **28.12.2026 08:00**.

**Cumali:** open Claude in the repo and say: *"Read `03_code/C1_HANDOFF.md` and do it with me."*

**Claude:** you are helping Cumali, who owns C1. Go through the steps in order, explain each change (Cumali has to defend it in the Q&A), and run the check after each step. Do not touch `bump_memory/core/memory.py`, the planner or the worlds: other members own them.

## Where C1 stands

`c6a4064` works in flight **if the calibrated values are passed by hand**: it reached the goal in 8/8 worlds. The remaining problems:

| # | Problem | Evidence | Cause |
|---|---|---|---|
| 1 | With default parameters C1 alarms all the time | S3, no contact at all: 2894 false alarms in 24 min | The launch file, the node and `C1Detector` still default to gain 2.0 and thresholds 1.5 / 1.5 |
| 2 | False alarms even with the calibrated values | S3: 6 in 24 min (15/h; the impact target is 5/h) | `response_gain = 2`: every step in our own command looks like an impact. `calibrate.py` fits gain **0**, then replaces it with 2.0 |
| 3 | The impact channel is off almost half of the time | `last_impact_ready` is true for only 55% of the samples | `_window_ready` compares the age of the oldest kept sample with the window, but `_trim` has already removed samples of that age, so the result depends on float rounding |
| 4 | Sometimes the direction is wrong, and the drone recovers **into** the glass | S4: more than 30° off in 4 of 30 hits | The direction is taken at the largest **jerk**. The jerk is just as large when the spike ends, and there the residual is only noise. Problem 3 makes this more likely |
| 5 | The calibrated stall alarm can never fire | Threshold 5.13, but the score is at most 1 m/s ÷ 0.2 = 5.0 | The deficit is in m/s, so slow flight can never reach the threshold |

## The fix

[`c1_fix.patch`](c1_fix.patch) solves all five. It is tested but **not applied**, because C1 is Cumali's part.

```bash
cd <repo root>
git pull
git apply --check 03_code/c1_fix.patch   # no output = it fits
git apply 03_code/c1_fix.patch
cd 03_code && ./ros.sh build && ./ros.sh test
```

On Windows, if the check complains about whitespace or line endings, add `--ignore-whitespace` to both commands. If it does not apply because C1 has changed since, make the same changes by hand:

1. **Defaults:** gain 0, impact threshold 15, stall threshold 0.6 in `C1Detector`, in the node parameters and in `demo.launch.py`. In `calibrate.py`, keep gain 0 when the fit gives 0.
2. **Readiness:** measure the time since the first sample, not the age of the oldest kept sample.
3. **Direction:** use the sample with the largest residual norm in the window. `_unit()` already flips the sign, so do not negate again.
4. **Stall:** score = missing share of the commanded horizontal speed, `(commanded − measured along the command) / commanded`, only when the command is above 0.05 m/s. Alarm when the **smallest** score in the last 1.5 s is above the threshold. The direction is the commanded direction. Restart the window after every alarm.

## B1: use the sliding window as in the paper

Our B1 must behave like Air Bumper, otherwise the comparison with C1 is not fair. Two points:

**1. When the alarm fires.** The paper (Sec. IV-A) and the original code (`02_baseline_code/air_bumper/src/imu_detection.cpp`, `check_collision_accel` and `imu_cb`) wait for N = 10 samples after the first one above the threshold and then use the **strongest** one. Our `b1_detector.py` alarms on the **first** sample above the threshold, so the direction comes from that sample, even if a stronger one follows.

Fix: [`b1_window.patch`](b1_window.patch), tested, **not applied**. It changes only `b1_detector.py`, so it can be applied together with the C1 patch:

```bash
git apply --check 03_code/b1_window.patch && git apply 03_code/b1_window.patch
```

- Samples −25, −48, −30 m/s²: the old code would alarm at 25, the patch reports 48.
- S4 recordings: still 32/36 contacts and 0 false alarms. Live: goal reached in `detour` and `S1-03`.
- The alarm comes about 36 ms later (10 samples at 250 Hz). This is part of Air Bumper's method: include it when you compare delays.
- **Expect no change in the direction numbers.** In our recordings the first sample is also the strongest one in 26 of 26 hits at 20 m/s² (28 of 30 at 5 m/s²), and the mean direction error stays at about 7°. The reason to change it is that B1 then follows the paper.

**2. N is a number of samples, not a time.** Our IMU runs at 250 Hz, so N = 10 is **0.04 s**. At 50 Hz the same N is 0.2 s, five times longer. State our rate and the window in seconds in the report. ⚠️ 50 Hz for the original simulation is not confirmed: it reads `mavros/imu/data`, but no rate is written in the paper or in the copied code. Keep N = 10 as in the paper. A 0.2 s window (N = 50) gave the same directions on our recordings.

## How to check it

No simulator needed, about a minute:

```bash
./ros.sh python3 detector_data/check_c1.py detector_data/s3_cal detector_data/s4_cal detector_data/logs/s4_stuck
```

On Windows, run the same `python` command in a shell where ROS 2 is active.

| Recorded flights | `main` defaults | `main` + calibrated values | With the patch |
|---|---|---|---|
| S3, no contact, 24 min: false alarms | 2894 | 6 | **0** |
| S4, 30 hits: first contact found | 30/30 | 30/30 | **30/30** |
| S4: wrong direction (> 30°) | 4 | 4 | **0** |

Live flights with the patch (training and demo worlds):

| Test | Result |
|---|---|
| 8 worlds × 2 seeds, C1 + C2 | first contact found 16/16, 1 false alarm, goal reached 14/16. The other two are `door`, where the closed glass is the only way and 60 s is too short at τ = 240 |
| S4, 15 hits at 0.1–1.0 m/s | 15/15 found, 0 false alarms |
| S4 with the impact channel switched off, 9 flights | **stall found 9/9 after 1.5 s**, and the drone got free |

To fly it: `./ros.sh python3 batch.py my_test --worlds detour,S1-03,S2-02 --detector c1 --memory c2 --duration 60 --log-data -j 3`

## Then, in this order

1. **Calibrate again**, because the scores have changed: `./ros.sh python3 detector_data/calibrate.py detector_data/s3_cal detector_data/c1_calibration.json`. With the patch this gives impact 7.07 and stall 0.468.
   - ⚠️ On 12 other S3 flights (24 min) these values gave 3 impact and 18 stall false alarms: 7.5/h and 45/h, above the targets of 5/h and 20/h. The hand-set 15 / 0.6 gave 0. The conformal method assumes independent samples, but samples 4 ms apart are not. Calibrate on one maximum per 0.1 s decision (proposal, Section C1c) and on more flights.
   - Decide with the team which values fly, and write in the report how they were chosen.
2. **Get the numbers on unseen data.** `e1_e3_results.json` is measured on the same flights it was calibrated on, and with the old C1, so it cannot go into the report. Use the S3/S4 **test** worlds (`--split test`), once, after the thresholds are fixed.
3. **Set `v_safe` from E2.** `evaluate.py` takes the lowest speed at which *any* angle passes. It should be the lowest speed at which *all* angles pass. Tell Ahmet the value, C2 uses it.
4. **Compare with a retuned B1.** With its threshold at 5 m/s² instead of 20, B1 also finds 30/30 hits with 0 false alarms on these recordings. The report must say so. What C1 adds is the stall channel: it still works when the IMU shows no spike.

## Logs

In [`detector_data/logs/`](detector_data/logs/README.md): flights with the current defaults, flights with the patch, and 15 flights stuck at the glass for the stall channel.
