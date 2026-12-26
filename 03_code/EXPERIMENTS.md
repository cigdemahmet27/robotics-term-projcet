# E1–E6: protocol and results

## Protocol (written 26.12.2026, 23:30, before any test world was flown for these experiments)

Code: commit `65856bf`, run from a frozen copy. Simulator: Gazebo Harmonic with its own velocity controller (**no PX4**).

| Step | Worlds | Flights | What is decided or measured |
|---|---|---|---|
| Thresholds | S3 calibration (4 worlds × 15 seeds, 2 h) | 60 | Thresholds of C1 and of the retuned B1 |
| Low speed | S4 calibration (5 speeds × 3 angles × 10 seeds) | 150 | Which impact speeds C1 detects reliably |
| `v_safe` | S1 + S2 calibration (10 worlds) | 10 per candidate | `v_safe` for C2 |
| **E5** full system | S1, S2, S3 test (21 worlds × 3 seeds × 2 systems) | 126 | B1 + permanent memory vs. C1 + C2 |
| **E2** low speed | S4 test (15 conditions × 20 seeds) | 300 | Detection rate and delay per speed |
| **E3** false alarms | S3 test (6 worlds × 50 seeds, 10 h) | 300 | Measured vs. target false alarms per hour |
| **E4** memory, repeated | S1, S2 test (15 worlds × 3 seeds × 2 memories) | 90 | As in [`E4.md`](E4.md), with the new planner and contact physics |

38 of the calibration flights were recorded earlier by Egemen with the same simulator (`detector_data/s3_cal`, `s4_cal`, seeds 1–2). E1 and E6 use the recordings of E2, E3 and E4.

### Rules fixed in advance

1. **C1 thresholds.** As in the proposal (Sec. C1c): one decision every 0.1 s (highest score in that interval) and split conformal calibration per channel. For a target of 5 false alarms/h each channel gets half, 2.5/h. The same for 20/h. The **5/h thresholds fly** in E5. Response gain 0 (the fit gives 0).
2. **B1.** The paper's 20 m/s² flies in E5. Offline, B1 is also evaluated with its threshold retuned to 5/h by the same conformal rule.
3. **Reliable speed.** C1 detects at least 29 of 30 calibration contacts within 1 s at that speed.
4. **`v_safe`.** Candidates: the lowest reliable speed (the proposal's rule) and 0.3 m/s (used so far), if reliable. Each flies the S1 and S2 calibration worlds with C1 + C2, 300 s. The choice is the highest share of worlds with the goal reached, then the fewest repeated contacts, then the most legs. This adds a step to the proposal, because a very low speed limit near marks can cost more than it protects.
5. τ_invisible = 240 s stays as calibrated in E4 (with the older planner; not repeated).
6. **Invalid flights.** A flight with less than 95% of the expected IMU samples (or without odometry or commands) is flown again, whatever its result (`experiments/validate.py`). Added after 1 of 172 calibration flights had no IMU data, before any test flight.
7. Test worlds are flown once. No parameter changes afterwards.

### Values fixed by the calibration (27.12.2026, 00:20, before the test flights)

| Value | Result |
|---|---|
| C1 thresholds at 5/h (fly in E5) | impact **6.90**, stall **0.501** |
| C1 thresholds at 20/h (offline only) | impact 6.23, stall 0.494 |
| B1 retuned to 5/h (offline only) | 1.93 m/s² |
| Reliable speeds | all five: C1 found 30/30 contacts at each of 0.1–1.0 m/s |
| `v_safe` | **0.3 m/s**. 0.1 and 0.3 both reached the goal in 10/10 worlds with 0.1 repeated contacts per flight; 0.3 flew more legs (23.3 vs. 20.6). See `e_results/vsafe.csv` |

### Definitions

- **True contact:** cage contact sensor, contacts less than 0.5 s apart are one event. Never an input of C1 or B1.
- **Detected:** alarm between 0.02 s before and 1 s after the start of the contact. The share found within 2 s is reported too, because the stall channel needs 1.5 s by design.
- **False alarm:** no true contact in the 2 s before it.
- **Unit of analysis:** the world, as in E4. Seeds change the start position (up to 0.15 m), sensor noise and wind; they are not new worlds.
- Intervals: exact binomial for detection, exact Poisson for false alarms, bootstrap over worlds for E4 and E5. Exact McNemar and Wilcoxon tests with Holm correction.

### Known limits

- S3 has no goal, so E5 on S3 compares legs, false alarms and crashes only.
- The doors and panels of S2 react to the first **alarm**, not to the first contact. If a detector misses the contact, the door never opens for it.
- In S4 there is one world per speed and angle. 20 seeds are 20 repeats of one world.
