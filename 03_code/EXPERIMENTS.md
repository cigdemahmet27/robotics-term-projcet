# E1–E6: protocol and results

## Results in short (27.12.2026)

![E2, E3 and E5](e_results/results.png)

| Question | Answer |
|---|---|
| **RQ1** Does C1 find gentle contacts? | ✅ Yes: 300/300 at 0.1–1.0 m/s. B1 with the paper's 20 m/s² found 249/300, and only 11/60 at 0.1 m/s |
| Is that because of C1's formula? | ❌ No. **B1 with a retuned threshold also found 300/300.** The gain comes from the threshold |
| **RQ1** Does the false-alarm target hold? | ⚠️ Not with the frozen thresholds: **8.2/h** for a target of 5/h. ✅ With a wider calibration (14 instead of 4 wind worlds, offline, done after the test): **4.8/h**, and **4.2/h** in 20 new worlds. ⚠️ C1 is not reliably better than the retuned B1 |
| **RQ2** Is C1's direction better? | ⚠️ Practically no: 9.3° vs. 9.5° median error |
| **RQ3** Does forgetting help? | ✅ With changing obstacles: goal in 6/6 worlds vs. 3/6. ⚠️ It costs about 4–5 s to the first goal on static glass |
| **RQ4** Full system? | ✅ S2: goal in 18/18 flights vs. 8/18. ⚠️ S1: 4.0 s slower. ⚠️ S3: 11 false alarms vs. 0, and one of them led to a real contact |

With 6 worlds per set, **no S2 or S3 difference is significant** after Holm correction. No flight crashed.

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

## Results in detail

About 1,100 valid flights. All tables can be made again from `e_results/` with `experiments/stats.py`.

### E2: gentle contacts (S4 test, 300 contacts)

Contacts found within 1 s, exact 95% intervals:

| Detector | 0.1 m/s | 0.2 m/s | 0.3, 0.5 and 1.0 m/s (each) | All | Median delay |
|---|---|---|---|---|---|
| B1, 20 m/s² (paper) | **11/60** [0.10, 0.30] | 58/60 [0.88, 1.00] | 60/60 [0.94, 1.00] | 249/300 [0.78, 0.87] | 36 ms |
| B1, retuned to 5/h | 60/60 | 60/60 | 60/60 | 300/300 [0.99, 1.00] | 36 ms |
| C1, 5/h or 20/h | 60/60 | 60/60 | 60/60 | 300/300 [0.99, 1.00] | under 4 ms |

B1's 36 ms is its window of 10 samples, not a slower reaction. All first contacts were found by the impact, so E2 does **not** test the stall channel.

### E3: false alarms (S3 test, 10.0 h without contact)

| Detector | Target | Measured per hour [95% Poisson] | [95% over worlds] | Impact / stall | S3-14 … S3-19 |
|---|---|---|---|---|---|
| **C1** | 5/h | **8.2** [6.5, 10.1] | [1.2, 16.5] | 77 / 5 | 0, 12, 28, 0, 42, 0 |
| C1 | 20/h | 48.6 [44.4, 53.1] | [9.2, 98.0] | 477 / 11 | 0, 89, 147, 0, 249, 3 |
| B1, retuned | 5/h | 24.9 [21.9, 28.2] | [0.9, 55.3] | 250 / – | 0, 8, 88, 0, 153, 1 |
| B1, retuned | 20/h | 95.8 [89.8, 102.0] | [6.4, 203.1] | 961 / – | 7, 45, 361, 0, 542, 6 |
| B1, 20 m/s² (paper) | – | 0 [0, 0.4] | [0, 0] | 0 / – | 0 everywhere |

**The target does not hold.** All 82 false alarms of C1 (5/h) are in the three test worlds with the strongest gusts (standard deviation 2.27, 2.32 and 2.40 m/s). The strongest calibration world had 2.23. Conformal calibration needs calibration and test data from the same conditions, and four calibration worlds did not cover these gusts. The alarms of one world are not independent, so the interval over worlds is the more honest one.

### E4: permanent memory vs. C2, repeated with the new planner and contact physics (oracle detector)

| Worlds | Metric | Permanent | C2 | Difference [95% CI] | p (Holm) |
|---|---|---|---|---|---|
| S2 (6) | Goal reached in most seeds | 3/6 | **6/6** | +0.50 [+0.17, +0.83] | 1.000 |
| | Time to goal (s) | 156.1 | 44.5 | −111.6 [−206.7, −16.8] | 1.000 |
| | Goal blocked (s) | 195.7 | 28.5 | −167.3 [−264.9, −64.3] | 0.938 |
| | Repeated contacts | 0 | 0.28 | +0.28 [0, +0.61] | 1.000 |
| S1 (9) | Flights with goal reached | 27/27 | 26/27 ⚠️ | | 1.000 |
| | Time to goal (s), as flown | 21.1 | 36.7 | +15.7 [+3.8, +36.6] | 0.047 |
| | Time to goal (s), sensor failure flown again | 21.1 | 26.2 | +5.2 [+2.9, +7.7] | 0.047 |

⚠️ In one C2 flight (S1-24, seed 1) the simulated **contact sensor sent no data for the whole flight**. The oracle detector uses this sensor, so the drone pushed against the glass for 295 s. We scanned all 1,108 recordings and found no second case. The rule for invalid flights did not cover this, so the table shows both the original result and the one with this flight repeated (goal after 16.1 s, `e_results/e4_refly.csv`). Replayed on this recording, **C1 does raise stall alarms**.

The results agree with the first E4 ([`E4.md`](E4.md)): 3/6 vs. 6/6 in S2 and +4.3 s in S1.

### E5: B1 + permanent memory vs. C1 + C2 (3 flights per world)

| Worlds | Metric | B1 + permanent | C1 + C2 | Difference [95% CI] | p (Holm) |
|---|---|---|---|---|---|
| S2 (6) | Flights with goal reached | 8/18 | **18/18** | +0.56 [+0.17, +0.89] | 1.000 |
| | Time to goal (s) | 172.4 | 44.8 | −127.7 [−222.4, −36.6] | 1.000 |
| | Goal blocked (s) | 196.0 | 28.5 | −167.5 [−265.1, −64.2] | 1.000 |
| | Repeated contacts | 0 | 0.17 | +0.17 [0, +0.50] | 1.000 |
| S1 (9) | Flights with goal reached | 27/27 | 27/27 | 0 | 1.000 |
| | Time to goal (s) | 21.7 | 25.6 | +4.0 [+2.0, +6.0] | 0.094 |
| S3 (6) | False alarms per flight | 0 | 0.61 (11 in 1.5 h) | +0.61 [0, +1.28] | 1.000 |
| | True contacts per flight | 0 | 0.06 (1 in total) | +0.06 [0, +0.17] | 1.000 |

- Most of the gain in S2 comes from the memory: E4, with a perfect detector, shows the same difference.
- In S3-16 (seed 3) a false alarm made the drone back off into a visible obstacle. A false alarm is not harmless.
- In world S2-14 the closed door is the only way. C2 waits about 170 s until its belief falls to 0.5.

### E1 and E6: closed-loop flights and direction

In the 90 flights of E4 (158 contacts), every detector found every recorded contact (S1 114/114, S2 44/44). C1 gave 2 false alarms outside the flight with the sensor failure, B1 gave 1 inside it.

| Median direction error | B1 | C1 |
|---|---|---|
| S4 (300 contacts, B1 retuned) | 9.5° | 9.3° |
| S1 / S2 | 11.8° / 12.4° | 10.2° / 12.4° |

In S4 the mean difference per world is 0.15° (p = 0.007): significant, but too small to matter. The fitted response gain is 0, so C1's "residual" is the measured acceleration without gravity.

### Logistic regression from the proposal (offline)

Trained on 100 flights in training worlds, threshold from the S3 calibration flights, tested once. Impact only, target 5/h, counted as 0.1 s decisions:

| Score | Contacts found | False decisions per hour | AUC |
|---|---|---|---|
| C1's fixed formula | 300/300 | 17.8 | 1.000 |
| B1's score | 300/300 | 27.2 | 1.000 |
| **Logistic regression** | 300/300 | **4.8** | 1.000 |

**The learned score kept the target in the strong gusts and the fixed formula did not.** It also uses the commanded and the measured speed. **This did not hold in 20 new worlds (15.3/h), see the next section.** These numbers are higher than in E3 because a long alarm counts several times here and the whole target goes to one channel.

### Additional: new wind worlds, wider calibration and the learned model in flight (27.12.2026)

Planned after E3. Rules, code and model: [`experiments/learned_flight/`](experiments/learned_flight/). Numbers: `e_results/wide_calibration.json`, thresholds: `e_results/thresholds_wide.json`. 20 new S3 worlds (S3-20 to S3-39, 3.3 h without contact) and 15 new S4 worlds (60 contacts). "Wide" adds the 10 S3 training worlds to the 4 calibration worlds. No test world was used for calibration.

| Detector (target 5/h) | False alarms/h, E3 worlds | False alarms/h, new worlds | Contacts |
|---|---|---|---|
| C1, frozen thresholds (6.90 / 0.501) | 8.2 [1.2, 16.5] | 19.4 [9.3, 30.5] | 360/360 |
| ⭐ **C1, wide (7.05 / 0.536)** | **4.8** [0.8, 9.6] | **4.2** [1.2, 8.1] | 360/360 |
| B1 retuned, frozen (1.93) | 24.9 [0.9, 55.3] | 8.7 [2.4, 16.7] | 360/360 |
| B1 retuned, wide (1.97) | 15.8 [0.7, 34.4] | 5.7 [1.5, 10.8] | 360/360 |
| Learned model + stall, old calibration worlds | not run | 23.6 [12.9, 35.3] | 60/60 (new only) |

Intervals: 95% bootstrap over worlds.

- ✅ **The wider calibration meets the target on both sets.** Most of the gain is in the stall channel (41 alarms → 1 in the new worlds).
- ⚠️ It was chosen after seeing E3, checked on recordings only, and **not flown**. E5 used the frozen thresholds.
- ❌ **The learned model is not better.** Live in the new worlds (20 flights each): 18 alarms, formula 20. One of the learned flights has a recorded contact. Full system with the learned model in S2: goal in 18/18 flights. The learned model was not tested with the wider calibration.

## Differences from the proposal

- No PX4: Gazebo's velocity controller. All flights at v_max = 1.0 m/s; 0.5 m/s was not flown.
- C1 flies with a fixed formula instead of the logistic regression. The regression was flown afterwards and was not better.
- `v_safe` = 0.3 m/s is not the lowest reliable speed (0.1 m/s), because 0.3 flew more legs without more repeated contacts.
- The recovery distance of E6 was not measured. A1–A3 were not run.
