# Recorded flights for the detectors

Flights with IMU, odometry, commands and true contacts, so C1 and B1 can be tested in seconds without a simulator.

| Folder | What |
|---|---|
| `s3_cal/` | 8 flights, 24 min, wind + sharp turns, **no contact**: false alarms and calibration |
| `s4_cal/` | 30 glass hits at 0.1–1.0 m/s, 0°/30°/45° |
| [`logs/`](logs/README.md) | Live flights with the current and the fixed C1, and flights stuck at the glass |

| Script | What |
|---|---|
| `check_c1.py` | ⭐ Short pass/fail numbers for C1: hits, delay, direction, false alarms |
| `replay.py` | C1 and B1 with default parameters, one line per flight |
| `calibrate.py` | Thresholds from collision-free flights → `c1_calibration.json` |
| `evaluate.py` | E1–E3 numbers → `e1_e3_results.json` |

```bash
cd 03_code
./ros.sh python3 detector_data/check_c1.py detector_data/s3_cal detector_data/s4_cal
```

New recordings: `batch.py ... --log-data`. **Current state and next steps of C1: [`../C1_HANDOFF.md`](../C1_HANDOFF.md).**

⭐ **Results for the report: [`../EXPERIMENTS.md`](../EXPERIMENTS.md).** The thresholds there replace `c1_calibration.json`.

⚠️ `e1_e3_results.json` is measured on the calibration flights, so it is **not** a result for the report.

The first recordings (`s3/`, `s4/`) were removed on 26.12.2026: they were made before the IMU fix and missed a third of the impacts. They are in the git history (`6175c59`).
