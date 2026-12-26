# Flight logs for C1 (26.12.2026)

Recorded with the current simulator (Egemen's fixed IMU and planner). Training and demo worlds only, no test worlds. What to do with them: [`../../C1_HANDOFF.md`](../../C1_HANDOFF.md).

| Folder | What | Look at |
|---|---|---|
| `c1_main_defaults/` | C1 from `main` with its default parameters, 3 worlds | ❌ alarms without contact, never reaches the goal |
| `c1_fixed/` | C1 with `c1_fix.patch`, the same 3 worlds + S3-00 (wind, no contact) | ✅ one alarm per contact |
| `c1_fixed_stall_only/` | With the patch, impact channel switched off, 3 worlds | ✅ stall alarm after 1.5 s |
| `s4_stuck/` | 15 S4 flights with detection switched off: the drone stays pressed against the glass | Test data for the stall channel |
| `c1_c6a4064_calibrated_live.txt` | One line per flight: `c6a4064` with the calibrated values passed by hand | Goal reached in 8/8 C1 flights |

Every flight has:

- `launch_log.txt`: all ROS output. Search for `alarm` (C1: channel, score, direction) and `mark at` (C2).
- `summary.json`: goal time, contacts, blocked time.
- `log.csv`: position and state over time.
- `telemetry.npz`: IMU, odometry, commands, **true contacts** and alarms, the input of `check_c1.py`, `replay.py`, `calibrate.py`. Columns are listed at the top of `bump_memory/data_logger.py`.
- `metadata.json`: world, seed, wind, impact speed and angle.

⚠️ In `s4_stuck/` the summary says 0 collisions, because detection was off. The true contacts are in `telemetry.npz`.
