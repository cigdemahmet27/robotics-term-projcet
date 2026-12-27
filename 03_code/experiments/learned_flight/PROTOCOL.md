# Additional experiment: does the learned C1 keep the false-alarm target in new worlds? (written 27.12.2026 before the flights)

Why: the logistic regression looked better offline on the S3 test worlds, but it was trained after the flight settings were frozen.
Rules: model and threshold are fixed from the old training and calibration flights (impact 2.5/h, stall as in C1 2.5/h). No change after the flights.
1. **False alarms:** 20 new wind worlds from the same generator (S3-20 to S3-39, never flown) x 5 seeds x 120 s, about 3.3 h, no contact. All detectors on the same recordings.
2. **Gentle contacts:** 15 new glass worlds (S4-45 to S4-59) x 4 seeds = 60 contacts.
3. **Live:** learned C1 + C2 flies in the 20 new wind worlds (1 seed) and in S2 test (3 seeds); the fixed-formula C1 + C2 flies the same wind flights. S2 was already used in E5, so it only checks that the full system still works.
Main result: false alarms per hour of learned C1 against the target of 5 and against the fixed formula.

## Afterwards (27.12.2026)

Results: "Additional" section of `../../EXPERIMENTS.md`. The wider calibration was not part of this plan; it was added after these results.
Files: `c1_learned.py` (detector) and `c1_node.patch` (switches the C1 node to it when `C1_LEARNED=model.json` is set) are not part of the normal build. `fit.py` trains, `ev.py` evaluates; `ev.py` expects the repo clone in `run/` next to it.
