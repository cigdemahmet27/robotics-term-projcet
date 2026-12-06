# TA Feedback on the Round-1 Proposal

> Feedback on `Proposal_AirBumper.pdf` (submitted 10.11.2026). Recorded in the repo on 06.12.2026.
> The round-2 revision must address every point below. Round-2 deadline: TBA.

## 📝 Feedback (verbatim)

1. The scope is too large. Split your plan into core and additional experiments.
2. Refer to Tables I–V in the text.
3. C2 assumes C1 detects light contacts at 0.3 m/s, but L1 states that such contacts fall below the threshold. Make sure that C1 can detect them.

## 🗺️ Where each point applies (our notes)

| # | Point | Affected sections / files | Owner | Status |
|---|---|---|---|---|
| 1 | Scope too large → split into **core** and **additional** experiments | Sec. 5 (experiments E1–E6, compute budget: 6 configs × 3 speeds × 3 seeds), Sec. 2 (≈10 h calibration + ≥ 50 h false-alarm test + ≈2,000 collisions), Sec. 6 (timeline, "minimum scope") | All | ✅ Addressed (round 2) |
| 2 | Reference Tables I–V in the text | `latex/proposal.tex`: the tables `tab:env` (I), `tab:lim` (II), `tab:base` (III), `tab:exp` (IV) and `tab:team` (V) have labels, but the text never cites them with `\ref` | All (one pass) | ✅ Addressed (round 2) |
| 3 | C2's 0.3 m/s speed limit relies on C1 detecting gentle contacts, which L1 says fall below the threshold | Sec. 3 (L1), Sec. 4 (C1 features, C2(c) speed limit), Sec. 5 (RQ1, E1), Sec. 6 ("low-speed contact study" is currently only "if time permits") | Cumali (C1) + Ahmet (C2) | ✅ Addressed (round 2) |

## ✅ What we changed in round 2 (06.12.2026)

| # | Change in `latex/proposal.tex` / `Proposal_AirBumper.md` |
|---|---|
| 1 | Table IV split into **Core** (E1–E6, E6 = offline estimation) and **Additional** (A1–A3); Table III marks B0/B3/B4 as additional (core = B1, B2, Ours). Worlds 60/45/30 → 30/20/20, speeds {0.5, 1.0} m/s, ≈2 h calibration + ≈10 h false-alarm test instead of 10 h + ≥ 50 h; targets {5, 20}/h (1/h moved to A1). Core ≈ 23 h simulated flight (one night with 3 containers). New timeline 7–29 Dec, fallback B1 + C1 + E1–E3 |
| 2 | Tables I–V are cited with `\ref` at their first mention (Sections II, III, V, VI) |
| 3 | C1(b) now has two channels: **impact** (0.1 s window: residual norm, jerk, angular-rate residual) and **stall** (0.5 s window: commanded-vs-measured velocity deficit, tracking-error growth), each calibrated at α/2 (union bound). New **core experiment E2**: TPR and latency vs. impact speed {0.1–1.0} m/s × 3 angles × 20 repeats on scripted glass approaches (S4). C2(c): the fixed 0.3 m/s became **v_safe** = the **lowest** speed with TPR ≥ 0.95 within 1 s at 5/h in E2 (the follower holds that speed near marks); if none up to 0.5 m/s, invisible marks become lethal at the first hit while unseen/visible marks still decay. The threshold is not relaxed for low speeds |
| + | Also fixed: alarm events defined (decision every 0.1 s, 0.5 s lockout), so the false-alarm rate formula holds for overlapping windows; Section I shortened; body within 4 pages, references on page 5 |
| ⇄ | Merged with Cumali's draft (see [`alternatives/README.md`](alternatives/README.md)) |
| ✔ | Final check (06.12.2026) of Cumali's `proposal_round2_final`: S3 enlarged to 20 worlds so the 50/20/30 split is whole worlds; S4 has its own split (10/10/20 contacts per speed and angle), v_safe is set on the calibration split (≥ 29/30 detected) and TPR is reported on the test split with exact binomial intervals; the stall threshold is calibrated on gusty S3 worlds; the paper's own "fails to reach its target velocity" note is cited for the stall channel; E4 runs 3 seeds; budget recomputed to ≈23 h |

## 💡 First ideas for the revision (kept for history)

- **Point 1:** use the proposal's own minimum scope (B1 + C1 + E1–E3) as the starting point for the **core** set. Move the rest (e.g., the full B0–B4 grid, E6 sensitivity, extra speeds/seeds) to **additional**. Shrink the data targets to match.
- **Point 2:** add `Table~\ref{tab:...}` at the first mention of each table. Check that the numbering I–V in the PDF matches the text.
- **Point 3:** make the low-speed contact study a **core** experiment: report TPR against impact speed (incl. 0.3 m/s) at the calibrated false-alarm rate. Point out the features that do not rely on an acceleration spike (setpoint-tracking error while pushing, angular-rate residual). Choose the C2 speed limit from the measured detection curve rather than fixing it in advance, or add a fallback if gentle contacts are still missed.
