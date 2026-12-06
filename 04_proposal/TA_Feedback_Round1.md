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
| 1 | Scope too large → split into **core** and **additional** experiments | Sec. 5 (experiments E1–E6, compute budget: 6 configs × 3 speeds × 3 seeds), Sec. 2 (≈10 h calibration + ≥ 50 h false-alarm test + ≈2,000 collisions), Sec. 6 (timeline, "minimum scope") | All | ⚠️ Open |
| 2 | Reference Tables I–V in the text | `latex/proposal.tex`: the tables `tab:env` (I), `tab:lim` (II), `tab:base` (III), `tab:exp` (IV) and `tab:team` (V) have labels, but the text never cites them with `\ref` | All (one pass) | ⚠️ Open |
| 3 | C2's 0.3 m/s speed limit relies on C1 detecting gentle contacts, which L1 says fall below the threshold | Sec. 3 (L1), Sec. 4 (C1 features, C2(c) speed limit), Sec. 5 (RQ1, E1), Sec. 6 ("low-speed contact study" is currently only "if time permits") | Cumali (C1) + Ahmet (C2) | ⚠️ Open |

## 💡 First ideas for the revision (to be decided by the team)

- **Point 1:** use the proposal's own minimum scope (B1 + C1 + E1–E3) as the starting point for the **core** set. Move the rest (e.g., the full B0–B4 grid, E6 sensitivity, extra speeds/seeds) to **additional**. Shrink the data targets to match.
- **Point 2:** add `Table~\ref{tab:...}` at the first mention of each table. Check that the numbering I–V in the PDF matches the text.
- **Point 3:** make the low-speed contact study a **core** experiment: report TPR against impact speed (incl. 0.3 m/s) at the calibrated false-alarm rate. Point out the features that do not rely on an acceleration spike (setpoint-tracking error while pushing, angular-rate residual). Choose the C2 speed limit from the measured detection curve rather than fixing it in advance, or add a fallback if gentle contacts are still missed.
