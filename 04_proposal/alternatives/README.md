# Round-2 Drafts: Comparison and Merge

> The **merged** version is the main proposal: [`../Proposal_AirBumper.pdf`](../Proposal_AirBumper.pdf) (source `../latex/proposal.tex`, Markdown copy `../Proposal_AirBumper.md`).
> This folder keeps the two drafts it was built from, so the team can compare them. Status: ⚠️ waiting for Egemen's review (06.12.2026).

| File | Who | What it is |
|---|---|---|
| [`Ours_Round2_v1.pdf`](Ours_Round2_v1.pdf) | Ahmet Enes (with Claude) | First round-2 revision (commit `03914da`) |
| [`Cumali_Round2_draft.pdf`](Cumali_Round2_draft.pdf) | Cumali | Cumali's own round-2 revision, written separately from the round-1 text |
| [`../Proposal_AirBumper.pdf`](../Proposal_AirBumper.pdf) | Merged | ⭐ v1 as the base + the corrected parts from Cumali's draft |
| [`../proposal_round2_final.pdf`](../proposal_round2_final.pdf) | Cumali + consistency fixes | ⭐ Final: identical to `Proposal_AirBumper.pdf` |

## 🔀 How the two drafts differ

| Topic | Ours v1 | Cumali's draft | Merged ⭐ |
|---|---|---|---|
| Core experiments | E1 detection, E2 low-speed, E3 calibration, E4 memory, E5 full system | E1 detection, E2 calibration, E3 low-speed, E4 estimation, E5 memory | E1–E5 from v1 + **E6 estimation** (offline, reuses the E1 logs) |
| Full system (C1 + C2 flying together) | ✅ Core (E5) | ❌ Additional only | ✅ Core (E5) |
| Worlds / speeds | 30/20/15, {0.5, 1.0} m/s | 60/45/30, {0.5, 1.0, 1.5} m/s | 30/20/**20** (whole-world splits), {0.5, 1.0} m/s |
| Gentle-contact detector | Two channels: impact (0.1 s) + **stall (0.5 s)**, α/2 each | One regression, two feature groups, all in a 0.1 s window | v1 |
| Alarm-event definition (sliding vs. non-overlapping windows) | ✅ Fixed (decision every 0.1 s, 0.5 s lockout) | ⚠️ Still inconsistent | v1 |
| Low-speed sweep | 0.1–1.0 m/s × 3 angles (300 contacts) | 0.3–1.5 m/s × 2 angles (160 contacts), B1 vs. C1 at 5 and 20/h | v1 speeds + Cumali's B1 vs. C1 at 5 and 20/h |
| Speed-limit rule | ❌ "**highest** speed with TPR ≥ 0.95" (wrong: it would pick the fastest speed) | ✅ "**lowest** speed with TPR ≥ 90%" | ✅ **Lowest** speed with TPR ≥ 0.95 at 5/h; the follower holds that speed near marks |
| Fallback if slow contacts are missed | Unconfirmed marks stay lethal until they decay | Invisible marks lethal at the first hit; unseen/visible marks still decay | Cumali's |
| "Threshold is not relaxed for low speeds" | — | ✅ | ✅ Taken from Cumali |
| Training speed range of the regression | — | 0.3–1.5 m/s | ✅ 0.1–1.0 m/s (S1, S2, S4 training worlds) |
| Third question in Sec. III + L1 row mentions C2 | — | ✅ | ✅ Taken from Cumali |
| Timeline | Dated weeks (7–29 Dec) | Four phases, no dates | v1 dates + Cumali's "C1 and C2 owners agree on the E2 result first" |
| Length | 4 pages incl. references | 4 pages + references on page 5 | 4 pages + references on page 5 (allowed: 4 + 1) |

## ❓ Open points for Egemen

- Do you agree with keeping the full-system comparison (E5) in the core? It adds about 2 h of simulated flight and contact trials for you to run.
- Is one night of batch runs (≈23 h simulated flight, 3 containers, about 8 h) realistic on your machine?
- Anything in Table V (your role) to change?
