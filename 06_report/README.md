# Final report

⚠️ **Submission closes Monday 28.12.2026 at 08:00.**

IEEE conference LaTeX, **5–8 pages**. Requirements: [`00_course/final_deliverables.md`](../00_course/final_deliverables.md).

```bash
cd 06_report && latexmk -pdf main.tex      # or upload this folder to Overleaf
```

- Red `[TODO name: ...]` = text to write; the name is the owner. Black text is already written, please review it.
- **Before submitting:** no `\todo` left. `\todosfalse` at the top of `main.tex` only hides them, so check with `grep -n '\\todo{' main.tex`.
- Only write results that were measured. If an experiment was not run, say so under limitations.

| Section | Owner | Status |
|---|---|---|
| Abstract, Conclusion | all | ❌ last, once results are in |
| Project Description, Related Work | Ahmet | ⚠️ draft from the proposal |
| Problem Definition | Cumali (detection), Ahmet (memory) | ⚠️ draft |
| Methodology: simulation, planner | Egemen | ❌ |
| Methodology: C1 | Cumali | ❌ |
| Methodology: recovery, C2 | Ahmet | ⚠️ draft |
| Experiments, Results: E1–E3, E6 | Cumali | ❌ |
| Experiments, Results: E4 | Ahmet | ⚠️ draft with final numbers |
| Experiments, Results: E5 | Egemen | ❌ |
| Team Roles | each member writes their own | ❌ |
