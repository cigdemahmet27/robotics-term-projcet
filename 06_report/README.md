# Final report

⚠️ **Submission closes Monday 28.12.2026 at 08:00.**

IEEE conference LaTeX, **5–8 pages**. Requirements: [`00_course/final_deliverables.md`](../00_course/final_deliverables.md).

```bash
cd 06_report && latexmk -pdf main.tex      # or upload this folder to Overleaf
```

✅ **All sections are written (27.12.2026).** Every member should read the whole report before submission, above all their own row in Table V.

- Only write results that were measured. If an experiment was not run, say so under limitations.
- `figures/worlds.pdf` comes from `03_code/experiments/worlds_figure.py`, `results.png` and `e4.png` from `03_code/experiments/figure.py` (copy them from `03_code/e_results/`).
- With VS Code open, LaTeX Workshop may build at the same time as `latexmk` and break the PDF. Use only one of them.
