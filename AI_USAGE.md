# AI usage declaration

Teams may use AI during development, but they must verify the results and take responsibility for the submitted work.

| Date | Tool/model | Purpose | Affected part | How the team verified it |
|---|---|---|---|---|
| 2026-11-25 | Claude (Anthropic), Claude Opus 5.5 | Repository scaffold from the course template; draft Phase-1 agreement; starter MATLAB baseline (generator, factor-graph solver, validator, evaluator) | `README.md`, `docs/`, `configs/`, `src/`, `run_*.m` | TODO: each member re-derives the equations in docs/data-model.md, runs `run_all`, and reviews the code line by line before the first commit is considered team work |
| 2026-12-07 | Claude (Anthropic), Claude Opus 5.5 | AI wrote the 3D factor graph extending the shared baseline (bias, GPS velocity, lever arm, Cauchy kernel, correlated GPS noise), the dataset script, evaluator, ablation, Monte Carlo and documentation, and generated the team dataset. The shared baseline files were provided to the AI and left unchanged | `ins_gps_3d/` (files listed in `README_NHOM.md`), `data/advanced/`, `README.md`, `AI_USAGE.md` | Run in MATLAB by the team on 2026-12-07: `run_group` (all S1–S4 numbers match `README_NHOM.md`) and `run_monte_carlo` (10 seeds, S2–S4; see `results/monte_carlo.csv`). Line-by-line review of `fg_fusion.m` by the members: **pending** |

### Checks done by the AI on the 3D code (2026-12-07)

These support, but do not replace, the team's own verification.

- Analytic Jacobians compared with finite differences.
- With all five improvements switched off, `fg_fusion` reproduces the baseline result on S2.
- Tuning parameters chosen on seeds 101–104, separate from the team dataset (2026) and the Monte Carlo seeds (201–210).
- The `.m` files were first executed with a Python-based runner, then confirmed by the team's MATLAB run.

## Team declaration

The team confirms that all submitted source code, data, results, and reasoning have been checked, understood, and can be explained during the presentation and individual questioning.

Team representative:  
Last updated: 2026-12-07
