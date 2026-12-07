# AI usage declaration

Teams may use AI during development, but they must verify the results and take responsibility for the submitted work.

| Date | Tool/model | Purpose | Affected part | How the team verified it |
|---|---|---|---|---|
| 2026-11-25 | Claude (Anthropic), Claude Opus 5.5 | Repository scaffold from the course template; draft Phase-1 agreement; starter MATLAB baseline (generator, factor-graph solver, validator, evaluator) | `README.md`, `docs/`, `configs/`, `src/`, `run_*.m` | TODO: each member re-derives the equations in docs/data-model.md, runs `run_all`, and reviews the code line by line before the first commit is considered team work |
| 2026-12-07 | Claude (Anthropic), Claude Opus 5.5 | 3D factor graph extending the shared baseline (bias, GPS velocity, lever arm, Cauchy kernel, correlated GPS noise), team dataset, evaluator, ablation, Monte Carlo, documentation | `ins_gps_3d/` | `run_group` run in MATLAB by the team on 2026-12-07; all S1–S4 numbers match `README_NHOM.md`. TODO: run `run_monte_carlo` in MATLAB, review `fg_fusion.m` line by line |

## Team declaration

The team confirms that all submitted source code, data, results, and reasoning have been checked, understood, and can be explained during the presentation and individual questioning.

Team representative:  
Last updated:
