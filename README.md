# DSP Project 5 — Factor-Graph INS/GPS Fusion

Team repository for the DSP term project **"5. Factor-Graph INS/GPS Fusion"**:
estimate the trajectory of a UAV by fusing high-rate IMU measurements with
low-rate GPS fixes, formulated as a factor graph and solved as a nonlinear
least-squares problem, robust to GPS outages and outliers.

> Team: **Team-XX** (fill in [GROUP_INFO.md](GROUP_INFO.md)) · Language: **MATLAB** (base MATLAB, no toolbox required for the baseline) · Interface version: **0.1.0**

## Getting started

1. Rename the repository using your team/topic identifier, e.g. `DSP-P5-FactorGraph-INS-GPS-TeamXX`.
2. Fill in [GROUP_INFO.md](GROUP_INFO.md) and add the instructor (`V.nghiabac@gmail.com`) as a collaborator.
3. Discuss [docs/phase1-agreement-draft.md](docs/phase1-agreement-draft.md) with the two other Project-5 teams, then freeze it in [docs/interface.md](docs/interface.md) once the instructor approves it.
4. Run the baseline pipeline (below) and check that you understand every line of it.
5. Keep the work log up to date in [logs/](logs/).

## Quick start

From MATLAB, with the repository root as the current folder:

```matlab
run_all                      % generate -> validate -> run -> evaluate -> plot
```

or from a terminal:

```text
matlab -batch "run_all"
```

`run_all` produces `data/baseline/baseline_seed42.mat`, prints the metrics for
IMU-only dead reckoning and for the factor-graph smoother, and saves plots to
`artifacts/baseline/`.

Cross-testing another team's dataset:

```matlab
M = run_challenge('path/to/Team-YY_case1.mat');                       % baseline solver
M = run_challenge('path/to/Team-YY_case1.mat', struct('robust','huber'));  % with outlier rejection
```

## 3D factor graph (`ins_gps_3d/`)

Self-contained 3D version. It has its own CSV data format and does not use the 2D interface above.

```matlab
cd ins_gps_3d
run_group          % baseline vs. our method on S1-S4, tables and plots in results/
run_monte_carlo    % same comparison on 10 other noise seeds
```

> **Status:** `run_group` was run in MATLAB on the committed data on 2026-12-07; every number in the S1–S4 table
> below was reproduced. The committed data, the figures and the Monte Carlo table were produced with a
> Python-based runner for the `.m` files; `run_monte_carlo` has not been run in MATLAB yet.

### 1. Baseline

The shared baseline of the topic is kept unchanged: `ins_gps_3d/fg_simple.m`, described in
[ins_gps_3d/README.md](ins_gps_3d/README.md). It is a batch factor graph with one node per second,
IMU preintegration and GPS position factors. It ignores IMU bias, GPS velocity, lever arm,
outliers and time-correlated GPS noise, and starts from the true initial state.

Our method, `ins_gps_3d/fg_fusion.m`, models all five effects (each can be switched off in `fg_options.m`)
and initializes itself from the measurements. It reads only `imu.csv`, `gps.csv` and `config.json`.

### 2. Data generation

`ins_gps_3d/generate_group_data.m` creates the team dataset in [data/advanced/](data/advanced/README.md)
with the shared sensor models and our own seed, 2026: figure-eight, 120 s, IMU 100 Hz, GPS 1 Hz.
Running it overwrites the committed data; MATLAB will draw different noise even with the same seed.

| Scenario | IMU | GPS fixes | Outliers | GPS outage |
|---|---|---|---|---|
| `S1_figure8_ideal` | Ideal | 121 | 0 | None |
| `S2_figure8_consumer` (main) | Consumer MEMS | 105 | 4 | 40–55 s |
| `S3_figure8_tunnel` | Consumer MEMS | 90 | 4 | 40–70 s |
| `S4_figure8_outliers` | Consumer MEMS | 121 | 12 | None |

### 3. Ground truth and benchmark

Each scenario folder contains the ground truth, used only for scoring (and for the baseline's initial state):

- `ground_truth.csv` (100 Hz): true position, velocity, attitude and IMU biases
- `gps_truth.csv` (GPS epochs): true antenna position and outlier flag

`ins_gps_3d/evaluate_est.m` compares an estimate (`est.csv`: `t,E,N,U`) with `ground_truth.csv`.
Horizontal position RMSE in metres, evaluated at 1 Hz:

| Method | S1 | S2 | S3 | S4 | S2 in outage | S3 in outage |
|---|---|---|---|---|---|---|
| Baseline `fg_simple` | 0.00 (*) | 28.91 | 42.89 | 26.76 | 33.64 | 73.73 |
| + IMU bias | 0.71 | 1.59 | 2.37 | 2.15 | 1.73 | 3.76 |
| + GPS velocity | 0.39 | 0.53 | 0.62 | 0.88 | 0.42 | 0.79 |
| + lever arm | 0.42 | 0.52 | 0.60 | 0.91 | 0.44 | 0.75 |
| + Cauchy kernel | 0.43 | 0.54 | 0.62 | 0.56 | 0.49 | 0.76 |
| + correlated GPS noise | 0.43 | 0.57 | 0.63 | 0.53 | 0.55 | 0.72 |
| **Final, self-initialized** | **0.43** | **0.57** | **0.63** | **0.54** | **0.55** | **0.71** |

(*) Not a converged graph solution: the baseline starts at the ground truth with an error-free IMU and its
solver stops early. Solved to convergence, the same model gives 0.41 m.

Most of the gain comes from IMU bias and GPS velocity; the Cauchy kernel matters mainly in S4.

Mean over 10 other seeds (201–210):

| Scenario | Baseline | Ours | Ours, worst seed |
|---|---|---|---|
| S2 | 28.68 | 0.66 | 0.93 |
| S3 | 42.52 | 0.93 | 1.31 |
| S4 | 26.37 | 0.64 | 1.16 |

Full results: [ablation.csv](ins_gps_3d/results/ablation.csv), [monte_carlo.csv](ins_gps_3d/results/monte_carlo.csv).
Method details and limitations (Vietnamese): [README_NHOM.md](ins_gps_3d/README_NHOM.md).

![Horizontal RMSE as each improvement is added](ins_gps_3d/results/ablation.png)

## Repository structure

```text
.
├── GROUP_INFO.md                 # Team and topic information
├── AI_USAGE.md                   # AI usage declaration
├── README.md
├── run_all.m                     # End-to-end baseline pipeline
├── run_algorithm.m               # Official algorithm entry point (interface)
├── run_challenge.m               # Run our algorithm on another team's data
├── setup_paths.m                 # Adds configs/ and src/ to the MATLAB path
├── ins_gps_3d/                   # 3D version: baseline, our method, generator, evaluator, results
├── configs/
│   ├── baseline_config.m         # Baseline data-model parameters
│   └── project.yaml              # Project metadata (interface version, commands)
├── docs/
│   ├── phase1-agreement-draft.md # Draft agreement to discuss with the other 2 teams
│   ├── interface.md              # Data package, algorithm output, entry point
│   ├── data-model.md             # Baseline/advanced model and justification
│   └── usage.md                  # How to run everything
├── src/
│   ├── common/                   # wrap_to_pi, load_dataset
│   ├── data_generator/
│   │   ├── baseline/             # generate_baseline.m
│   │   └── advanced/             # Phase-2 extensions (3D, outliers, lever arm, ...)
│   ├── algorithm/
│   │   ├── baseline/             # fg_ins_gps_2d.m, imu_propagate_2d.m, dead_reckoning_2d.m
│   │   └── advanced/             # Phase-2 algorithms (preintegration, iSAM-style, ...)
│   └── evaluator/                # validate_data.m, evaluate_estimate.m, plot_results.m
├── data/
│   ├── baseline/                 # Generated baseline data (+ manifest)
│   ├── advanced/                 # Team dataset S1-S4 with ground truth (3D)
│   └── tests/                    # Test cases
├── reports/                      # Technical report and appendices
├── slides/                       # Presentation slides
├── logs/
│   ├── meetings/                 # Meeting minutes
│   └── work/                     # Work logs
└── artifacts/                    # Run results, plots, demos, and evidence
```

## Baseline at a glance

| Component | Baseline (Phase 1 agreement, 5/10) | Advanced ideas (Phase 2, towards 10/10) |
|---|---|---|
| Motion | Planar figure-eight, 5–15 m/s | 3D flight, climbs/turns, hover |
| IMU | 100 Hz, white noise + constant bias | Bias random walk, scale factor, vibration |
| GPS | 1 Hz, σ = 2 m, one 20 s outage | Outliers / multipath, longer outages, lever arm, time offset |
| Algorithm | Batch factor graph, LM, numerical Jacobians | IMU preintegration, Huber/Cauchy kernels, sliding window / incremental smoothing |
| Reference | IMU-only dead reckoning | EKF loosely-coupled comparison |

## Challenge data for other teams

Challenge datasets must be uploaded to the shared [Google Drive folder](https://drive.google.com/drive/folders/1ITuDtuFODzus5bAaQVihR5sXhCHIapS5?usp=sharing),
at the latest **48 h before the defence**, under:

```text
Projects/
└── Project-5/
    ├── Team-xx/
    └── ...
```

Each team must:

1. Create one folder named `Team-xx` inside `Projects/Project-5/`.
2. Upload its challenge datasets into that team folder.
3. Keep the folder name consistent with the team ID in `GROUP_INFO.md`.
4. Include a short `README.md` or `manifest` describing each dataset, its configuration, its expected format, and the reason why the simulated cases are realistic.
5. Do not upload passwords, tokens, personal data, or unrelated files.

The repository contains the generator and documentation for the challenge data; the shared Drive folder stores the data files.

## Important rules

- Do not commit passwords, tokens, personal data, or local environment files.
- Every important simulated dataset must have a description and justification in the documentation.
- Commits do not replace work logs. Logs should record what was tried, what happened, and what decisions were made.
- Every component must include instructions for reproducing its results.
- Ask the instructor before using Git LFS or external storage for large files.
- Only submit what the team understands and can explain (see [AI_USAGE.md](AI_USAGE.md)).

## Minimum run commands

```text
# Install the environment
MATLAB R2019b or newer (base MATLAB only). Open the repository root in MATLAB.

# Generate baseline data
matlab -batch "setup_paths; generate_baseline(baseline_config(), 'data/baseline/baseline_seed42.mat');"

# Generate advanced data
matlab -batch "cd ins_gps_3d; generate_group_data"     # overwrites data/advanced/S1..S4

# Run the 3D benchmark (baseline vs. our method)
matlab -batch "cd ins_gps_3d; run_group"

# Run the algorithm
matlab -batch "est = run_algorithm('data/baseline/baseline_seed42.mat');"

# Run the evaluator (full pipeline incl. metrics and plots)
matlab -batch "run_all"
```
