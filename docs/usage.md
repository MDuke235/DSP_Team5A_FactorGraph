# Usage instructions

## 1. Installation & environment

- **MATLAB R2019b or newer** (base MATLAB only — no Navigation Toolbox or GTSAM required).
- *(Optional for Web Visualizer)* **Node.js** (v16+) to launch the local HTTP server.
- Open the repository root in MATLAB.

---

## 2. Advanced 3D workflow (`ins_gps_3d/` — Primary)

### 2.1. Generate datasets & run automatic validation (`[0a]–[5c]`)

```matlab
cd ins_gps_3d
generate_group_data        % Generates S1–S4 (seed 2026) into data/advanced/ and runs check_dataset
generate_challenge_data    % Generates C1_hill_tunnel_sync into data/challenge/ and runs benchmark
```

> Note: The committed `data/advanced/S1..S4/` files are already verified. Re-running `generate_group_data` in MATLAB overwrites them with MATLAB's RNG stream.

### 2.2. Run benchmark & Monte Carlo evaluation

```matlab
cd ins_gps_3d
run_group                  % Baseline (fg_simple) vs. ablation steps & final fg_fusion on S1–S4
run_monte_carlo            % 10-seed stability test (seeds 201–210) -> results/monte_carlo.csv
t3_run_all                 % Task 3 baseline failure analysis -> results_task3/
```

From PowerShell / command line (headless batch mode):

```powershell
matlab -batch "cd ins_gps_3d; run_group"
matlab -batch "cd ins_gps_3d; run_monte_carlo"
```

### 2.3. Run `fg_fusion` on any dataset (including other teams' data)

`fg_fusion.m` only reads `imu.csv`, `gps.csv`, and `config.json` (or `metadata.json`). It automatically detects Team-5A (`lla + vENU`) and external ENU (`t, x, y, z`) schemas, compensates `timeOffset`, and adapts to `1 Hz` or `2 Hz` GPS:

```matlab
cd ins_gps_3d
o.outFile = 'est.csv';
est = fg_fusion('path/to/imu.csv', 'path/to/gps.csv', 'path/to/config.json', o);
r   = evaluate_est('path/to/scenario_folder');
```

---

## 3. Standalone 3D Advanced solver (`ins_gps_3d_advanced/`)

For running the self-contained 15-state $SO(3)$ solver (`fg_advanced.m`) directly on any dataset folder (e.g., on MATLAB Online):

```matlab
cd ins_gps_3d_advanced
res = fg_advanced('../data/advanced/S2_figure8_consumer');
run_ablation('../data/advanced');
```

---

## 4. Interactive Web Visualizer (`visualizer/`)

From the repository root in PowerShell / Terminal:

```powershell
node visualizer/server.js
```

Open in a browser:
- `http://127.0.0.1:8085/` — Project overview & summary dashboard (`index.html`)
- `http://127.0.0.1:8085/visualizer/index.html` — Interactive 2D/3D trajectory & signal visualizer
- `http://127.0.0.1:8085/slides/presentation.html` — Presentation slides

---

## 5. Baseline 2D workflow (Phase 1 compatibility)

From the repository root in MATLAB:

```matlab
setup_paths;
cfg  = baseline_config();
data = generate_baseline(cfg, 'data/baseline/baseline_seed42.mat');
[ok, report] = validate_data(data);                                       % must print "dataset VALID"
est  = run_algorithm('data/baseline/baseline_seed42.mat');                % baseline 2D solver
est  = run_algorithm(data, struct('robust', 'huber', 'huber_k', 1.345));  % with Huber kernel
run_all                                                                   % full pipeline + plots in artifacts/baseline/
M    = run_challenge('path/to/Team-YY_case1.mat');                        % cross-test another team's 2D .mat dataset
```
