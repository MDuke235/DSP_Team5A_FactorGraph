# Interface specification

> Status: **FINAL v1.0.0** (3D Advanced CSV/JSON finalized while preserving backward compatibility with Phase-1 Baseline 2D `.mat`).

## 1. Problem definition

Estimate the trajectory (position, velocity, attitude/heading, and IMU biases) of a UAV or ground vehicle by fusing high-rate IMU measurements (`100 Hz`) with lower-rate GPS observations (`1–2 Hz`) using a Factor-Graph nonlinear least-squares solver, robust to GPS outages, multipath outliers, lever-arm offset, correlated GPS noise, and time-synchronization lag.

- **Baseline v0.1.0 (2D `.mat`):** planar motion, synchronized clocks, no lever arm, constant IMU biases, Gaussian GPS noise without outliers.
- **Advanced v1.0.0 (3D 6-DoF CSV/JSON):** full 3D motion in local ENU frame (`East, North, Up`), body frame FLU (`x` forward, `y` left, `z` up), 6-component MEMS IMU error model, anisotropic + AR-1 correlated GPS noise, 3D lever arm, optional GPS velocity, outages, outliers, and GPS clock offset (`timeOffset`).

---

## 2. Input data

### 2.1. Advanced 3D format (v1.0.0 — Primary, CSV/JSON directory)

Each 3D dataset (`data/advanced/<scenario>/` or `data/challenge/<scenario>/`) is stored as a directory containing separated CSV files and a JSON configuration file:

| File | Fields / Columns | Unit | Required | Description |
|---|---|---|---|---|
| `imu.csv` | `t, acc_x, acc_y, acc_z, gyro_x, gyro_y, gyro_z` | `s`, `m/s²`, `rad/s` | Yes | 100 Hz body-frame specific force and angular rate (FLU) |
| `gps.csv` | Team-5A: `t, lat, lon, alt, E, N, U, vE, vN, vU`<br>External ENU (e.g. Team-5B): `t, x, y, z` | `s`, `deg`, `m`, `m/s` | Yes | 1–2 Hz GPS observations; `fg_fusion.m` auto-detects both schemas |
| `config.json` *(or `metadata.json`)* | JSON object (`fsIMU`, `imuGrade`, `gps.*`, `lla0`, `leverArm`, `outages`, `timeOffset`, `seed`) | SI | Yes | Sensor/scenario parameters only — **no ground truth** |
| `ground_truth.csv` | `t, pE, pN, pU, vE, vN, vU, roll_deg, pitch_deg, yaw_deg, qw, qx, qy, qz, bias_acc_*, bias_gyro_*` | `s`, `m`, `m/s`, `deg`, `m/s²`, `rad/s` | Evaluation only | 100 Hz reference trajectory and true IMU biases |
| `gps_truth.csv` | True antenna position and `is_outlier` flag per GPS epoch | SI | Evaluation only | Used for outlier/outage verification |

The algorithm (`fg_fusion.m`, `fg_advanced.m`) reads **only** `imu.csv`, `gps.csv`, and `config.json` (or `metadata.json`); it never reads `ground_truth.csv` or `gps_truth.csv`.

### 2.2. Baseline 2D format (v0.1.0 — Backward compatible, `.mat`)

One MATLAB `.mat` file containing `meta`, `imu`, `gps`, and (optionally) `gt`. Load with `data = load(file)`. Frame: local ENU (`x` = East, `y` = North); body frame `x` forward, `y` left.

| Field | Type/shape | Unit | Required | Description |
|---|---|---|---|---|
| `imu.t` | N×1 double, uniform | s | Yes | IMU timestamps, step `1/meta.imu_fs` |
| `imu.acc` | N×2 double | m/s² | Yes | Body-frame specific force `[forward, left]` |
| `imu.gyro` | N×1 double | rad/s | Yes | Yaw rate (counter-clockwise positive) |
| `gps.t` | M×1 double | s | Yes | GPS epochs; each coincides with an IMU sample |
| `gps.pos` | M×2 double | m | Yes | `[East, North]` fix; `NaN` when not valid |
| `gps.valid` | M×1 logical | – | Yes | `false` during outages |
| `meta.*` | struct | SI | Yes | `interface_version`, `imu_fs`, `gps_fs`, `sigma_acc`, `sigma_gyro`, `bias_*_sigma`, `sigma_gps`, `gps_outages`, `init_state`, `init_sigma` |
| `gt.*` | struct | SI | Evaluation only | `t`, `pos`, `vel`, `yaw`, `bias`; stripped by `run_algorithm` before calling solver |

---

## 3. Algorithm output

### 3.1. Advanced 3D output (`est.csv`)

| File / Field | Columns / Shape | Unit | Description |
|---|---|---|---|
| `est.csv` | `t, E, N, U` (100 Hz dense output from `fg_fusion.m`) | `s`, `m` | Estimated 3D trajectory aligned to `imu.csv` timestamps |
| `est` (MATLAB struct) | `t`, `p` (N×3), `v` (N×3), `eul` (N×3), `sigP` (K×3), `node` | SI, deg | Full state, attitude, and 1-σ position uncertainty |

### 3.2. Baseline 2D output (`est` struct)

| Field | Type/shape | Unit | Required | Description |
|---|---|---|---|---|
| `est.t` | K×1 | s | Yes | Output epochs (`= gps.t`) |
| `est.pos` | K×2 | m | Yes | Estimated `[East, North]` |
| `est.yaw` | K×1 | rad | Recommended | Heading wrapped to `[−π, π)` |
| `est.vel` | K×2 | m/s | Optional | Velocity |
| `est.bias` | 1×3 | m/s², rad/s | Optional | Estimated biases |
| `est.pos_std` | K×2 | m | Optional | 1-σ marginal std of position |
| `est.method` | char | – | Recommended | Algorithm name |

---

## 4. Program entry points

```matlab
% === Advanced 3D (v1.0.0, ins_gps_3d/) ===
cd ins_gps_3d
generate_group_data                                         % Generate S1–S4 into data/advanced/
generate_challenge_data                                     % Generate C1_hill_tunnel_sync into data/challenge/
est = fg_fusion('imu.csv', 'gps.csv', 'config.json', opts); % Run Team-5A 3D factor-graph solver
r   = evaluate_est('path/to/scenario_dir');                 % Evaluate est.csv against ground_truth.csv
run_group                                                   % Full S1–S4 ablation & benchmark

% === Baseline 2D (v0.1.0, repo root) ===
setup_paths;
est = run_algorithm('data/baseline/baseline_seed42.mat');
M   = run_challenge('path/to/other_team_case.mat');
```

---

## 5. Evaluator metrics

| Metric | Formula | Unit | Primary |
|---|---|---|---|
| `rmseH` / `rmse_pos` | $\sqrt{\frac{1}{N}\sum_k \|\hat{\mathbf{p}}_{xy,k} - \mathbf{p}_{xy,k}\|_2^2}$ | m | **Yes** |
| `rmse3D` | $\sqrt{\frac{1}{N}\sum_k \|\hat{\mathbf{p}}_k - \mathbf{p}_k\|_2^2}$ | m | 3D |
| `rmseOutH` / `rmse_pos_outage` | Horizontal RMSE restricted to GPS outage windows | m | |
| `maxH` / `max_err_outage` | Maximum horizontal position error | m | |
| `rmseVel` | 3D velocity RMSE | m/s | |
| `rmseAtt` / `rmse_yaw_deg` | Roll, pitch, yaw RMSE (wrapped) | deg | |

Lower is better. All values must be finite (no `NaN`/`Inf`).

---

## 6. Validity conditions

Both `check_dataset.m` (3D, 10 checks `[0a]–[5c]`) and `validate_data.m` (2D) enforce:

| Quantity | Allowed range | Reason |
|---|---|---|
| Finite values | 0 `NaN` / `Inf` | Data integrity |
| True speed | ≤ 30 m/s | Small UAV / UGV dynamics |
| Measured `‖acc‖` (horizontal) / `\|gyro\|` | ≤ 2 g / ≤ 3 rad/s | Normal manoeuvres |
| `sigma_acc` / `sigma_gyro` | 0.001–0.5 m/s² / 1e-4–0.05 rad/s | Consumer-to-tactical MEMS |
| `sigma_gps` | 0.3–10 m | RTK-float to degraded standalone GPS |
| Longest GPS outage | ≤ 60 s | Keeps MEMS drift observable |
| Outage cleanliness | 0 GPS samples inside declared outage windows | Consistent challenge spec |

---

## 7. Versioning and compatibility

- **Current interface version:** `1.0.0`
- **Latest change:** Finalized 3D 6-DoF CSV/JSON schema (`imu.csv`, `gps.csv`, `config.json`, `ground_truth.csv`, `gps_truth.csv`, `est.csv`) with automatic cross-team ENU schema detection and `timeOffset` support in `fg_fusion.m`.
- **Backward-compatibility policy:** Phase-1 2D `.mat` datasets remain fully supported by `run_algorithm.m`, `run_challenge.m`, `validate_data.m`, and `evaluate_estimate.m`.
