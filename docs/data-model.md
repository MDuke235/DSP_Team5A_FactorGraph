# Data model

## 1. Baseline 2D model (Phase 1)

Implemented in `src/data_generator/baseline/generate_baseline.m`, parameters in `configs/baseline_config.m`.

- **Ground truth:** Planar figure-eight (Lissajous) trajectory:
  - $\mathbf{p}(t) = [A\sin(\omega t),\, B\sin(2\omega t)]$, $A = 200\text{ m}$, $B = 100\text{ m}$, $\omega = 2\pi / 120\text{ s}$.
  - Analytic velocity $\mathbf{v}(t) = \dot{\mathbf{p}}(t)$ and acceleration $\mathbf{a}(t) = \ddot{\mathbf{p}}(t)$ (speed $\approx 5\text{–}15\text{ m/s}$).
  - Heading $\psi(t) = \operatorname{atan2}(v_y, v_x)$, yaw rate $\dot{\psi} = (v_x a_y - v_y a_x)/\|\mathbf{v}\|^2$.
- **IMU (100 Hz, body frame x forward, y left):**
  - $\tilde{\mathbf{f}}_b = R(\psi)^T \mathbf{a} + \mathbf{b}_a + \mathbf{n}_a$, $\sigma_a = 0.02\text{ m/s}^2$; $\tilde{\omega} = \dot{\psi} + b_g + n_g$, $\sigma_g = 0.002\text{ rad/s}$.
  - Constant biases per dataset: $\mathbf{b}_a \sim \mathcal{N}(0, 0.05^2)\text{ m/s}^2$, $b_g \sim \mathcal{N}(0, 0.005^2)\text{ rad/s}$.
- **GPS (1 Hz):** $\mathbf{z}_k = \mathbf{p}(t_k) + \mathbf{n}_k$, $\sigma = 2\text{ m}$; one 20 s outage at $t \in [50, 70)\text{ s}$.
- **Initial state:** `meta.init_state` = true initial state + $\mathcal{N}(0, \operatorname{diag}(\text{init\_sigma}^2))$, `init_sigma = [2 m, 2 m, 0.1 rad, 0.5 m/s, 0.5 m/s]`.
- **Reproducibility:** `rng(seed, 'twister')`, default `seed = 42`.

---

## 2. Advanced 3D model (Phase 2 — Final)

Implemented in `ins_gps_3d/` (`traj_generate.m`, `imu_params.m`, `imu_generate.m`, `gps_generate.m`, `default_config.m`) and documented in full in [docs/advanced-data-generator.md](advanced-data-generator.md).

### 2.1. 6-DoF trajectory & attitude (ENU world, FLU body)
- Smooth 3D figure-eight (`size = 100 m`, width `200 m`, `duration = 120 s`, `lapTime = 60 s`) with `5 s` stationary windows at the start and end for self-initialization.
- Optional 3D elevation profile (`hillHeight = 20 m` in Challenge `C1_hill_tunnel_sync`) inducing continuous `pitch` and `roll` (lean during turns) variations, with exact $SO(3)$ rotation matrices and body angular rates.

### 2.2. 6-component IMU error model (100 Hz)
$$\tilde{\mathbf{f}}_b(t_k) = (I + S_a + M_a)\, R_{wb}(t_k)^T(\mathbf{a}_w(t_k) - \mathbf{g}) + \mathbf{b}_a(t_k) + \mathbf{n}_a$$
$$\tilde{\boldsymbol{\omega}}_b(t_k) = (I + S_g + M_g)\, \boldsymbol{\omega}_b(t_k) + \mathbf{b}_g(t_k) + \mathbf{n}_g$$

| Error component | `consumer` (TDK InvenSense MPU-6050) | `tactical` (ADI ADIS16490 / STIM300) |
|---|---|---|
| White noise density | Acc `400 µg/√Hz`, Gyro `0.005 °/s/√Hz` | Acc `30 µg/√Hz`, Gyro `0.0015 °/s/√Hz` |
| Turn-on bias | Acc `[15, -10, 20] mg`, Gyro `[0.3, -0.2, 0.25] °/s` | Acc `[1, -0.8, 1.2] mg`, Gyro `[5, -4, 6] °/h` |
| Bias random walk | Acc `20 µg·√Hz`, Gyro `0.0005 °/s·√Hz` | Acc `1 µg·√Hz`, Gyro `1e-5 °/s·√Hz` |
| Bias instability (AR-1) | Acc `0.1 mg`, Gyro `0.003 °/s` ($\tau = 100\text{ s}$) | Acc `0.01 mg`, Gyro `0.5 °/h` ($\tau = 300\text{ s}$) |
| Scale factor error | `0.5%` | `100 ppm` |
| Axis misalignment | `0.5°` | `0.02°` |

### 2.3. Realistic GPS measurement model (1–2 Hz)
- **Anisotropic white noise:** $\sigma_H = 1.5\text{ m}$ (horizontal), $\sigma_V = 3.0\text{ m}$ (vertical, reflecting VDOP > HDOP).
- **Time-correlated noise (Gauss–Markov AR-1):** $\sigma_{c,H} = 1.0\text{ m}$, $\sigma_{c,V} = 2.0\text{ m}$, $\tau = 30\text{ s}$ (ionospheric / slow multipath drift).
- **3D lever arm:** $\mathbf{p}_{\text{ant}}(t) = \mathbf{p}(t) + R_{wb}(t)\mathbf{l}_b$, with $\mathbf{l}_b = [0.3, 0.0, 0.5]^T\text{ m}$ (`S1–S4`) or $[0.35, -0.12, 0.50]^T\text{ m}$ (`C1_hill_tunnel_sync`).
- **Doppler velocity:** $\sigma_v = 0.1\text{ m/s}$ in ENU.
- **Time-sync offset (`timeOffset`):** optional GPS timestamp delay (e.g., `0.03 s` in `C1_hill_tunnel_sync`).
- **Outages & multipath outliers:** configurable outage intervals (`15–40 s`) and heavy-tailed horizontal jumps of `15–40 m` (`3–10%` probability).

---

## 3. Real-world justification & references

- **MEMS sensor parameters** match published hardware datasheets: TDK InvenSense **PS-MPU-6000A / MPU-6050** (consumer grade) and Analog Devices **ADIS16490** (tactical grade).
- **GPS error composition** (VDOP > HDOP, 30 s correlated error, lever arm, 30 ms UART-vs-SPI sync lag, tunnel outages, urban multipath jumps) reflects standard MEMS-INS/GNSS operating conditions.
- **Standard literature:**
  1. P. D. Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*, 2nd ed., Artech House, 2013.
  2. F. Dellaert & M. Kaess, *Factor Graphs for Robot Perception*, Foundations and Trends in Robotics, 2017.
  3. C. Forster, L. Carlone, F. Dellaert, & D. Scaramuzza, *On-Manifold Preintegration for Real-Time Visual-Inertial Odometry*, IEEE Trans. Robotics (T-RO), 2017.

---

## 4. Model limitations

- **Local ENU tangent plane:** neglects Earth rotation rate (Coriolis) and Earth curvature (valid for local UAV flights over hundreds of metres and 2-minute durations).
- **GPS Doppler velocity:** the generator currently outputs velocity at the IMU center rather than adding the lever-arm rotational term $\boldsymbol{\omega} \times \mathbf{l}_b$.
- **Unmodeled environmental effects:** no temperature-dependent bias drift, vibration rectification, magnetometer, or barometric altimeter measurements.
- **Offline batch smoothing:** `fg_fusion.m` solves the full trajectory in batch mode rather than real-time sliding-window / incremental iSAM2.
