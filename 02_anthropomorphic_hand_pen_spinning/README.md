# 02 — Anthropomorphic Hand Spinning a Pen: Model Verification & Numerical Simulations (Section 5.2.2)

This folder contains all supporting materials for Section 5.2.2 of the manuscript:
1. **First-order joint-tracking model verification** (`model_verification/`), supporting the idealized continuous-time model $\dot{x} = K(u - x)$ of the 20-DOF Shadow Dexterous Hand in Isaac Gym.
2. **Main pen-spinning evaluation datasets** (Table 1, Figures 7–8, robustness sweeps, representative trial waveforms, OSQP timing benchmark, and high-resolution PBR keyframes).
3. **Additional verification with PhysX inter-finger self-collision enabled** (`self_collision_enabled/`), confirming qualitatively similar closed-loop behavior across all 9 evaluated conditions (1,152 trials).
4. **Source code placeholder** (`source_code/`), to be populated in a future update.

---

## Part 1: First-Order Joint-Tracking Model Verification (`model_verification/`)

In Section 5.2.2, the joint-tracking dynamics of the 20-DOF Shadow Dexterous Hand in Isaac Gym ($60\text{ Hz}$, $T = 1/60\text{ s}$, `actionsMovingAverage = 1.0`, `substeps = 2`, PhysX position PD targets clipped to joint limits) are modeled by

$$\dot{x} = K(u - x), \qquad K = \mathrm{diag}(\kappa_1, \ldots, \kappa_{20}).$$

Under zero-order hold over one control period $T$, the exact discretization is $x_i(t_{k+1}) = x_i(t_k) + \beta_i (u_i(t_k) - x_i(t_k))$ with $\beta_i = 1 - e^{-\kappa_i T} \iff \kappa_i = -\ln(1 - \beta_i) / T$.

Two independent verification datasets confirm this approximation:
- **2048-Environment PhysX Calibration (`model_verification/physx_pd_calibration_2048envs.json`):** 223,415 valid joint-step samples at $60\text{ Hz}$; dynamic rollout per-joint median response ratios span $\beta_i \in [0.0736, 0.1593]$ ($\kappa_i \in [4.59, 10.41]\text{ s}^{-1}$), with 20-DOF mean $\beta = 0.1249$ ($\kappa = 8.01\text{ s}^{-1}$) and median $\beta = 0.1275$ ($\kappa = 8.18\text{ s}^{-1}$).
- **10 s Closed-Loop & Pure Open-Loop Trajectory Verification (`model_verification/trajectory_identification_summary.{csv,json}`):** Evaluated on the 600-step ($10\text{ s}$) nominal evaluation rollouts of both controllers using the clipped PhysX PD target $u_{\mathrm{cmd}} = \operatorname{clip}(u, q_{\min}, q_{\max})$.

| Nominal Rollout (600 steps, 20 DOFs) | 1-Step OLS $\beta$ | Implied $\kappa\ (\text{s}^{-1})$ | 1-Step $R^2$ | 10 s Open-Loop $R^2$ ($\kappa=8.0\text{ s}^{-1}$) | 10 s Open-Loop RMSE ($\kappa=8.0\text{ s}^{-1}$) |
|---|---:|---:|---:|---:|---:|
| Shaped controller | `0.1249` | `8.00` | `0.8494` | **`0.9736`** | **`0.0462 rad`** |
| Original controller | `0.1242` | `7.95` | `0.8452` | **`0.9427`** | **`0.0676 rad`** |

- Across the 20 individual joints in the shaped nominal rollout, per-joint identified gains span $\kappa_i \in [5.71, 9.29]\text{ s}^{-1}$ (wrist $\approx 5.7\text{ s}^{-1}$; five fingers $6.25\text{–}9.29\text{ s}^{-1}$; median $8.04\text{ s}^{-1}$), and per-joint $10\text{ s}$ pure open-loop $R^2$ ranges from `0.834` to `0.997` (median `0.977`).
- **Scale invariance of the CBF constraints:** With $K = \kappa I_{20}$ and $\gamma = 3.5\kappa$ ($\kappa > 0$), the scalar $\kappa$ cancels identically in $\nabla h_{ij}(x)^T K(x - u) - \gamma [h_{ij}(x)]^+ \le 0$ and in $l_{ij}(x), d_{ij}(x)$, so $\mathcal{F}(x)$, $\mathcal{S}(x)$, and all simulation outcomes depend only on the ratio $\gamma/\kappa = 3.5$.

![First-order lag model verification](model_verification/fig_first_order_lag_verification.png)

---

## Part 2: Main Pen-Spinning Evaluation Results (Table 1, Figs. 7–8)

### Evaluation Protocol

- **Environment:** 20-DOF Shadow Dexterous Hand pen-spinning task in Isaac Gym at $60\text{ Hz}$ ($n_x = n_u = 20$, $n_p = 15$ phalanx ellipsoids, 90 cross-finger pairs, $D = 13.0\text{ mm}$, $D_s = 14.6\text{ mm}$, $\kappa \approx 8.0\text{ s}^{-1}$, $\gamma = 3.5\kappa$, $k_A = 30$, $R = I_{20}$).
- **Solver:** Both controllers solve their QPs online using OSQP with identical settings on an NVIDIA GeForce RTX 2070 SUPER GPU.
- **Conditions:** 64 trials of $10\text{ s}$ (600 control steps) per condition across 9 conditions:
  1. Nominal ($\sigma_q = 0$, $\sigma_u = 0$),
  2. Zero-mean Gaussian joint-angle measurement noise ($\sigma_q \in \{0.01, 0.02, 0.03, 0.04\}\text{ rad}$),
  3. Zero-mean Gaussian input disturbances ($\sigma_u \in \{0.025, 0.05, 0.075, 0.10\}\text{ rad}$).
- **Clearance metric:** Minimum inter-finger clearance $\min_{(i,j)\in\mathcal{P}} h_{ij}(x) + D_s - D$ (in mm), which is nonnegative if and only if $x \in \mathcal{X}$.
- **Implementation specifications:**
  - *Phalanx ellipsoids:* Each of the 15 phalanges (length $L_i$, physical capsule radius $R_{\mathrm{phys},i}$ from the Shadow Hand MJCF) is represented by a centered ellipsoid with radial semi-axes $b_{r,i} = \max(R_{\mathrm{phys},i} - D/2,\ 1.5\text{ mm})$ and axial semi-axis $b_{a,i} = L_i/2 + b_{r,i}$, with $D = 13.0\text{ mm}$ and $D_s = 14.6\text{ mm}$.
  - *Normalized QP coordinates:* Consistent with Isaac Gym's normalized actuator interface, the QP objective ($R = I_{20}$), normal vectors $l_{ij}(x)$, and vertex-based shaping ($k_A = 30$) are evaluated in joint-range-normalized coordinates $\tilde{u} = \Delta q^{-1}(u - \bar{q})$ (where $\bar{q}$ and $\Delta q$ are the joint-limit midpoints and half-ranges); the resulting control inputs are mapped back to radians for actuation and for computing $\lvert x - u \rvert$ and $\lvert u(t_k) - u(t_{k-1}) \rvert$.
  - *OSQP settings:* Both controllers use `jaxopt.BoxOSQP` (FP32, `tol = 1e-4`, `maxiter = 400`, `rho_start = 1.0`, zero post-processing or fallback).

### Table 1 Summary (`summary_table1.csv`)

Entries with $\pm$ denote mean $\pm$ standard deviation over 64 trials.

| Condition | Method | Min. Clearance (mm) | Collision- & Drop-Free Trials | Time Without Collision/Drop (s) | Pen-Spinning Cycles | $\lvert x - u \rvert$ (rad) | $\lvert u(t_k) - u(t_{k-1}) \rvert$ (rad) | QP Solve Time (ms) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Nominal | Original | `-7.47 ± 2.07` | `0/64` | `0.29 ± 0.82` | `9.20 ± 2.97` | `3.00 ± 1.77` | `1.41 ± 0.40` | `3.36 ± 0.98` |
| Nominal | **Shaped** | **`+1.53 ± 0.58`** | **`61/64`** | **`9.68 ± 1.50`** | `5.57 ± 2.04` | **`1.58 ± 0.26`** | **`0.83 ± 0.23`** | **`0.17 ± 0.04`** |
| Measurement noise ($\sigma_q = 0.02\text{ rad}$) | Original | `-7.73 ± 2.15` | `1/64` | `0.32 ± 1.23` | `9.42 ± 2.08` | `2.83 ± 1.60` | `1.45 ± 0.35` | `2.71 ± 0.92` |
| Measurement noise ($\sigma_q = 0.02\text{ rad}$) | **Shaped** | **`+1.08 ± 0.77`** | **`54/64`** | **`8.88 ± 2.75`** | `5.01 ± 1.99` | **`1.67 ± 0.30`** | **`0.94 ± 0.20`** | **`0.18 ± 0.04`** |
| Input disturbance ($\sigma_u = 0.05\text{ rad}$) | Original | `-8.38 ± 2.51` | `0/64` | `0.18 ± 0.15` | `7.72 ± 2.88` | `3.16 ± 2.31` | `1.53 ± 0.53` | `3.13 ± 1.15` |
| Input disturbance ($\sigma_u = 0.05\text{ rad}$) | **Shaped** | **`+0.84 ± 0.90`** | **`50/64`** | **`8.67 ± 2.87`** | `4.80 ± 1.73` | **`1.67 ± 0.31`** | **`0.94 ± 0.14`** | **`0.18 ± 0.04`** |

---

## Part 3: Verification with PhysX Self-Collision Detection Enabled (`self_collision_enabled/`)

The original Isaac Gym pen-spinning benchmark disables inter-finger self-collision by default (`conaffinity="0"` on hand collision shapes). To verify that the main conclusions do not rely on this setting, we re-evaluated the exact same trained Original and Shaped controllers (zero retraining, identical OSQP settings, 64 trials of $10\text{ s}$ across all 9 conditions) with **PhysX inter-finger rigid-body self-collision enabled** between all 10 pairs of different fingers (disjoint per-finger collision bitmasks `ff=1, mf=2, rf=4, lf=8, th=16`; `pen=0`; `contact_collection=2`).

### Summary Under Self-Collision Detection (`self_collision_enabled/summary_table1_self_collision.csv`)

| Condition (Self-Collision Enabled) | Method | Min. Clearance (mm) | PhysX Inter-Finger Contact Steps (%) | Collision- & Drop-Free Trials | Time Without Collision/Drop (s) | Pen-Spinning Cycles | $\lvert x - u \rvert$ (rad) | $\lvert u(t_k) - u(t_{k-1}) \rvert$ (rad) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Nominal | Original | `-1.11 ± 0.73` | `33.2%` | `0/64` | `0.20 ± 0.34` | `8.43 ± 2.19` | `2.73 ± 1.92` | `1.41 ± 0.30` |
| Nominal | **Shaped** | **`+0.99 ± 0.76`** | **`0.7%`** | **`49/64`** | **`7.98 ± 3.77`** | `5.23 ± 2.40` | **`1.60 ± 0.30`** | **`0.85 ± 0.23`** |
| Measurement noise ($\sigma_q = 0.02\text{ rad}$) | Original | `-1.02 ± 0.54` | `33.8%` | `0/64` | `0.39 ± 0.48` | `8.27 ± 1.96` | `2.58 ± 0.64` | `1.44 ± 0.15` |
| Measurement noise ($\sigma_q = 0.02\text{ rad}$) | **Shaped** | **`+1.32 ± 0.41`** | **`1.1%`** | **`57/64`** | **`9.22 ± 2.38`** | `5.10 ± 2.03` | **`1.66 ± 0.24`** | **`0.94 ± 0.19`** |
| Input disturbance ($\sigma_u = 0.05\text{ rad}$) | Original | `-1.31 ± 0.88` | `32.7%` | `0/64` | `0.35 ± 0.42` | `7.29 ± 2.18` | `2.96 ± 2.51` | `1.49 ± 0.38` |
| Input disturbance ($\sigma_u = 0.05\text{ rad}$) | **Shaped** | **`+1.11 ± 0.50`** | **`1.4%`** | **`46/64`** | **`8.06 ± 3.37`** | `4.07 ± 2.25` | **`1.72 ± 0.26`** | **`1.00 ± 0.20`** |

- **Qualitatively identical behavior across all 9 conditions:** With self-collision enabled, rigid-body contact forces passively resist deep interpenetration after impact, so the negative clearance of the original controller is reduced in magnitude from `~-7.5 mm` to `~-1.1 mm`; however, passive contact does not prevent collisions at the control level. Across all 9 conditions, the original controller still suffers `0/64` collision- and drop-free trials (`0/576` total), `31.5%–35.5%` physical inter-finger contact steps, short safe durations (`0.20–0.39 s`), and large control increments (`1.41–1.64 rad`). (For reference, the unconstrained pretrained policy under self-collision achieves `9.39 ± 3.03` cycles in nominal operation, `57/64` drop-free, but incurs `55.7%` physical inter-finger contact steps, `-2.58 mm` mean minimum ellipsoid clearance, and `0/64` collision-free trials.)
- In contrast, feasible-set shaping maintains strictly positive mean minimum clearance across all 9 conditions (`+0.16 mm` to `+1.38 mm`), reduces physical inter-finger contact steps by roughly 15–45× (`0.7%–2.8%`), sustains long collision- and drop-free durations (`5.96–9.22 s`), and maintains smoother control increments (`0.85–1.09 rad`).

![Robustness comparison with PhysX self-collision detection enabled](self_collision_enabled/fig_self_collision_robustness_comparison.png)

---

## Files in This Folder

### Model Verification (`model_verification/`)
- [`model_verification/fig_first_order_lag_verification.png`](model_verification/fig_first_order_lag_verification.png) — Three-panel verification figure: (a) per-joint identified $\kappa_i$ across all 20 actuated DOFs, (b) $10\text{ s}$ open-loop $R^2$ sensitivity with respect to scalar $\kappa$, and (c) $10\text{ s}$ pure open-loop rollout vs. Isaac Gym PhysX across four representative joints.
- [`model_verification/physx_pd_calibration_2048envs.json`](model_verification/physx_pd_calibration_2048envs.json) — Per-DOF and per-finger calibration statistics from 2048 parallel Isaac Gym environments.
- [`model_verification/trajectory_identification_summary.csv`](model_verification/trajectory_identification_summary.csv) & [`model_verification/trajectory_identification_summary.json`](model_verification/trajectory_identification_summary.json) — Per-joint and global OLS / $10\text{ s}$ open-loop verification metrics.

### Main Simulation Datasets & Keyframes
- [`summary_table1.csv`](summary_table1.csv) — Exact summary statistics reported in Table 1 of the manuscript.
- [`per_trial_all_9conditions_64trials.csv`](per_trial_all_9conditions_64trials.csv) — Complete per-trial dataset across all 9 conditions × 2 controllers × 64 trials (1,152 rows).
- [`sweep_measurement_noise_sigma_q.csv`](sweep_measurement_noise_sigma_q.csv) — Aggregated statistics for the measurement noise sweep ($\sigma_q \in \{0, 0.01, 0.02, 0.03, 0.04\}\text{ rad}$), backing Figure 8(a)–(c).
- [`sweep_input_disturbance_sigma_u.csv`](sweep_input_disturbance_sigma_u.csv) — Aggregated statistics for the input disturbance sweep ($\sigma_u \in \{0, 0.025, 0.05, 0.075, 0.10\}\text{ rad}$), backing Figure 8(d)–(f).
- [`representative_trial_waveforms.csv`](representative_trial_waveforms.csv) — 600-step time series of minimum clearance, control increment $\lvert u(t_k) - u(t_{k-1}) \rvert$, tracking error, and pen-spinning cycles for the representative trial ($\sigma_q = 0.02\text{ rad}$) shown in Figure 7(b)–(c).
- [`qp_timing_rtx2070s.json`](qp_timing_rtx2070s.json) — Online OSQP per-step solve-time comparison and speedup ratios on RTX 2070 SUPER.
- [`pbr_keyframes/`](pbr_keyframes/) — Exact 10 high-resolution renders shown in Figure 7(a) (`original_01_t0.00s.png`–`original_05_t1.43s_collision_closeup.png` and `shaped_01_t0.00s.png`–`shaped_05_t1.70s_safe_closeup.png`).

### Self-Collision-Enabled Verification (`self_collision_enabled/`)
- [`self_collision_enabled/fig_self_collision_robustness_comparison.png`](self_collision_enabled/fig_self_collision_robustness_comparison.png) — 8-panel robustness comparison across $\sigma_q$ and $\sigma_u$ (control increment, minimum clearance, time without collision or drop, and real PhysX inter-finger contact step rate).
- [`self_collision_enabled/summary_table1_self_collision.csv`](self_collision_enabled/summary_table1_self_collision.csv) — Table-1-format summary with PhysX inter-finger self-collision enabled.
- [`self_collision_enabled/per_trial_self_collision_9conditions_64trials.csv`](self_collision_enabled/per_trial_self_collision_9conditions_64trials.csv) — Complete 1,152-row per-trial dataset across all 9 conditions.
- [`self_collision_enabled/sweep_measurement_noise_sigma_q_self_collision.csv`](self_collision_enabled/sweep_measurement_noise_sigma_q_self_collision.csv) & [`self_collision_enabled/sweep_input_disturbance_sigma_u_self_collision.csv`](self_collision_enabled/sweep_input_disturbance_sigma_u_self_collision.csv) — Aggregated 5-level noise and disturbance sweeps.
- [`self_collision_enabled/representative_trial_waveforms_self_collision.csv`](self_collision_enabled/representative_trial_waveforms_self_collision.csv) — 600-step representative trial waveforms ($\sigma_q = 0.02\text{ rad}$).
- [`self_collision_enabled/self_collision_summary.json`](self_collision_enabled/self_collision_summary.json) — Machine-readable summary including PhysX bitmask audit and unconstrained pretrained baseline reference.

### Source Code Placeholder
- [`source_code/`](source_code/README.md) — Placeholder folder for source code (to be released in a future update).
