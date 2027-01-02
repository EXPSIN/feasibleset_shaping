# Supplementary Materials: Feasible-Set Shaping for Lipschitz Continuity of Optimization-Based Nonlinear Controllers

**English** | [简体中文](README_zh.md)

**Authors:** Si Wu, Tengfei Liu, Yiguang Hong, Zhong-Ping Jiang, and Tianyou Chai

This repository provides supplementary materials supporting the model verification and numerical simulation studies in the manuscript *"Feasible-Set Shaping for Lipschitz Continuity of Optimization-Based Nonlinear Controllers"*.

> **Note:** Source code placeholders (`source_code/`) are included in each application folder and will be populated in a future update.

---

## Demonstration Videos

> Click any preview below (or the links underneath) to view or download the full **1080p @ 30 fps** MP4 videos.
> Full unified overview video covering both applications (65.6 s, 1920×1080): **[`03_videos/paper_overview_demo.mp4`](03_videos/paper_overview_demo.mp4)** ([direct download](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/paper_overview_demo.mp4))

### 1. Mobile Robot Safety-Critical Control with Uncertain Dynamics (Section 5.1.2)

[![Mobile Robot Safety-Critical Control Demo](03_videos/previews/demo_01_mobile_robot.gif)](03_videos/paper_overview_demo.mp4)

*Live comparison of robot trajectories, original feasible set $\mathcal{F}(x)$ vs. shaped feasible sets $\mathcal{S}(x)$ ($n_A \in \{6, 12, 36\}$), and velocity-command change rate $\lvert \dot{u} \rvert$. The original controller spikes at $\lvert \dot{u} \rvert_{\max} = 272.31\text{ m/s}^2$ and collides with the lower obstacle, whereas all three shaped controllers vary smoothly ($\lvert \dot{u} \rvert_{\max} \le 12.20\text{ m/s}^2$) and remain safe.*

### 2. 20-DOF Anthropomorphic Hand Spinning a Pen (Section 5.2.2)

[![Shadow Hand Pen-Spinning Demo — Measurement Noise](03_videos/previews/demo_02_shadow_hand_meas_noise.gif)](03_videos/shadow_hand_all_conditions/03_meas_noise_0p02rad_original_vs_shaped.mp4)

*Representative trial under joint-angle measurement noise ($\sigma_q = 0.02\text{ rad}$, matching Fig. 7 in the manuscript; colliding phalanx pairs highlighted in red). Full 1080p30 MP4: [`03_meas_noise_0p02rad_original_vs_shaped.mp4`](03_videos/shadow_hand_all_conditions/03_meas_noise_0p02rad_original_vs_shaped.mp4).*

| Case (i): Nominal ($\sigma_q = 0,\ \sigma_u = 0$) | Case (iii): Input Disturbance ($\sigma_u = 0.05\text{ rad}$) |
| :---: | :---: |
| [![Nominal Demo](03_videos/previews/demo_03_shadow_hand_nominal.gif)](03_videos/shadow_hand_all_conditions/01_nominal_original_vs_shaped.mp4) | [![Input Disturbance Demo](03_videos/previews/demo_04_shadow_hand_input_disturb.gif)](03_videos/shadow_hand_all_conditions/07_ctrl_perturb_0p05rad_original_vs_shaped.mp4) |
| [Full 1080p30 MP4](03_videos/shadow_hand_all_conditions/01_nominal_original_vs_shaped.mp4) | [Full 1080p30 MP4](03_videos/shadow_hand_all_conditions/07_ctrl_perturb_0p05rad_original_vs_shaped.mp4) |

All 9 evaluated noise and disturbance condition videos (1080p30) are indexed in **[`03_videos/README.md`](03_videos/README.md)**.

---

## Repository Structure

| Directory | Manuscript Reference | Summary of Contents |
|---|---|---|
| [`01_mobile_robot_safety_control/`](01_mobile_robot_safety_control/README.md) | Section 5.1.2, Figs. 4–5 | Quantitative metrics, full closed-loop trajectory CSVs (Original vs. Shaped for $n_A \in \{6, 12, 36\}$), MATLAB result archive, and `source_code/` placeholder. |
| [`02_anthropomorphic_hand_pen_spinning/`](02_anthropomorphic_hand_pen_spinning/README.md) | Section 5.2.2, Table 1, Figs. 7–8 | First-order joint-tracking model verification (`model_verification/`), main pen-spinning datasets (Table 1, 64-trial × 9-condition dataset, sweeps, waveforms, OSQP timing, Fig. 7(a) PBR keyframes), **self-collision-enabled** cross-validation across all 9 conditions (`self_collision_enabled/`), and `source_code/` placeholder. |
| [`03_videos/`](03_videos/README.md) | Sections 5.1.2 & 5.2.2 | Unified 1080p30 overview demonstration video covering both applications, animated inline previews (`previews/`), and all 9 individual 1080p30 paired comparison videos across nominal, measurement-noise, and input-disturbance conditions for the Shadow Hand. |

---

## Quick Highlights

1. **Mobile Robot Safety-Critical Control (Section 5.1.2):**
   Under uncertain actuator dynamics (fixed-step RK4 integration at $\Delta t = 0.01\text{ s}$, with distance-based CBFs $h_i(x) = \lvert x - o_i \rvert - D$, $\gamma = 2.5$, $\epsilon_h = 0.22$), the controller with the original feasible set exhibits an abrupt velocity-command rate spike ($\lvert \dot{u} \rvert_{\max} = 272.31\text{ m/s}^2$, backward finite difference at $\Delta t = 0.01\text{ s}$) and collides with the lower obstacle ($\min_i \lvert x - o_i \rvert = 0.7596\text{ m} < D = 0.9\text{ m}$). With the shaped feasible set ($n_A \in \{6, 12, 36\}$), the command varies smoothly ($\lvert \dot{u} \rvert_{\max} \le 12.20\text{ m/s}^2$) and the robot remains safe throughout ($\min_i \lvert x - o_i \rvert \in [0.9430,\, 0.9896]\text{ m} > D$).

2. **20-DOF Shadow Dexterous Hand — Model Verification & Pen Spinning (Section 5.2.2):**
   - **First-order lag model verification:** Across both a 2048-environment PhysX calibration (223,415 static joint-step samples and per-joint dynamic medians across the 20 actuated DOFs at $60\text{ Hz}$) and $10\text{ s}$ closed-loop pen-spinning rollouts evaluated on the joint-limit-clipped PhysX actuator targets, the 20 actuated joints closely follow $\dot{x} = \kappa (u - x)$ with $\kappa \approx 8.0\text{ s}^{-1}$ ($10\text{ s}$ pure open-loop rollout $R^2 = 0.974$, $\text{RMSE} = 0.046\text{ rad}$ for the shaped controller; $R^2 = 0.943$, $\text{RMSE} = 0.068\text{ rad}$ for the original controller). See [`02_anthropomorphic_hand_pen_spinning/model_verification/fig_first_order_lag_verification.png`](02_anthropomorphic_hand_pen_spinning/model_verification/fig_first_order_lag_verification.png).
   - **Main benchmark results (Table 1 & Figs. 7–8):** Across 64 trials per condition (nominal, measurement noise $\sigma_q \in [0, 0.04]\text{ rad}$, and input disturbances $\sigma_u \in [0, 0.10]\text{ rad}$), feasible-set shaping increases the mean minimum ellipsoid-based inter-finger clearance in all 9 evaluated conditions and keeps it strictly positive in 8 of 9 conditions (at the highest input disturbance $\sigma_u = 0.10\text{ rad}$, the mean minimum ellipsoid clearance is `-0.6168 mm` vs. `-9.3864 mm` for the original controller). It substantially improves ellipsoid-based collision- and drop-free survival (`61/64` vs. `0/64` nominal; `54/64` vs. `1/64` at $\sigma_q = 0.02\text{ rad}$; `50/64` vs. `0/64` at $\sigma_u = 0.05\text{ rad}$), reduces control increments $\lvert u(t_k) - u(t_{k-1}) \rvert$, and shortens amortized GPU OSQP solve time per instance (batch size 64) by approximately 15–20× (single-instance batch-1 GPU speedup: 4.4–4.8×). Secondary capsule-surface clearance metrics and full timing breakdowns are detailed in [`02_anthropomorphic_hand_pen_spinning/README.md`](02_anthropomorphic_hand_pen_spinning/README.md).
   - **Verification with PhysX inter-finger self-collision enabled (`self_collision_enabled/`):** Re-evaluating the exact same trained controllers across all 9 conditions (1,152 trials) with physical inter-finger rigid-body self-collision enabled confirms qualitatively similar system behavior: the original controller still experiences `0/64` ellipsoid-safe & drop-free trials (and `0/64` zero-reported-contact trials) across all 9 conditions with `31.5%–35.5%` of simulation steps in reported PhysX inter-finger contact (and an unconstrained pretrained baseline incurs `55.7%` contact steps, `0/64` collision-free), whereas feasible-set shaping reduces reported PhysX inter-finger contact steps to `0.7%–2.8%`, maintains strictly positive mean minimum ellipsoid clearance across all 9 conditions (`+0.16 mm` to `+1.38 mm`), and achieves `49/64` (nominal), `57/64` ($\sigma_q = 0.02\text{ rad}$), and `46/64` ($\sigma_u = 0.05\text{ rad}$) ellipsoid-safe & drop-free trials (`9/64`, `3/64`, and `2/64` with strictly zero reported PhysX contact steps under the `2.0 mm` capsule `contact_offset`). See [`02_anthropomorphic_hand_pen_spinning/self_collision_enabled/fig_self_collision_robustness_comparison.png`](02_anthropomorphic_hand_pen_spinning/self_collision_enabled/fig_self_collision_robustness_comparison.png) and [`02_anthropomorphic_hand_pen_spinning/README.md`](02_anthropomorphic_hand_pen_spinning/README.md).

---

## Integrity Verification

SHA-256 checksums for all files in this repository are recorded in [`SHA256SUMS.txt`](SHA256SUMS.txt).
