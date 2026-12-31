# 03 — Demonstration Videos

This folder contains the unified overview video covering both numerical applications in Section 5, inline animated previews (`previews/`), and all 9 individual paired comparison videos for the 20-DOF Shadow Dexterous Hand pen-spinning experiments.

All MP4 videos are encoded in standard H.264 (`yuv420p`, `1920x1080`, `30 fps`, `+faststart`) for direct playback across platforms.

---

## Overview Video

- **[`paper_overview_demo.mp4`](paper_overview_demo.mp4)** ([direct download](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/paper_overview_demo.mp4)) — Unified demonstration video (65.6 s, 1080p30) featuring:
  1. **Section 5.1.2 — Safety-Critical Control of a Mobile Robot with Uncertain Dynamics:** Side-by-side evolution of robot position $x(t)$, live original feasible set $\mathcal{F}(x)$ and shaped feasible sets $\mathcal{S}(x)$ ($n_A \in \{6, 12, 36\}$), and control rate $\lvert \dot{u}(t) \rvert$.
  2. **Section 5.2.2 — Anthropomorphic Hand Spinning a Pen:** Paired comparison of learning-based control with the original vs. shaped feasible sets under Case (i) nominal, Case (ii) measurement noise ($\sigma_q = 0.02\text{ rad}$), and Case (iii) input disturbances ($\sigma_u = 0.05\text{ rad}$).

### Inline Animated Previews

| Mobile Robot (Section 5.1.2) | Shadow Hand — Measurement Noise $\sigma_q = 0.02\text{ rad}$ (Fig. 7) |
| :---: | :---: |
| [![Mobile Robot Preview](previews/demo_01_mobile_robot.gif)](paper_overview_demo.mp4) | [![Shadow Hand Noise Preview](previews/demo_02_shadow_hand_meas_noise.gif)](shadow_hand_all_conditions/03_meas_noise_0p02rad_original_vs_shaped.mp4) |

| Shadow Hand — Nominal | Shadow Hand — Input Disturbance $\sigma_u = 0.05\text{ rad}$ |
| :---: | :---: |
| [![Shadow Hand Nominal Preview](previews/demo_03_shadow_hand_nominal.gif)](shadow_hand_all_conditions/01_nominal_original_vs_shaped.mp4) | [![Shadow Hand Disturbance Preview](previews/demo_04_shadow_hand_input_disturb.gif)](shadow_hand_all_conditions/07_ctrl_perturb_0p05rad_original_vs_shaped.mp4) |

---

## Shadow Hand Paired Comparison Videos — All 9 Conditions (`shadow_hand_all_conditions/`)

For each condition, among the 64 evaluated trials, the representative trial is selected as the one whose pen-spinning cycles under the two controllers are closest to their respective medians. Colliding phalanx pairs (where $\min_{(i,j)\in\mathcal{P}} h_{ij}(x) + D_s - D < 0$) are highlighted in red, with a brief freeze-frame closeup at the onset of collision.

| File | Condition | Measurement Noise $\sigma_q$ | Input Disturbance $\sigma_u$ | Direct Download |
|---|---|---:|---:|:---:|
| [`01_nominal_original_vs_shaped.mp4`](shadow_hand_all_conditions/01_nominal_original_vs_shaped.mp4) | Nominal | `0.00 rad` | `0.000 rad` | [MP4](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/shadow_hand_all_conditions/01_nominal_original_vs_shaped.mp4) |
| [`02_meas_noise_0p01rad_original_vs_shaped.mp4`](shadow_hand_all_conditions/02_meas_noise_0p01rad_original_vs_shaped.mp4) | Measurement noise | `0.01 rad` | `0.000 rad` | [MP4](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/shadow_hand_all_conditions/02_meas_noise_0p01rad_original_vs_shaped.mp4) |
| [`03_meas_noise_0p02rad_original_vs_shaped.mp4`](shadow_hand_all_conditions/03_meas_noise_0p02rad_original_vs_shaped.mp4) | Measurement noise (Fig. 7) | `0.02 rad` | `0.000 rad` | [MP4](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/shadow_hand_all_conditions/03_meas_noise_0p02rad_original_vs_shaped.mp4) |
| [`04_meas_noise_0p03rad_original_vs_shaped.mp4`](shadow_hand_all_conditions/04_meas_noise_0p03rad_original_vs_shaped.mp4) | Measurement noise | `0.03 rad` | `0.000 rad` | [MP4](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/shadow_hand_all_conditions/04_meas_noise_0p03rad_original_vs_shaped.mp4) |
| [`05_meas_noise_0p04rad_original_vs_shaped.mp4`](shadow_hand_all_conditions/05_meas_noise_0p04rad_original_vs_shaped.mp4) | Measurement noise | `0.04 rad` | `0.000 rad` | [MP4](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/shadow_hand_all_conditions/05_meas_noise_0p04rad_original_vs_shaped.mp4) |
| [`06_ctrl_perturb_0p025rad_original_vs_shaped.mp4`](shadow_hand_all_conditions/06_ctrl_perturb_0p025rad_original_vs_shaped.mp4) | Input disturbance | `0.00 rad` | `0.025 rad` | [MP4](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/shadow_hand_all_conditions/06_ctrl_perturb_0p025rad_original_vs_shaped.mp4) |
| [`07_ctrl_perturb_0p05rad_original_vs_shaped.mp4`](shadow_hand_all_conditions/07_ctrl_perturb_0p05rad_original_vs_shaped.mp4) | Input disturbance | `0.00 rad` | `0.050 rad` | [MP4](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/shadow_hand_all_conditions/07_ctrl_perturb_0p05rad_original_vs_shaped.mp4) |
| [`08_ctrl_perturb_0p075rad_original_vs_shaped.mp4`](shadow_hand_all_conditions/08_ctrl_perturb_0p075rad_original_vs_shaped.mp4) | Input disturbance | `0.00 rad` | `0.075 rad` | [MP4](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/shadow_hand_all_conditions/08_ctrl_perturb_0p075rad_original_vs_shaped.mp4) |
| [`09_ctrl_perturb_0p10rad_original_vs_shaped.mp4`](shadow_hand_all_conditions/09_ctrl_perturb_0p10rad_original_vs_shaped.mp4) | Input disturbance | `0.00 rad` | `0.100 rad` | [MP4](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/shadow_hand_all_conditions/09_ctrl_perturb_0p10rad_original_vs_shaped.mp4) |

Metadata and SHA-256 hashes for all MP4 videos are listed in [`video_manifest.json`](video_manifest.json).
