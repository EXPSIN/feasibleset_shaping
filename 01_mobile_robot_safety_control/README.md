# 01 — Numerical Simulations: Mobile Robot Safety-Critical Control (Section 5.1.2)

This folder contains the simulation result datasets for Section 5.1.2 (Figures 4 and 5) of the manuscript: safety-critical control of a planar mobile robot with uncertain actuator dynamics passing between two disc-shaped obstacles.

---

## Simulation Setup

- **Plant dynamics:** $\dot{x} = u + \tilde{u}$, $\dot{v} = A_s(v - u)$ with $\tilde{u} = v - u$ and $A_s = [-6, 0; -c_c, -6]$ ($c_c = -10$).
- **Initial condition:** $x(0) = [-6; 0]$, $v(0) = [0; 0]$; reference velocity $-\eta = [5; 0]$ ($R = I_2$, $\eta = [-5; 0]$).
- **Obstacles:** Two discs centered at $o_1 = [0; 1]$ and $o_2 = [0; -1]$ with radius $D = 0.9\text{ m}$.
- **Numerical integration & QP solver:** Fixed-step fourth-order Runge–Kutta (RK4) with step size $\Delta t = 0.01\text{ s}$ until $[x]_1 \ge 3$; MATLAB `quadprog` (`active-set`, constraint and optimality tolerances $10^{-10}$). The reported command change rate $\dot{u}(t_k)$ and peak $\lvert \dot{u} \rvert_{\max}$ are computed via backward finite difference $(u(t_k) - u(t_{k-1}))/\Delta t$ at $\Delta t = 0.01\text{ s}$ (with $\dot{u}(t_0) = 0$).
- **CBF and shaping parameters:** $h_i(x) = \lvert x - o_i \rvert - D$, $\gamma = 2.5$, $\epsilon_h = 0.22$, $k_A = 2$, and regular $n_A$-gon positive-spanning matrices $A$ with $n_A \in \{6, 12, 36\}$ ($\mu_A = \cos(\pi/n_A)$).

---

## Summary Metrics (`summary_metrics.csv`)

| Controller | $n_A$ | $\mu_A$ | Safe ($\min_i \lvert x - o_i \rvert \ge 0.9\text{ m}$) | $\min_i \lvert x - o_i \rvert$ (m) | Max $\lvert \dot{u} \rvert$ ($\text{m/s}^2$) | Traversal Time to $[x]_1 = 3$ (s) |
|---|---:|---:|:---:|---:|---:|---:|
| Original feasible set | — | — | No (collision) | `0.7596` | `272.3076` | `3.48` |
| Shaped feasible set | `6` | `0.8660` | Yes | `0.9896` | `12.2022` | `11.37` |
| Shaped feasible set | `12` | `0.9659` | Yes | `0.9740` | `12.2022` | `7.05` |
| Shaped feasible set | `36` | `0.9962` | Yes | `0.9430` | `12.1557` | `5.24` |

---

## Files in This Folder

- [`summary_metrics.csv`](summary_metrics.csv) — Quantitative comparison across the original controller and all three shaped controllers ($n_A \in \{6, 12, 36\}$).
- [`trajectories_original.csv`](trajectories_original.csv) — Complete time series (`t`, `x`, `v`, `u`, `u_dot`, `|u_dot|`, obstacle distance, clearance) for the original feasible set.
- [`trajectories_shaped_nA6.csv`](trajectories_shaped_nA6.csv), [`trajectories_shaped_nA12.csv`](trajectories_shaped_nA12.csv), [`trajectories_shaped_nA36.csv`](trajectories_shaped_nA36.csv) — Complete time series for the shaped feasible sets with $n_A = 6, 12, 36$.
- [`safety_paper_comparison_results.mat`](safety_paper_comparison_results.mat) — Raw MATLAB simulation result archive backing Figures 4–5 and the mobile robot scene in [`03_videos/paper_overview_demo.mp4`](../03_videos/paper_overview_demo.mp4).
- [`source_code/`](source_code/README.md) — Placeholder folder for source code (to be released in a future update).
