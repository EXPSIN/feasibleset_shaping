# 补充材料：Feasible-Set Shaping for Lipschitz Continuity of Optimization-Based Nonlinear Controllers

[English](README.md) | **简体中文**

**作者：** Si Wu（吴思）、Tengfei Liu（刘腾飞）、Yiguang Hong（洪奕光）、Zhong-Ping Jiang（姜钟平）、Tianyou Chai（柴天佑）

本仓库提供论文 *"Feasible-Set Shaping for Lipschitz Continuity of Optimization-Based Nonlinear Controllers"* 中模型验证与数值仿真的补充材料。

> **说明：** 各应用目录下已预留源代码占位文件夹（`source_code/`），后续将在合适时间统一公开源代码。

---

## 演示视频

> 点击下方任意动态预览图（或图下链接），即可查看或下载完整的 **1080p @ 30 fps** 高清 MP4 视频。
> 涵盖两个应用案例的完整总览视频（65.6 s，1920×1080）：**[`03_videos/paper_overview_demo.mp4`](03_videos/paper_overview_demo.mp4)**（[直接下载](https://github.com/EXPSIN/feasibleset_shaping/raw/main/03_videos/paper_overview_demo.mp4)）

### 1. 存在动态不确定性的移动机器人安全关键控制（Section 5.1.2）

[![Mobile Robot Safety-Critical Control Demo](03_videos/previews/demo_01_mobile_robot.gif)](03_videos/paper_overview_demo.mp4)

*实时对比移动机器人运动轨迹、原始可行集 $\mathcal{F}(x)$ 与重塑可行集 $\mathcal{S}(x)$（$n_A \in \{6, 12, 36\}$）的演化过程以及速度指令变化率 $\lvert \dot{u} \rvert$。采用原始可行集的控制器在穿过双障碍物间隙时出现剧烈跳变（$\lvert \dot{u} \rvert_{\max} = 272.31\text{ m/s}^2$）并与下方障碍物发生碰撞；采用重塑可行集的三种控制器指令变化平稳（$\lvert \dot{u} \rvert_{\max} \le 12.20\text{ m/s}^2$），全程保持安全。*

### 2. 20 自由度仿人灵巧手转笔控制（Section 5.2.2）

[![Shadow Hand Pen-Spinning Demo — Measurement Noise](03_videos/previews/demo_02_shadow_hand_meas_noise.gif)](03_videos/shadow_hand_all_conditions/03_meas_noise_0p02rad_original_vs_shaped.mp4)

*关节角测量噪声工况（$\sigma_q = 0.02\text{ rad}$，对应论文图 7）下的代表性试验对比（发生碰撞的指节对以红色高亮标出）。完整 1080p30 MP4：[`03_meas_noise_0p02rad_original_vs_shaped.mp4`](03_videos/shadow_hand_all_conditions/03_meas_noise_0p02rad_original_vs_shaped.mp4)。*

| 工况 (i)：名义情形（$\sigma_q = 0,\ \sigma_u = 0$） | 工况 (iii)：输入扰动（$\sigma_u = 0.05\text{ rad}$） |
| :---: | :---: |
| [![Nominal Demo](03_videos/previews/demo_03_shadow_hand_nominal.gif)](03_videos/shadow_hand_all_conditions/01_nominal_original_vs_shaped.mp4) | [![Input Disturbance Demo](03_videos/previews/demo_04_shadow_hand_input_disturb.gif)](03_videos/shadow_hand_all_conditions/07_ctrl_perturb_0p05rad_original_vs_shaped.mp4) |
| [完整 1080p30 MP4](03_videos/shadow_hand_all_conditions/01_nominal_original_vs_shaped.mp4) | [完整 1080p30 MP4](03_videos/shadow_hand_all_conditions/07_ctrl_perturb_0p05rad_original_vs_shaped.mp4) |

全部 9 种噪声与扰动工况的 1080p30 对比视频索引见 **[`03_videos/README.md`](03_videos/README.md)**。

---

## 仓库目录结构

| 目录 | 论文对应位置 | 内容简介 |
|---|---|---|
| [`01_mobile_robot_safety_control/`](01_mobile_robot_safety_control/README.md) | Section 5.1.2，图 4–5 | 定量指标汇总、原始与重塑可行集（$n_A \in \{6, 12, 36\}$）完整闭环轨迹 CSV、MATLAB 结果归档文件及 `source_code/` 占位目录。 |
| [`02_anthropomorphic_hand_pen_spinning/`](02_anthropomorphic_hand_pen_spinning/README.md) | Section 5.2.2，表 1，图 7–8 | 关节跟踪一阶惯性模型验证（`model_verification/`）、主仿真数据集（表 1、9 工况 × 64 次试验完整记录、噪声/扰动扫描、代表性波形、OSQP 耗时基准、图 7(a) 高清渲染关键帧）、**开启 PhysX 自碰撞检测**的 9 工况交叉验证（`self_collision_enabled/`）及 `source_code/` 占位目录。 |
| [`03_videos/`](03_videos/README.md) | Sections 5.1.2 & 5.2.2 | 涵盖两个应用案例的 1080p30 总览演示视频、首页动态预览图（`previews/`），以及灵巧手全部 9 种工况（名义、测量噪声、输入扰动）的 1080p30 成对对比视频。 |

---

## 核心结果概览

1. **移动机器人安全关键控制（Section 5.1.2）：**
   在存在未建模执行器动态的情况下（定步长 RK4，步长 $\Delta t = 0.01\text{ s}$，采用距离型 CBF $h_i(x) = \lvert x - o_i \rvert - D$，$\gamma = 2.5$，$\epsilon_h = 0.22$），基于原始可行集的控制器出现显著的速度指令变化率尖峰（$\lvert \dot{u} \rvert_{\max} = 272.31\text{ m/s}^2$，按 $\Delta t = 0.01\text{ s}$ 后向差分计算），导致机器人与下方障碍物发生碰撞（$\min_i \lvert x - o_i \rvert = 0.7596\text{ m} < D = 0.9\text{ m}$）。采用可行集重塑（$n_A \in \{6, 12, 36\}$）后，控制指令变化平缓（$\lvert \dot{u} \rvert_{\max} \le 12.20\text{ m/s}^2$），机器人全程安全通过（$\min_i \lvert x - o_i \rvert \in [0.9430,\, 0.9896]\text{ m} > D$）。

2. **20 自由度仿人灵巧手——模型验证与转笔控制（Section 5.2.2）：**
   - **一阶惯性关节跟踪模型验证：** 在 2048 并行环境 PhysX 标定（20 个驱动关节在 $60\text{ Hz}$ 下的 223,415 个静态步样本及逐关节动态响应中位数）及基于限幅后执行器指令的 $10\text{ s}$ 闭环转笔轨迹验证中，20 个驱动关节良好符合 $\dot{x} = \kappa (u - x)$，辨识增益 $\kappa \approx 8.0\text{ s}^{-1}$（$10\text{ s}$ 纯开环前推验证：重塑控制器 $R^2 = 0.974$、$\text{RMSE} = 0.046\text{ rad}$；原始控制器 $R^2 = 0.943$、$\text{RMSE} = 0.068\text{ rad}$）。详见 [`02_anthropomorphic_hand_pen_spinning/model_verification/fig_first_order_lag_verification.png`](02_anthropomorphic_hand_pen_spinning/model_verification/fig_first_order_lag_verification.png)。
   - **主仿真对比结果（表 1 与图 7–8）：** 在每种工况 64 次试验（名义、测量噪声 $\sigma_q \in [0, 0.04]\text{ rad}$、输入扰动 $\sigma_u \in [0, 0.10]\text{ rad}$）下，可行集重塑在全部 9 个测试工况下均大幅提高了基于椭球模型的平均指间最小间隙，其中 8 个工况的均值严格为正（仅在最大输入扰动 $\sigma_u = 0.10\text{ rad}$ 时均值为 `-0.6168 mm`，而原始控制器为 `-9.3864 mm`）。同时，按椭球间隙非负且不掉笔统计的成功率显著提升（名义 `61/64` vs. `0/64`；$\sigma_q = 0.02\text{ rad}$ 下 `54/64` vs. `1/64`；$\sigma_u = 0.05\text{ rad}$ 下 `50/64` vs. `0/64`），控制增量 $\lvert u(t_k) - u(t_{k-1}) \rvert$ 明显降低，64 路并行 GPU OSQP 单实例摊销求解时间缩短约 15–20 倍（单路 `batch_size = 1` GPU 求解加速约 4.4–4.8 倍）。胶囊体表面间隙指标与完整计时细节见 [`02_anthropomorphic_hand_pen_spinning/README.md`](02_anthropomorphic_hand_pen_spinning/README.md)。
   - **开启 PhysX 指间自碰撞检测的验证（`self_collision_enabled/`）：** 在开启物理刚体指间自碰撞的条件下，对完全相同的两个已训练控制器在全部 9 种工况（共 1,152 次试验）重新评测，定性行为与正文一致：原始控制器在全部 9 种工况下按椭球判据达标且不掉笔（以及零报告接触且不掉笔）的试验数均为 `0/64`，且有 `31.5%–35.5%` 的仿真步出现报告的 PhysX 指间接触（无安全约束预训练基线更是高达 `55.7%` 接触步、`0/64` 无碰撞）；而可行集重塑将报告的 PhysX 指间接触步比例降至 `0.7%–2.8%`，在全部 9 种工况下保持严格为正的平均最小椭球间隙（`+0.16 mm` 至 `+1.38 mm`），在名义、$\sigma_q = 0.02\text{ rad}$、$\sigma_u = 0.05\text{ rad}$ 下按椭球判据达标且不掉笔的试验数分别为 `49/64`、`57/64`、`46/64`（在 `2.0 mm` PhysX 胶囊体 `contact_offset` 下严格零报告接触步且不掉笔的试验数分别为 `9/64`、`3/64`、`2/64`）。详见 [`02_anthropomorphic_hand_pen_spinning/self_collision_enabled/fig_self_collision_robustness_comparison.png`](02_anthropomorphic_hand_pen_spinning/self_collision_enabled/fig_self_collision_robustness_comparison.png) 及 [`02_anthropomorphic_hand_pen_spinning/README.md`](02_anthropomorphic_hand_pen_spinning/README.md)。

---

## 文件完整性校验

本仓库所有文件的 SHA-256 校验码记录于 [`SHA256SUMS.txt`](SHA256SUMS.txt)。
