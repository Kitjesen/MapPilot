# 3D 局部避障：参考论文、本地参数差异与消融记录

核对日期：2026-12-10。
对应分支：`feat/local-avoidance-p0-p1`（`src/kernels/nav/`）。
验证边界：以下所有数据均来自 **x86-64 离线闭环仿真与 Rust 单元测试/fuzz 测试**，不替代 ARM64 实机无运动或监督运动验收。

---

## 1. 已落地论文与本地实现差异

> 所有扩展均保留原生 3D 体素占据（`ScanGridView` + `LocalEsdf3d`）作为唯一硬碰撞权威，不以 2D 投影替代 3D 几何安全校验。

| 模块与能力 | 参考论文 | 论文核心机制 | LingTu 本地实现与差异原因 | 代码落点 |
| --- | --- | --- | --- | --- |
| 二阶段退火采样 | [DIAL-MPC / APC (`arXiv:2409.15610`)](https://arxiv.org/abs/2409.15610) | 粗采样全局探索 + 细采样沿时间步退火（horizon annealing）收敛 | 仅在静态拥挤/受阻且 Stage-1 产生真实位移时触发 Stage-2（`K_ANNEAL_NOISE=16`），封闭盒/静止态直接跳过，防止无解死胡同里产生微抖动；楼梯模式跳过以保留轴向安全姿态 | `src/kernels/nav/nav_ctrl/src/mppi_3d/mod.rs` |
| ESS 自适应退火预算 | [Exploration as Feedback (`arXiv:2611.19252`)](https://arxiv.org/abs/2611.19252) / [SOPPI (`arXiv:2511.02015`)](https://arxiv.org/abs/2511.02015) | 探索方差等价于隐式反馈增益；有效样本数（ESS）退化意味着局部约束收窄 | 未引入 SVGD 核矩阵开销，而是直接复用 Stage-1 权重计算 `ess = (sum w)^2 / sum(w^2)`：前路无挡且 `ess >= 6.0` 时将 `anneal_beta` 收紧至 `0.34` 并将 Stage-2 样本减半；窄缝 `ess <= 2.5` 时放宽至 `0.54` 全量探索；`ref_blocked_ahead` 时固定全量 `0.45` | `src/kernels/nav/nav_ctrl/src/mppi_3d/mod.rs` |
| SE(2) C-Free 中轴穿缝采样 | [CFU-MPPI (`arXiv:2510.16905`, ICRA 2026)](https://arxiv.org/abs/2510.16905) | 先在自由配置空间提取中轴/脊线，再集中采样穿过狭窄通道 | 直接在 3D `LocalEsdf3d` 上沿前向弧长切面扫描最大净空脊线，生成低/中速穿缝种子；当最宽验证缝隙量化净空 `< 0.085 m` 时按 `esdf_soft_scale` 比例温和缩放软斥力（硬体素占据保持零妥协） | `src/kernels/nav/nav_ctrl/src/mppi_3d/{mod,seeds,rollout}.rs` |
| 动态行人在线保形裕度 | [Online Conformal Prediction (`arXiv:2601.02948`)](https://arxiv.org/abs/2601.02948) | 根据历史预测残差在线更新分位数，给不确定动态目标加统计安全包络 | 仅放大 `t > 0` 的未来软斥力与扫掠管（`cp_pad <= 0.30 m`），绝不膨胀 `t = 0` 当前硬碰撞核，避免近距离行人触发瞬时误锁死 | `src/kernels/nav/nav_ctrl/src/mppi_3d/rollout.rs`, `src/kernels/nav/nav_core/src/motion_layer.rs` |
| 接触前激光镜面/透射玻璃盾 | [TOPGN (`arXiv:2408.05608`)](https://arxiv.org/abs/2408.05608) + [Zhao et al. (`arXiv:2406.10494`)](https://arxiv.org/abs/2406.10494) | 利用激光正入射镜面强度尖峰 + 透射穿透验证 + 切向平面外推在接触前建墙 | 限制菲涅尔高光角宽 `<= 16°`（排除整面光亮墙）、要求后方透射扇区 `>= 4` 且 2 帧滑动确认（排除反光路牌/细立柱）；确认玻璃以**非破坏式 3D overlay** 叠加入位图打包，斜射穿透激光射线无法通过 log-odds 擦除已锁玻璃 | `src/kernels/nav/nav_rt/src/specular_glass.rs`, `src/kernels/nav/nav_rt/src/navd/scene.rs` |
| 零回波玻璃本体触碰兜底 | [VP-Nav (`arXiv:2112.02094`)](https://arxiv.org/abs/2112.02094) | 当视觉/激光报空但本体控制指令与里程计位移持续失配时，注入虚拟障碍墙 | 响应窗口收紧至 `0.30 s`（`MIN_EXPECTED_DISP_M=0.095 m`, `MAX_ACTUAL_DISP_M=0.025 m`），新增门框急转抑制（`cmd_spd < 0.85 * cmd_w`），保持紧凑 `±0.06 m` 原始墙块（膨胀后约 `0.68 m`）防止擦碰门框误封 `1.00 m` 窄门 | `src/kernels/nav/nav_rt/src/navd/scene.rs` |

---

## 2. 16 场景离线 A/B 实测对比

复现命令（在仓库根目录执行）：

```bash
cargo run --release -p lingtu_nav_rt --example local_avoidance_ab_bench
```

| 场景 | 升级前（BEFORE） | 升级后（AFTER） | 关键变化 |
| --- | --- | --- | --- |
| `S1a tight_slalom`（0.70 m 极窄穿柱） | `reached=false`, `blocked=916`, `35.98 s` | **`reached=true`**, `blocked=0`, `17.80 s`, `min_clr=0.055 m`, `p99=620.3 us` | 彻底消除卡死，ESS-DIAL 提升净空 +53%（`0.036→0.055 m`） |
| `S1b cluttered_slalom` | `reached=true`, `16.66 s`, `min_clr=0.065 m` | **`reached=true`**, `16.60 s`, `min_clr=0.077 m`, `rms_wz_rate=1.01` | 更稳更顺（角加加速度 `-6.5%`，净空 `+18%`） |
| `S2a juking_pedestrians` | `reached=true`, `actor_col=0`, `near_miss=0` | `reached=true`, `actor_col=0`, `near_miss=0`, `cp_q_max=0.240 m` | 零碰撞 |
| `S2b steady_pedestrians_ctrl` | `actor_col=0`, `near_miss=15`, `min_actor_clr=0.106 m` | `actor_col=0`, **`near_miss=0`**, **`min_actor_clr=0.233 m`** | 险情清零，最小行人净空翻倍 |
| `S2c sudden_juke_cutin` | `actor_col=0`, `near_miss=72`, `min_actor_clr=0.002 m` | `actor_col=0`, **`near_miss=11`**, **`min_actor_clr=0.119 m`** | 险情降 85%，安全距离放大 59× |
| `S3a..S3e` 盲角与开阔对照 | `collisions=0`, `S3c=8.58 s` | `collisions=0`, `S3c=8.58 s`, `S3c step_mean=139.4 us` | 开阔场景零退化，单步更轻（`167→139 us`） |
| `S4a ar_glass_125cm_door`（零回波玻璃） | `reached=false`, `glass_contact=18.02 s` | **`reached=true`**, `glass_contact=4.08 s`, `22.48 s`, `blocked=0` | 不可达→可达；相比首版 VP-Nav 触墙再降 -43% |
| `S4c ar_glass_100cm_door`（1.00 m 窄门） | `reached=false`, `glass_contact=18.02 s` | **`reached=true`**, `glass_contact=2.56 s`, `22.00 s` | 1.00 m 极限窄门成功脱困 |
| `S4b open_glass_ctrl` | `reached=true`, `barriers=0`, `7.96 s` | `reached=true`, `barriers=0`, `7.96 s` | 零误报 |
| `S5a optical_glass_wide_door` | `reached=true`, `spec_planes=0` | **`reached=true`**, `glass_contact=0.00 s`, `spec_planes=1`, `blocked=0` | 接触前锁定玻璃 |
| `S5b optical_glass_room_wall`（4.4 m 会议室） | `glass_contact=3.12 s`, `blocked=4` | **`reached=true`**, **`glass_contact=0.00 s`**, `spec_planes=1`, `proprio=0` | 触墙时长 `3.12 s → 0.00 s` |
| `S5c optical_false_pos_ctrl`（反光诱饵对照） | `reached=true`, `7.96 s` | `reached=true`, `spec_planes=0`, `7.96 s` | 光亮墙/反光牌/细柱零误报 |

全量单元测试与 fuzz 回归：`lingtu_nav_ctrl` `113/113`、`lingtu_nav_rt` `76/76`（1 ignored bench）、`nav_invariants_fuzz` `11/11`。

---

## 3. 已验证退化并回退的方案（消融反例）

1. **4 节点三次样条噪声库替代 `AR(1)`**：过度平滑了 `t = 0..3` 的起始转向激励，导致 `S2c sudden_juke_cutin` 由 `actor_col=0` 退化为 `61` 次碰撞，且 `S1a` 最小净空由 `0.036 m` 跌至 `0.004 m`。**决策：回退，保留 `AR(1)`（`ALPHA=0.78`）。**
2. **加宽触碰虚拟墙块（`±0.16 m`）+ 共线桥接**：在 `S4c`（1.00 m 窄门）擦碰门框边缘时，膨胀叠加将门洞净宽压到 `< 0.56 m`，直接封死可行门洞（`reached=false`）。**决策：回退，保留紧凑 `±0.06 m` 块 + `0.30 s` 窗口 + 门框转向抑制。**
3. **无条件 ESS 减半 Stage-2**：在 `ref_blocked_ahead == true` 时也减半 Stage-2 并收紧方差，导致 `S5a` 出现 `blocked=70`。**决策：增加 `!ref_blocked_ahead` 守卫后全绿。**

---

## 4. 下一阶段高价值论文与升级路线

| 优先级 | 方向与参考论文 | 必须把握的核心要素 | 拟定落点 |
| --- | --- | --- | --- |
| P1 | **障碍率引导采样投影**：[BR-MPPI (`arXiv:2506.07325`, 2025)](https://arxiv.org/abs/2506.07325) | 在 rollout 前向步进内沿 ESDF 梯度把撞墙速度投影回 CBF 合规半空间 $h(x_{t+1}) \ge (1-\alpha)h(x_t)$，把窄缝中 60% 被淘汰的噪声轨迹转化为合法贴墙滑行轨迹；投影后仍强制过精确 3D 体素硬检，且只作用于部分候选保留动态急避能力 | `mppi_3d/rollout.rs`, `mppi_3d/seeds.rs` |
| P1 | **纯 Rust 热点加速（ESDF 证书剪枝 + SoA/SIMD 批量 rollout）** | 利用 3D ESDF 的三角不等式下界跳过远离障碍物处的冗余精确位图查询，并对 `eval_range` 消除每步重复三角函数与冷字段随机访问，不改变任何碰撞判定数学定义 | `mppi_3d/rollout.rs`, `esdf_3d.rs` |
| P2 | **盲角遮挡速度约束**（Visibility-Aware / Shadow-Edge Braking） | 仅针对前方参考路径贴近未知体素/强遮挡折角时施加物理制动距离上限速度，开阔走廊零降速（`S3c` 保持 `8.58 s`） | `mppi_3d/mod.rs` |
| P2 | **零回波玻璃视觉-激光融合**：[GlassGuard (`arXiv:2610.02110`, 2026)](https://arxiv.org/abs/2610.02110) / [Depth Prior (`arXiv:2604.18336`, 2026)](https://arxiv.org/abs/2604.18336) | 绝不直接信单目/RGB-D 深度填洞（会污染空走廊自由空间），而是用 2D 玻璃掩码 + 激光门框立柱 3D 锚点做无深度射影校验 + 多视角地面冲突剪枝，把 `S4a/S4c` 零回波玻璃也压到 `0.00 s` 触墙 | `nav_rt` 几何校验模块 + `camera`/`semantic` Profile |
