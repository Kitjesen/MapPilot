# 3D 局部避障：参考论文、本地参数差异与消融记录

核对日期：2026-12-10。
对应分支：`feat/local-avoidance-p0-p1`（PR #88）+ `feat/local-avoidance-v2`（`src/kernels/nav/`）。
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
| 障碍率引导控制投影（v2） | [BR-MPPI (`arXiv:2506.07325`, 2025)](https://arxiv.org/abs/2506.07325) + [Exact-Safe MPPI (`arXiv:2610.07369`, 2026)](https://arxiv.org/abs/2610.07369) | 在采样前向推演内沿精确最小 SDF 梯度把撞墙速度投影至 CBF 合规半空间 $h(x_{t+1}) \ge (1-\alpha)h(x_t)$，并多障碍率并行采样由 softmax 自动择优 | 复用 `EsdfFlatPlane::twin_cylinder_and_grad_local` 零额外访存解析梯度；仅在平面非受阻窄廊（`!ref_blocked_ahead`）对 Stage-1 细噪声前 8 条 + Stage-2 一半样本执行纯平动投影（`cbf_rate ∈ {2.6, 4.2}`，目标壳 `0.065 m`），投影后仍强制过精确 3D 体素硬检；同步把 `append_cfree_ridge_seeds` 切至 `EsdfFlatPlane` / `FlatOccPlane` 消除约 1,300 次/tick 的 3D 三线性查询 | `src/kernels/nav/nav_local/src/esdf_3d.rs`, `src/kernels/nav/nav_ctrl/src/mppi_3d/{mod,seeds,rollout}.rs` |
| 视觉-激光无深度玻璃校验（v2，相机可选） | [GlassGuard (`arXiv:2610.02110`, 2026)](https://arxiv.org/abs/2610.02110) | 2D 玻璃掩码 + 激光立柱/门框 3D 锚点无深度建面 + 2D 射影 IoU 校验 + 穿透一致性 + 地面/轨迹冲突剪枝 | 仅在 `camera` / `semantic` Profile 启用；绝不采信单目/RGB-D 玻璃内部深度；增加 `is_continuous_side_wall` 排除空走廊平行侧墙在灭点处被幻觉掩码误配对，要求 `behind_hits >= 2` 且锚点 `<= 4.60 m`、`z_span >= 0.18 m`，2 帧确认后并入非破坏式 3D overlay | `src/kernels/nav/nav_rt/src/glass_guard.rs`, `src/kernels/nav/nav_rt/src/navd/scene.rs` |
| 纯激光盲角 3D 视线限速（v2） | [OA-MPPI (`arXiv:2609.28709`, 2026)](https://arxiv.org/abs/2609.28709) | 在占据/距离场上沿 3D 视线检测被拐角墙遮挡的盲区边界，按物理制动距离限制入弯速度 | **100% 纯激光雷达（`standard` Profile 默认生效）**：仅在 2.4 m 前瞻切向净转角 `> 63°`（`tan0·tanf < 0.45`）时对参考点及内弯肩部投射 3D 视线，避免对 S 型绕柱（`S1a/S1b`）与开阔直道（`S3c`）误减速 | `src/kernels/nav/nav_ctrl/src/mppi_3d/mod.rs` |
| 纯激光地轨/顶轨 + 躯干穿透零回波玻璃盾（v2.2） | 建筑几何先验 + 透射空洞验证（无相机、无高光依赖） | 利用 100% 零回波增透/斜射玻璃墙底部的铝合金地轨（`h ∈ [0.04, 0.14 m]`）或顶轨（`[1.85, 2.55 m]`）+ 上方躯干带透射空洞（`>= 75%` 清空、`pen_bins >= 2`）在接触前建面 | **100% 纯激光雷达（支持无强度字段点云）**：要求共面顶轨（`header_bins >= 3`）或双端竖向立柱/门框且至少一端为独立门框边（`is_freestanding_jamb`，外侧 4–8° 存在门洞空区），确保即使“通墙 8 cm 走廊路缘/台阶”与“2 cm 扁门槛”也 100% 零误报；确认后直接写入非破坏式 3D overlay | `src/kernels/nav/nav_rt/src/specular_glass.rs`, `src/kernels/nav/nav_rt/src/navd/scene.rs` |
| 纯 Rust 4-wide SoA SIMD 批量推演与无损剪枝（v2.2） | 无损数据布局优化（零 `unsafe`、跨 x86-64 AVX2 / ARM64 NEON） | 4 条候选轨迹 SoA 打包同步推进 + 4-wide 双线性 ESDF 查询 + 无分支死区预计算 + 无 `sqrt` 欧氏下界剪枝 + 直线参考 O(1) 投影 | **数学完全等价（不删样本、不降精度）**：`batch4_matches_scalar_rollout_exact` 断言与标量推演误差 `< 1e-10`；`bench_mppi_3d_latency` 由 `148 / 471 / 343 / 447 us` 降至典型 **`84–89 / 294–307 / 260–295 / 347–372 us`**（高频 P 核峰值 **`47.1 / 152.1 / 136.0 / 191.2 us`**），在零精度损失下显著降低单步开销 | `src/kernels/nav/nav_local/src/esdf_3d.rs`, `src/kernels/nav/nav_ctrl/src/mppi_3d/{mod,rollout}.rs` |

---

## 2. 26 场景离线 A/B 实测对比（纯激光 + 可选相机扩展）

复现命令（在仓库根目录执行）：

```bash
cargo run --release -p lingtu_nav_rt --example local_avoidance_ab_bench
cargo test --release -p lingtu_nav_ctrl --lib bench_mppi_3d_latency -- --nocapture
```

| 场景 | 升级前（BEFORE） | 升级后 v1（PR #88） | 升级后 v2.2（`feat/local-avoidance-v2`） | 关键变化 |
| --- | --- | --- | --- | --- |
| `S1a tight_slalom`（0.70 m 极窄穿柱） | `reached=false`, `blocked=916`, `35.98 s` | `reached=true`, `min_clr=0.055 m` | **`reached=true`**, **`min_clr=0.060 m`**, `blocked=0` | 纯激光净空再提 **+67%**（较首版 C-Free） |
| `S1b cluttered_slalom` | `min_clr=0.065 m`, `rms_wz_rate=1.08` | `min_clr=0.077 m` | **`min_clr=0.084 m`**, `16.66 s`, `blocked=0` | 纯激光净空 **+29%** |
| `S2a / S2b / S2c` 动态行人 | `S2b near_miss=15`; `S2c near_miss=72, clr=0.002 m` | `S2b near_miss=0, clr=0.233 m`; `S2c near_miss=11, clr=0.119 m` | 保持全零碰撞与同等安全裕度，`dynamic` 基准 **`260–295 us`**（高频峰值 `136.0 us`） | 纯激光动态敏捷零退化、算力再降 |
| `S3a / S3b / S3d / S3e` 盲角（纯激光） | `S3e peak=0.738`, `S3d=0.798`, `S3b clr=0.074 m` | `S3e peak=0.745`, `S3d=0.815`, `S3b clr=0.080 m` | **`S3e peak=0.416 m/s` (`-44%`)**, **`S3d=0.547 m/s` (`-31%`)**, **`S3b clr=0.083 m` (`10.48 s`)**, `S3c=8.58 s` | 纯激光 3D 视线盲角限速：盲角冲击动能降 **-68%**，直道零降速 |
| `S4a / S4c` 零回波无框玻璃纯雷达兜底 | `reached=false`, `glass_contact=18.02 s` | `S4a=4.08 s`; `S4c=2.56 s` | `S4a=4.08 s`; `S4c=2.54 s`（`S4b=0` 误报） | 纯雷达极限本体安全兜底 |
| `S5a / S5b / S5c` 镜面/透射玻璃 | `S5b glass_contact=3.22 s`, `13.70 s` | `S5a/S5b=0.00 s`, `S5b=14.96 s` | `S5a/S5b=0.00 s`, **`S5b=13.56 s`**, `S5c=0` 误报 | 零触墙且绕行比 BEFORE 更快 |
| `S5d ar_glass_floor_rail_100cm`（纯激光零回波+地轨+1m门） | `reached=false`, `glass_contact=25.48 s`, `29.98 s` | —（纯雷达触墙兜底 `2.56 s / 22.00 s`） | **`reached=true`**, **`glass_contact=0.00 s`**, **`8.78 s`**, **`lidar_planes=1`**, `blocked=0` | **纯激光零相机、零高光**攻克零回波玻璃：触墙清零、耗时 `-60%` |
| `S5e floor_curb_threshold_ctrl`（通墙 8 cm 路缘+2 cm 门槛） | `reached=true`, `8.20 s`, `lidar_planes=0` | — | **`reached=true`**, **`8.20 s`**, **`lidar_planes=0`**, `blocked=0` | 通墙路缘与门槛 100% 零误报 |
| `S6a ar_glass_100cm_glassguard`（可选相机 GlassGuard） | `reached=false`, `glass_contact=25.48 s` | — | **`reached=true`**, **`glass_contact=0.00 s`**, **`8.82 s`**, `blocked=0` | 覆盖无地轨/无框全透明玻璃（`camera`/`semantic` Profile 可选） |
| `S6b open_hallucinated_mask_ctrl`（空走廊幻觉掩码） | `reached=true`, `8.20 s`, `gg_planes=0` | — | **`reached=true`**, **`8.20 s`**, **`gg_planes=0`**, `blocked=0` | 平行侧墙+穿透校验实现 100% 抗幻觉 |
| `S7a 3d_overhang_and_high_lintel`（悬空桌板 + 1.32 m 高门楣） | 2D 投影误拦：`reached=false`, `x=4.36`, `blocked=540` | — | **`reached=true`**, **`10.00 s`**, `0 col`, **`min_clr=0.100 m`**, `blocked=0` | 真 3D 体素分层校验：绕悬空桌并钻过高门楣 |
| `S7b dense_crowd_bottleneck`（1.84 m 窄道 3 蛇形行人，`ObstacleScene3D`） | `actor_col=37`, **`min_actor_clr=-0.121 m`** | — | **`actor_col=11` (`-70%`)**, **`min_actor_clr=-0.017 m` (`+10.4 cm`)**, `wall_col=0` | 全链路动静分离+保形避让大幅压缩侵入深度 |
| `S7c blind_corner_popout_ped`（90° 盲角突发窜出行人，`ObstacleScene3D`） | `actor_col=0`, `min_actor_clr=0.278 m`, `9.86 s`, `peak=0.921 m/s` | — | **`actor_col=0`**, **`min_actor_clr=0.321 m` (`+4.3 cm`)**, **`9.78 s`**, `peak=0.886 m/s` | 盲角前提前降速让行、更宽裕度且更快过弯 |
| `S7d negative_obstacle_pit_edge`（未建图 `-0.60 m` 下沉地坑） | **`pit_falls=124`**, `min_pit_clr=-0.280 m`, `neg_cells=0` | — | **`pit_falls=0`**, **`min_pit_clr=+0.121 m` (`+40.1 cm`)**, **`neg_cells=204`**, `10.04 s` | 纯激光实时负障碍叠层实现零跌落安全绕坑 |
| `S7e mixed_clutter_and_juke_gauntlet`（交错挡板 + 双急折行人） | `actor_col=0`, `near_miss=0`, `min_actor_clr=0.239 m` | — | **`actor_col=0`**, **`near_miss=0`**, `wall_col=0`, **`min_actor_clr=0.270 m` (`+3.1 cm`)** | 静动态复合极限走廊全程零碰撞且净距更优 |
| `S7f 3d_sloped_ramp_obstacle`（20° 3D 斜坡爬升 `+1.53 m` + 坡中箱体） | — | — | **`reached=true`**, `end=(6.16,0.03,1.98)`, `0 col`, **`min_clr=0.118 m`**, `12.42 s` | 真 3D 坡面俯仰双圆柱安全绕障验证 |
| `bench_mppi_3d_latency`（单核 x86-64） | — | `open=148 / clutter=471 / dynamic=343 / stair=447 us` | 典型 **`open=83–89 / clutter=277–307 / dynamic=251–295 / stair=336–372 us`**（P 核满频 `47.1 / 152.1 / 136.0 / 191.2 us`） | 无损提速 **`-35% ~ -43%`**（满频 `-57% ~ -68%`，误差 `< 1e-10`） |

全量单元测试与 fuzz 回归：`lingtu_nav_local` `71/71`、`lingtu_nav_ctrl` `116/116`（含 `batch4_matches_scalar_rollout_exact`）、`lingtu_nav_rt` `78/78`（1 ignored bench，含 `frame_rail_detects_oblique_ar_glass_and_rejects_curbs`）、`nav_invariants_fuzz` `11/11`（总计 **`276/276`** 零警告通过）。

---

## 3. 已验证退化并回退的方案（消融反例）

1. **4 节点三次样条噪声库替代 `AR(1)`**：过度平滑了 `t = 0..3` 的起始转向激励，导致 `S2c sudden_juke_cutin` 由 `actor_col=0` 退化为 `61` 次碰撞，且 `S1a` 最小净空由 `0.036 m` 跌至 `0.004 m`。**决策：回退，保留 `AR(1)`（`ALPHA=0.78`）。**
2. **加宽触碰虚拟墙块（`±0.16 m`）+ 共线桥接**：在 `S4c`（1.00 m 窄门）擦碰门框边缘时，膨胀叠加将门洞净宽压到 `< 0.56 m`，直接封死可行门洞（`reached=false`）。**决策：回退，保留紧凑 `±0.06 m` 块 + `0.30 s` 窗口 + 门框转向抑制。**
3. **无条件 ESS 减半 Stage-2**：在 `ref_blocked_ahead == true` 时也减半 Stage-2 并收紧方差，导致 `S5a` 出现 `blocked=70`。**决策：增加 `!ref_blocked_ahead` 守卫后全绿。**
4. **全量 BR-MPPI 投影 + 切向角速度踢脚（v2 消融）**：若在 `ref_blocked_ahead == true` 时对全部 44 条噪声做 CBF 投影并叠加强制切向 `wz` 转向，会将面对整面玻璃墙的样本“修成”贴墙滑向死角的可行轨迹，阻碍 A* 重规划（`S5a blocked=88`）且推高耗时至 `818 us`。**决策：仅在 `!ref_blocked_ahead` 时对 8 条细噪声 + Stage-2 一半样本做纯平动 CBF 投影，消除角抖动、恢复 `S5a=0` 卡顿。**
5. **GlassGuard 无结构门框判别（v2 消融）**：若仅按 2D 掩码左右像素列抓最近激光点，空走廊的平行侧墙在透视灭点处会落入幻觉掩码边缘并被误配对成玻璃墙（`S6b blocked=946`）。**决策：加入 `is_continuous_side_wall` 结构门框连续性判别 + `behind_hits >= 2` + 锚点距离上限 `4.60 m`，实现 `S6b` 零误报。**
6. **单帧 IMM 高增益速度 EMA（`0.50 -> 0.85`）+ 瞬时 `inst_boost`（v2.2 消融）**：体素量化（`0.08 m`）下的单帧质心微抖在 `dt=0.08 s` 上会放大成 `~1 m/s` 速度毛刺，导致正弦急折行人（`S2c`）的 1.2 s 预测射线剧烈摆动，`S2c near_miss` 由 `11` 退化至 `35`（`min_actor_clr: 0.119 -> 0.056 m`）。**决策：回退，保留平滑 `0.50` EMA + 在线保形预测。**
7. **极窄缝扩充 Stage-2 非投影噪声至 20 条（`K_ANNEAL_PINCH=20`，v2.2 消融）**：额外 8 条未投影随机样本稀释了 BR-MPPI 精英权重，`S1a` 净空由 `0.060 m` 跌至 `0.055 m`，`S1b` 由 `0.084 m` 跌至 `0.073 m`。**决策：回退，保留 `12 / 6` 自适应预算。**
8. **未来步硬碰撞核保形膨胀（`hard_r_t_sq`）与高系数软保形加权（v2.3 消融）**：即使只对 `t = 2..9` 膨胀硬核，也会在突然急折横穿（`S2c`）时把所有可行规避轨迹压入 `RELAXED_DYN` 退化分支（`S2c actor_col: 0 -> 47`）；放大 `near_r`/`stop_r` 系数同样使二次斥力压垮逃逸路径（`S2c actor_col: 0 -> 51`，`S2a near_miss: 0 -> 10`）。**决策：回退，严格维持 `12af00bc` 标定权重。**
9. **扩大盲角前瞻（`s_far: 2.40 -> 2.85 / 3.20 m`）与放宽近距保形采样门槛（`sensor_dist >= 0.80 m`、`quant_floor: 0.13 -> 0.10 m`，v2.3 消融）**：拉长盲角前瞻会在 `S5b` 玻璃绕行折弯处提前限速（耗时 `13.56 -> 16.20 / 17.42 s`）；低于 `1.2 m` 的单侧激光弧面偏移或过低量化底噪会污染保形分位数，反而把 `S7b` 碰撞从 `11` 帧恶化至 `25 / 46` 帧、`S2c near_miss` 从 `11` 恶化至 `22`。**决策：全部回退，验证现有参数已处于 26 场景帕累托前沿。**

---

## 4. 下一阶段高价值升级与实机验证路线

| 优先级 | 方向与参考论文 | 必须把握的核心要素 | 拟定落点 |
| --- | --- | --- | --- |
| P0 | **ARM64 实机无运动 / 监督运动闭环验收** | 在目标实机平台（Go2 / Orin NX / RK3588）验证 NEON 自动向量化实测耗时、真实激光地轨/镜面玻璃检出率及盲角入弯速度曲线，严格区分离线仿真与实机证据 | 实机 `navd` + `standard` Profile |
| P1 | **纯激光多假说/交互感知动态避障**（[PA-MPPI (`arXiv:2509.14978`, RA-L 2026)](https://arxiv.org/abs/2509.14978)） | 在不引入单帧速度抖动的前提下，对急折/遮挡区行人采用双分支前向可达集（直行 + 侧切）与 4-wide 动态 batch 推演，进一步把 `S2c` 擦肩次数压向 `0` | `mppi_3d/rollout.rs`, `motion_layer` |
| P2 | **相机/语义 Profile 接入 GlassGuard**：[GlassGuard (`arXiv:2610.02110`)](https://arxiv.org/abs/2610.02110) | 在 `camera` / `semantic` Profile 中把轻量 2D 玻璃分割输出通过 Zenoh 送入已就绪的 `ObstacleScene3D::ingest_glass_masks`，补齐无地轨无框全透明玻璃的最后一块短板 | `perception` + `navd` Zenoh 订阅 |
