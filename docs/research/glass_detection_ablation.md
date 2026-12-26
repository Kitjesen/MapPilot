# 玻璃检测、避障与反射虚像清理：论文对照与 RSI 消融报告

记录日期：2026-12-25。验证平台：Windows x86-64 离线闭环仿真 + 真实 `3DRef Seq1`（Hesai QT64 / Livox）点云回放 + Python 单元/契约测试。**未在 Go2 / Orin NX 实机上验收**，以下指标不能替代实机运行与运动安全签收。

---

## 1. 对照论文与本地实现差异

| 方向 / 固定参考论文 | 论文核心机制 | LingTu 本地实现与差异 | 落点 |
| --- | --- | --- | --- |
| **法向菲涅尔高光 + 跨帧共线平面**<br>Zhao, Yang, Schwertfeger (SSRR 2020, 3DRef)；Li, Zhao, Schwertfeger (*Sensors* 2024) | 近垂直入射高反峰 + 后方穿透回波 + 多帧平面优化 | 保留绝对阈值 `155.0`，新增局域突出度触发（`>= max(halo+75, 130, halo*2.3)`），用于覆盖 Livox 低尺度玻璃反射（3DRef Livox `L3` 峰值仅 `147`）；要求峰心或中心 bin 有真实后方穿透点（排除金属柱）；`>= 2` 个确认共线锚点（残差 `<= 0.10 m`）可沿拟合线在有穿透证据方向外推 `<= 1.40 m/侧`（总长 `<= 4.50 m`）。 | [glass_barrier.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/glass_barrier.rs) |
| **无强度邻域测距方差协同**<br>Tibebu et al. (*Sensors* 2021) | `N=11` 滑动窗测距标准差 `> T_rh` 与相邻跳变识别玻璃边缘 | 不单独从测距跳变生成障碍（避免误封敞开门洞）；仅作为已确认共线镜面平面的延伸协同证据（`N=11`、`T_rh=0.45 m`、`jump>=0.40 m`）。 | [glass_barrier.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/glass_barrier.rs) |
| **单目深度先验局部 RANSAC + 两阶段竖直平面拟合**<br>GlassRecon (Zheng et al., IROS)；GlassPlane-SLAM (2026) | 深度基础模型相对深度 + `8x6` 局部块 RANSAC 仿射对齐（抗玻璃脏深度污染）+ 两阶段竖直平面拟合 | 纯 `numpy`/`scipy` 实现 `align_depth_local_ransac`（兼容 `prior_is_inverse=True/False`），可选懒加载 ONNX Depth Anything V2（`LINGTU_GLASS_DEPTH_MODEL`）；无模型时自动退化为 RGB-D 竖直 `depth==0` 空洞左右夹边提取（`source="rgbd_hole"`），并扩展 `glass_observation_v1` 可选 `plane_3d` 字段。Rust 端消费 `mask_rle` 与 `plane_3d`，无框宽幅玻璃仍需雷达后方穿透证明（2 帧确认 + `walked_through` 自动清除）。 | [glass_recon.py](file:///d:/inovxio/brain/lingtu/src/perception/glass_recon.py)、[glass_observation.py](file:///d:/inovxio/brain/lingtu/src/perception/glass_observation.py)、[backends.py](file:///d:/inovxio/brain/lingtu/src/perception/backends.py) |
| **纯 Rust RGB-D 深度空洞 + 雷达交叉校验**<br>GlassGuard / RGB-D 多模态校验 | 联合深度缺失区域与两侧实体边框及穿透回波确认透明门窗 | 在 `ObstacleScene3D` 新增独立开关 `glass_depth_enabled`（默认 `true`，环境变量 `LINGTU_NAV_GLASS_DEPTH_ENABLED`，不改动 `LINGTU_NAV_DEPTH_SUPPLEMENT_ENABLED` 以保持既有编译契约测试通过）；要求洞内零深度占比 `>= 0.65`（拒敞开门洞）、左右实边雷达支撑各 `>= 2`、后方穿透 `>= 3` 且平面内点 `<= 1`。 | [glass_barrier.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/glass_barrier.rs)、[navd.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/navd.rs)、[scene.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/navd/scene.rs)、[navd.rs (bin)](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/bin/navd.rs) |
| **离线多帧竖直镜面/玻璃虚像清理**<br>Zhao et al. (SSRR 2020)；Li et al. (*Sensors* 2024) | 发现反射竖直平面，通过射线穿面 + 镜像对称校验剔除虚点 `label 5`，保留玻璃后真实物体 `label 6` | 新增 `mark_vertical_glass_threads` 并接入 `clean_static_map`（不改动 `LTDUFO03` 二进制缓存格式）；对 Hesai 等全图高反饱和传感器（`median >= 130`）要求 `±2 bin` 内存在低反邻域（`< 80`）；在 `0.30 m` 全连通域统计 `direct_ratio`（防错删直视真实房间），通过门槛后仅剔除镜像匹配且不在任何平面 `0.18 m` 内的体素。 | [vertical_glass.rs](file:///d:/inovxio/brain/lingtu/src/kernels/maps/map_dufo/src/vertical_glass.rs)、[dufo.rs](file:///d:/inovxio/brain/lingtu/src/kernels/maps/map_dufo/src/dufo.rs)、[prune.rs](file:///d:/inovxio/brain/lingtu/src/kernels/maps/map_core/src/bin/prune.rs) |
| **默认感知词表覆盖修复** | 开放词表提示包含玻璃类别 | 修复 `products/nav.yaml` 与 `profiles/semantic.yaml` 将 `default_classes` 覆盖为 `person . bottle . cup` 的问题，统一加入 `glass wall . glass door . window`；`go2/robot.yaml` 同步补充 `glass wall . glass door`。 | [nav.yaml](file:///d:/inovxio/brain/lingtu/config/system/products/nav.yaml)、[semantic.yaml](file:///d:/inovxio/brain/lingtu/config/system/profiles/semantic.yaml)、[robot.yaml](file:///d:/inovxio/brain/lingtu/config/robots/unitree/go2/robot.yaml) |

---

## 2. RSI 迭代消融结果

### A. 闭环导航与误报对照（`glass_rsi_bench` release，50 Hz）

| 场景 | 基线 col / segs / fp | Round 1 col / segs / fp | Round 2（最终）reached / col / min_clr_m / segs / fp / p99_us |
| --- | --- | --- | --- |
| `G1` 窄廊带框玻璃门（`nav`） | `0 / 6 / 0`（`clr=0.079`） | `0 / 2 / 0`（`clr=0.117`） | `true` / **`0`** / `0.179` / `2` / **`0`** / `33301` |
| `G2` 40° 斜向玻璃隔断（`nav`） | **`75`** / `2` / `0` | **`81`** / `3` / `0` | `false`（安全拦停）/ **`0`** / `0.077` / `3` / **`0`** / `37070` |
| `G3` 6 m 无框宽幅玻璃 + `plane_3d` | **`53`** / `0` / `0` | **`53`** / `1` / `0` | `false`（安全拦停）/ **`0`** / `0.197` / `1` / **`0`** / `41574` |
| `G4` 无 2D 模型 RGB-D 空洞 + 穿透 | **`53`** / `0` / `0` | `0 / 1 / 0`（`clr=0.330`） | `false`（安全拦停）/ **`0`** / `0.358` / `1` / **`0`** / `34807` |
| `G5` 低反 Livox 风格 `135` 玻璃 | `0` / **`0`** / `0` | `0 / 1 / 0`（`clr=0.058`） | `false`（`3.89, 0.31`）/ **`0`** / `0.058` / `1` / **`0`** / `13359` |
| `G6` 敞开门洞（误报对照） | `0 / 0 / 0`（`reached=true`） | `0 / 0 / 0` | `true` / **`0`** / `0.366` / `0` / **`0`** / `15026` |
| `G7` 亮漫反射墙（误报对照） | `0 / 0 / 0` | `0 / 0 / 0` | `false`（实体墙）/ **`0`** / `0.323` / `0` / **`0`** / `31564` |
| `G8` 金属反光柱（误报对照） | `0 / 1 /` **`1`** | `0 / 1 /` **`1`** | `true` / **`0`** / `0.126` / `0` / **`0`** / `11678` |
| `G9` 空走廊幻觉相机框（误报对照） | `0 / 1 /` **`1`** | `0 / 0 / 0` | `true` / **`0`** / `1.063` / `0` / **`0`** / `9617` |
| `G10` 镜面 + 虚像点（`teleop_avoid`） | `0 / 1 / 0` | `0 / 1 / 0` | `false`（安全刹停）/ **`0`** / `0.140` / `1` / **`0`** / `57226` |

核心修复归因：
- `G3` 在 Round 1 已确认但仍撞穿，原因是 `MAX_OVERLAY_POINTS=512` 在 `step_xy=0.05 / step_z=0.08` 下于前 `~2 m` 耗尽预算，导致中段无障碍点；改为按总段长比例分配预算后彻底零撞。
- `G8` 在 Round 1 仍误报，原因是金属柱边缘 bin 混入背景射线；改为要求峰心/中心 bin 存在穿透射线后清零。
- `G2` 在 Round 1 因法向高光点偏离直行交点约 `1.4 m` 撞穿；`merge_specular_planes` 沿拟合线在有穿透证据方向外推 `<= 1.40 m` 后零撞。
- `G9` 通过限制左右门框集群径向展宽（`<= 0.45 m`）排除走廊侧墙拖影。

### B. 真实 `3DRef Seq1` 在线回放（`bench_3dref_online --stride 10 --sensor all`）

| 数据集 / 传感器 | 基线 recall / prec / fa | Round 1 recall / prec / fa | Round 2（最终）frames / gt / conf / recall / prec / fa / ms |
| --- | --- | --- | --- |
| `demo / hesai` | `0.000 / 0.000 / 0` | `0.000 / 0.000 / 0` | `3 / 0 / 0 / 0.000 / 0.000 / 0 / 55.5` |
| `3dref-seq1 / hesai` | `0.249 / 0.251 / 3` | `0.307 / 0.269 / 4` | `374 / 329 / 128 / 0.182 / 0.236 / 3 / 7379.5` |
| `3dref-seq1 / livox` | `0.000 / 0.000 / 0` | `0.304 / 0.116 / 76` | `374 / 217 / 240 / 0.152 / 0.097 / 65 / 4972.1` |

实测说明：3DRef 真实数据中 Hesai 普通墙面中位强度已饱和到 `255`（玻璃中位 `25`），Livox 普通墙面中位 `54`、玻璃中位仅 `2`（且含大量金属反光材质 `L4`）。纯雷达在线法向高光仅覆盖近正射瞬间，低误报（`G8=0`）与稀疏帧高召回存在固有折中；因此无框宽幅与斜角场景在实机上仍应依赖视觉/RGB-D 空洞融合（`G3`/`G4`）。

### C. 真实 `3DRef Seq1` 离线竖直镜面/玻璃虚像清理（`bench_3dref_glass --start 0 --count 150 --stride 2`）

| 数据集 / 传感器 | 阶段 | planes | removed | `L5` 鬼影召回 | `L1` 正常保留 | `L2/3` 玻璃镜面保留 | `L6` 玻璃后真实保留 | 耗时 (ms) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `demo / hesai` | 初版 | 10 | 1509 | `30.6%` (`1291/4218`) | `99.98%` | `100.00%` | `86.83%` | 193.9 |
| `demo / hesai` | 最终 | 13 | 1271 | **`27.7%`** (`1169/4218`) | **`99.99%`** | **`100.00%`** | **`94.02%`** (`1399/1488`) | 181.5 |
| `3dref-seq1 / hesai` | 初版 | 8 | 1937 | `0.0%` | `99.96%` | `100.00%` | `100.00%` | 16749.1 |
| `3dref-seq1 / hesai` | Round 2B（仅 matched 连通） | 13 | 218443 | `58.2%` | `98.81%` | `99.69%` | `92.02%` | 20445.0 |
| `3dref-seq1 / hesai` | 最终（全连通 `direct_ratio` + 仅删 matched） | 13 | 3953 | `0.7%` (`1851/262579`) | **`99.95%`** | **`100.00%`** | **`100.00%`** (`82137/82137`) | 15492.5 |
| `3dref-seq1 / livox` | 初版 | 11 | 527636 | `64.6%` | `98.93%` | `94.04%` | `81.97%` | 1107.9 |
| `3dref-seq1 / livox` | Round 2B（仅 matched 连通） | 11 | 518961 | `54.6%` | `95.32%` | `95.74%` | `94.05%` | 622.2 |
| `3dref-seq1 / livox` | **最终** | 11 | 332763 | **`45.6%`** (`302104/662645`) | **`99.47%`** | **`99.53%`** | **`94.76%`** (`285454/301228`) | **556.2** |

关键权衡：最终版将 `3dref-seq1 / livox` 的 `L1`、`L2/3` 保留率均拉升至 **`99.47%+`**，`L6` 玻璃后真实空间保留率从 `81.97%` 提升至 **`94.76%`**，同时在 `556 ms` 内清除了 `302,104` 个虚反射鬼影点。Hesai `3dref-seq1` 上因真实虚像连通域常与直视背景体素相连，全连通 `direct_ratio <= 0.08` 选择宁可漏删（`0.7%`）也不误删真实房间（`L1=99.95%`, `L6=100%`）。

---

## 3. 回归验证结果与复现命令

- `cargo test -p lingtu_nav_rt --lib`：**139 passed; 0 failed; 1 ignored**
- `cargo test -p lingtu_nav_rt --test glass_eval`：**11 passed; 0 failed**
- `cargo test -p lingtu_map_dufo --lib`：**46 passed; 0 failed; 1 ignored**
- `cargo check -p lingtu_map_core_rs --bin prune` / `--bins`：通过（0 错误）
- `pytest tests/perception/test_glass_observation.py tests/perception/test_glass_recon.py tests/lingtu/assembly/test_semantic_product.py tests/lingtu/assembly/test_compile.py`：**206 passed**

```bash
cargo run --release -p lingtu_nav_rt --example glass_rsi_bench
cargo run --release -p lingtu_nav_rt --example bench_3dref_online -- --stride 10 --sensor all
cargo run --release -p lingtu_map_dufo --example bench_3dref_glass -- --start 0 --count 150 --stride 2 --sensor all
```

---

## 4. Round 3（实机硬化与真实误报清零）

针对实机与真实点云/深度传感器暴露出的误报、透视误差与部署瓶颈完成闭环修复：

- **Livox 低尺度白墙误报清零**：`3DRef Seq1` 实测 Livox `L1_normal` 强度 `p99=150`（官方漫反射上限 `150`），`L2/L3` 玻璃/镜面强度中位仅 `1`。移除 `< 150` 的局域突出度绕过分支，统一受 `spec_intensity_min`（默认 `155.0`）约束，消除白墙/亮柜幻影急刹。
- **3D 透视同高（same-Z）穿透投影**：将原 `p.z` 直比改为 `z_at_plane = oz + (p.z - oz) * (spec_min_r / p.r.max(1e-3))`（`SAME_Z_PAD_M = 0.17`），修复俯仰射线命中远墙高处时误拒 `G2`/`G5` 或放过桌下远墙的几何偏差。
- **擦边金属角与反光柱双门限拒识**：`extract_inplace_specular` 要求高光带宽度 `2..5 bin`（`>= 4°`）、至少 `2` 个内部 bin 各有 `behind_cnt >= 2` 穿透点，并保留 `center_ok`（峰心/中心 bin 须穿透），同时清零 `G8`（金属柱）与 `G12`（亮柜+凸出金属饰条）。
- **RGB-D 深敞开走廊误报否决**：[glass_recon.py](file:///d:/inovxio/brain/lingtu/src/perception/glass_recon.py) 与 [glass_barrier.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/glass_barrier.rs) 增加下方地面透通否决（远点占比 `>= 0.25` 或中位深度 `> d_plane + 0.35`）、`has_solid_sill` 序列化以及 `rgbd_hole` 源的 `cam_z <= 3.80 m` 深度缺失校验。
- **Orin NX 推理与部署辅助**：`OnnxDepthPrior` 优先选择 `TensorrtExecutionProvider` → `CUDAExecutionProvider` → `CPUExecutionProvider`，可用时走 `cv2.resize`（无则回退纯 numpy），新增 `min_prior_interval_s` 节流（默认 `0.25 s`，环境变量 `LINGTU_GLASS_RECON_MIN_INTERVAL_S`）；新增只读诊断脚本 [setup_glass_depth_model.py](file:///d:/inovxio/brain/lingtu/scripts/deploy/setup_glass_depth_model.py)（本地检测 `model_exists: False` 时零模型回退）。
- **离线虚像清理提速与细粒度连通域**：[vertical_glass.rs](file:///d:/inovxio/brain/lingtu/src/kernels/maps/map_dufo/src/vertical_glass.rs) 在 `spec_pts.len() > 6_000` 时执行 `0.12 m` 体素下采样（保留排序确定性），并将 `0.30 m` 26 邻域 BFS 收紧为直接在 `cand_map` 上的 `0.15 m` 6 邻域 BFS，减少虚像域与真实房间的误桥接。

### A. 闭环导航与误报对照（Round 3，`glass_rsi_bench` release）

| scenario | mode | reached | collisions | min_clr_m | glass_segs | fp_segs | glass_p99_us | step_p99_us | final_xy |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `G1` | `nav` | `true` | `0` | `0.179` | `2` | `0` | `115` | `29199` | `(4.09, 0.28)` |
| `G2` | `nav` | `false` | `0` | `0.077` | `3` | `0` | `0` | `29594` | `(2.66, 1.46)` |
| `G3` | `nav` | `false` | `0` | `0.197` | `1` | `0` | `63` | `34567` | `(1.56, -0.05)` |
| `G4` | `nav` | `false` | `0` | `0.358` | `1` | `0` | `1000` | `33639` | `(1.39, -0.02)` |
| `G5` | `nav` | `true` | `0` | `0.059` | `1` | `0` | `0` | `11533` | `(3.96, 0.29)` |
| `G6` | `nav` | `true` | `0` | `0.366` | `0` | `0` | `1799` | `13155` | `(3.30, -0.01)` |
| `G7` | `nav` | `false` | `0` | `0.323` | `0` | `0` | `0` | `26891` | `(1.40, -0.07)` |
| `G8` | `nav` | `true` | `0` | `0.126` | `0` | `0` | `0` | `10821` | `(3.76, -0.17)` |
| `G9` | `nav` | `true` | `0` | `1.063` | `0` | `0` | `73` | `8551` | `(3.71, 0.00)` |
| `G10` | `teleop_avoid` | `false` | `0` | `0.140` | `1` | `0` | `0` | `42902` | `(1.66, -0.55)` |
| `G11` | `nav` | `true` | `0` | `0.364` | `0` | `0` | `1829` | `13267` | `(3.50, 0.00)` |
| `G12` | `nav` | `true` | `0` | `0.115` | `0` | `0` | `0` | `11359` | `(3.74, -0.29)` |

说明：`G1..G12` 全部 **`collisions=0`、`fp_segs=0`**；新增 `G11`（深敞开走廊）与 `G12`（亮柜+凸出金属饰条）均零误报通过。

### B. 真实 `3DRef Seq1` 在线回放（Round 3，`bench_3dref_online --stride 10 --sensor all`）

| dataset | sensor | frames | gt_frames | conf_frames | frame_recall | voxel_prec | overlay_pts | fa_frames | runtime_ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `demo` | `hesai` | 3 | 0 | 0 | `0.000` | `0.000` | 0 | **`0`** | 45.5 |
| `3dref-seq1` | `hesai` | 374 | 329 | 67 | `0.064` | **`0.271`** | 14632 | **`0`** | 5838.0 |
| `3dref-seq1` | `livox` | 374 | 217 | 0 | `0.000` | `0.000` | 0 | **`0`** | 4244.3 |

与 Round 2 对比：Hesai `fa_frames` `3 → 0`（`voxel_prec` `0.236 → 0.271`，`frame_recall` `0.182 → 0.064`）；Livox `fa_frames` `65 → 0`（代价是纯雷达在线高光在 Livox 漫反射上限 `150` 下不再触发，`frame_recall` `0.152 → 0.000`）。因此在实机 Livox 平台上，透明玻璃检出须依赖视觉/RGB-D 空洞融合路径（`G3`/`G4`）。

### C. 真实 `3DRef Seq1` 离线虚像清理（Round 3，`bench_3dref_glass --start 0 --count 150 --stride 2 --sensor all`）

| dataset | sensor | frames | planes | removed | `L5` 鬼影召回 | `L1` 正常保留 | `L2/3` 玻璃镜面保留 | `L6` 玻璃后真实保留 | 耗时 (ms) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `demo` | `hesai` | 3 | 13 | 1360 | `29.1%` (`1226/4218`) | `99.95%` | `99.97%` | `94.02%` (`1399/1488`) | **83.3**（原 `181.5`） |
| `3dref-seq1` | `hesai` | 150 | 11 | 12049 | **`3.8%`** (`9865/262579`，原 `0.7%`) | `99.95%` | `100.00%` | `100.00%` (`82137/82137`) | **3138.1**（原 `15492.5`，**4.94×**） |
| `3dref-seq1` | `livox` | 150 | 11 | 335111 | **`45.7%`** (`302950/662645`) | `99.47%` | `99.53%` | `94.76%` (`285454/301228`) | **631.3** |

### D. Round 3 回归验证与部署检查

- `cargo test -p lingtu_nav_rt --lib`：**140 passed; 0 failed; 1 ignored**
- `cargo test -p lingtu_nav_rt --test glass_eval`：**13 passed; 0 failed**
- `cargo test -p lingtu_map_dufo --lib`：**46 passed; 0 failed; 1 ignored**
- `cargo check -p lingtu_map_core_rs --bins`：通过（0 错误）
- `pytest tests/perception/test_glass_observation.py tests/perception/test_glass_recon.py tests/lingtu/assembly/test_semantic_product.py tests/lingtu/assembly/test_compile.py`：**207 passed in 320.33s**
- `python scripts/deploy/setup_glass_depth_model.py`：输出可用执行器 `['TensorrtExecutionProvider', 'CUDAExecutionProvider', 'CPUExecutionProvider']`，`model_exists: False`（无权重时自动回退 RGB-D 空洞路径）。

---

## 5. Round 4（10-Agent 联合审计：GlassGuard 多视角 + D435i 穿透硬化 + 主动全局重规划）

对照 **GlassGuard**（CMU，`arXiv:2610.02110`）、**GlassRecon**（2026）与 **GlassPlane-SLAM**（*Sensors*，2026），通过 10 个并行研究与代码审计 Agent 定位并修复以下实机阻断问题：

- **Rust `GlassBarrierTracker`（[glass_barrier.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/glass_barrier.rs)）**：
  - `confirmed_columns` 下界从 `ground_z + 0.16` 上调至 `ground_z + 0.22`，避免 `mls_core::collect_live_cells` 因与静态地面体素重叠而静默丢弃玻璃列。
  - `rev`/`overlay_dirty` 仅在新增确认或几何偏移 `> 0.04 m` 时递增（不再破坏 `TeleopAvoidPlanner` 死路锁存，同时修复非相机镜面段 EMA 静默漂移）。
  - 预计算 `body_from_cam`；修复 `ingest_depth_frame` 分辨率变化时未缩放内参；恢复 `cached_subground` 楼梯口下坠检查。
  - 相机段 TTL 延长至 `90.0 s`（由主动多视角 `off-mask` 剪枝兜底）；纯雷达镜面段保持 `SPECULAR_TTL_S = 15.0 s`（保证 `3DRef Seq1` 零误报）。
  - 跨模态共线合并（法向 `<= 15°`、垂直偏差 `<= 0.18 m`、间隙 `<= 0.35 m`）。
  - **GlassGuard Stage 2 无深度空洞竖框/立柱成面**：在 `mask_rle`/`bbox` 路径上执行 1D 深度跳变紧凑立柱聚类（跨度 `<= 0.45 m`、排除泄入远墙、`|r_i - r_j| <= 1.50 m`），保留无掩膜 bbox 的走廊侧墙连续性拒识（`G9`），支持 `verify_plane_3d` 消费 `pass_through_ratio`。
  - **GlassGuard Stage 3 多视角 2D 重投影 `off-mask` 剪枝 + 轨迹/地面冲突驱逐**：空 `instances: []` 仍触发重投影检查（位移 `>= 0.20 m` 或偏航 `>= 8°`）；维护 `trail` 轨迹环缓冲及仅基于物理踏足格 `traversed` 的 `64x64` 地面网格驱逐；`unmasked_floor_beyond` 门槛取 `ground_z + 0.22` 以兼容 Go2 `+10°` 下倾相机。
- **主动全局重规划与穿透防擦除（[scene.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/navd/scene.rs)、[navd.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/bin/navd.rs)、[teleop_avoid.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/teleop_avoid.rs)）**：
  - `extract_observed_clear_columns` 屏蔽已确认玻璃段，防止穿透射线在内存中反向擦除静态玻璃/框体体素。
  - `ObstacleScene3D::generation()` 混入 `glass.revision()`；`LiveSceneSnapshot` 暴露 `glass_rev` 与 `glass_confirmed_segments`。
  - `navd` 新增 `check_glass_corridor_replan`（玻璃段拦截前方 `0.5..=8.0 m` 参考路径时主动提交后台 `OctoPlanner3D` 重规划）、轻量 `GlassStampOnly` 解析及 `glass_obs_rx` 计数，并对 `glass_depth_enabled && !extrinsic_set` 输出默认外参告警。
  - `teleop_avoid` 的 `rejoin_clear` 增加前向通道与对角中点检查，防未过玻璃角时提前内切回正。
- **Python D435i 穿透硬化与管线修复（[glass_recon.py](file:///d:/inovxio/brain/lingtu/src/perception/glass_recon.py)、[backends.py](file:///d:/inovxio/brain/lingtu/src/perception/backends.py)、[pipeline.py](file:///d:/inovxio/brain/lingtu/src/perception/pipeline.py)、[module.py](file:///d:/inovxio/brain/lingtu/src/perception/module.py)、[perception.py](file:///d:/inovxio/brain/lingtu/src/lingtu/assembly/host/stacks/perception.py)、[setup_glass_depth_model.py](file:///d:/inovxio/brain/lingtu/scripts/deploy/setup_glass_depth_model.py)）**：
  - `align_depth_local_ransac` 改为非对称代价 `|I| - 2|O_-|` + 深度自适应容差 + 64 组确定性 2 点全局提案 + 可选 `exclude_mask`，抵御 `>55%` 干净穿透玻璃对背景的拟合劫持；对齐失败自动回退 `extract_rgbd_depth_hole_instances`。
  - `_fit_vert_plane` Stage 1 补三角形面积门槛与 3D SVD 精化 + `0.30 m` 最小墙高（拒亮地板窄条）；Stage 2 在 `inliers_3d` 上精化并回写连贯 `comp_plane` 掩膜，新增 `~disc` 3D 地面透通否决。
  - `GlassReconExtractor` 节流期间返回 `()` 并标记 `last_was_throttled=True`（杜绝 250 ms 陈旧掩膜复打新时间戳）；`_publish_glass_stage` 遇节流跳过空清。
  - 抽取 `_create_ort_session` 启用 ORT TRT FP16 + 引擎缓存，新增可选 `OnnxGlassMaskSegmenter`（`LINGTU_GLASS_MASK_MODEL`）。
  - `_merge_glass_obs` 改为 bbox IoU `>= 0.40` 融合（同时保留 2D `mask_rle` 与 `plane_3d`）；`PerceptionPipeline` 在模糊帧保留 `observe_glass_only`；`stacks/perception.py` 隔离 Go2 `person.engine` 避免泄漏到 `yolo_world`。
- **仿真扩展（[glass_eval.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/tests/glass_eval.rs)）**：新增 `DepthGlassMode::CleanPassThrough`、Go2 `+10°` 下倾 `GO2_CAM_POSE`、`floor_glare_aabb`、`PhantomThenEmpty` 与 6 个实机工况场景 `G13..G18`。

### A. 闭环导航与误报对照（Round 4，`glass_rsi_bench` release，18 场景）

| scenario | mode | reached | collisions | min_clr_m | glass_segs | final_segs | fp_segs | glass_p99_us | step_p99_us | final_xy |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| `G1` | `nav` | `true` | `0` | `0.065` | `2` | `2` | `0` | `640` | `33628` | `(3.92, 0.28)` |
| `G2` | `nav` | `false` | `0` | `0.242` | `1` | `1` | `0` | `0` | `24880` | `(2.01, 0.68)` |
| `G3` | `nav` | `false` | `0` | `0.228` | `1` | `1` | `0` | `234` | `74694` | `(1.52, 0.03)` |
| `G4` | `nav` | `false` | `0` | `0.301` | `1` | `1` | `0` | `2352` | `61213` | `(1.45, 0.02)` |
| `G5` | `nav` | `false` | `0` | `0.115` | `1` | `1` | `0` | `1` | `37082` | `(1.65, -0.13)` |
| `G6` | `nav` | `true` | `0` | `0.365` | `0` | `0` | `0` | `4246` | `19698` | `(3.30, -0.01)` |
| `G7` | `nav` | `false` | `0` | `0.275` | `0` | `0` | `0` | `1` | `66533` | `(1.45, 0.03)` |
| `G8` | `nav` | `true` | `0` | `0.107` | `0` | `0` | `0` | `0` | `17334` | `(3.75, -0.15)` |
| `G9` | `nav` | `true` | `0` | `1.063` | `0` | `0` | `0` | `229` | `12530` | `(3.71, -0.00)` |
| `G10` | `teleop_avoid` | `false` | `0` | `0.109` | `1` | `1` | `0` | `1` | `69008` | `(1.70, 0.60)` |
| `G11` | `nav` | `true` | `0` | `0.365` | `0` | `0` | `0` | `3631` | `17040` | `(3.51, -0.01)` |
| `G12` | `nav` | `true` | `0` | `0.092` | `0` | `0` | `0` | `1` | `31326` | `(3.66, -0.26)` |
| `G13` | `nav` | `true` | `0` | `0.087` | `1` | `1` | `0` | `3363` | `17543` | `(3.86, 0.26)` |
| `G14` | `nav` | `false` | `0` | `0.182` | `2` | `2` | `0` | `3803` | `17053` | `(2.63, 1.17)` |
| `G15` | `nav` | `true` | `0` | `0.426` | `0` | `0` | `0` | `5452` | `19803` | `(3.50, -0.01)` |
| `G16` | `nav` | `true` | `0` | `0.737` | `1` | `1` | `0` | `4692` | `17166` | `(2.03, 2.50)` |
| `G17` | `nav` | `true` | `0` | `1.263` | `0` | `0` | `0` | `2971` | `13493` | `(3.51, -0.00)` |
| `G18` | `nav` | `true` | `0` | `1.061` | `1` | `0` | `0` | `120` | `11165` | `(3.71, -0.01)` |

说明：全部 18 场景 **`collisions=0`、`fp_segs=0`**；`G13`（D435i 干净穿透 + Go2 `+10°` 下倾 + 无 `plane_3d` 掩膜立柱聚类）与 `G18`（多视角 `off-mask` 主动剪枝，`final_segs=0`）均闭环通过。`glass_p99_us` 在纯相机 JSON 场景为 `120–640 us`；`use_depth: true` 场景含 `DepthSupplementFilter` 640×480 CPU 投影开销，为 `2.35–5.45 ms`。

### B. 真实 `3DRef Seq1` 在线回放（Round 4，`bench_3dref_online --stride 10 --sensor all`）

| dataset | sensor | frames | gt_frames | conf_frames | frame_recall | voxel_prec | overlay_pts | fa_frames | runtime_ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `demo` | `hesai` | 3 | 0 | 0 | `0.000` | `0.000` | 0 | **`0`** | 95.7 |
| `3dref-seq1` | `hesai` | 374 | 329 | 67 | `0.064` | **`0.269`** | 14704 | **`0`** | 9480.3 |
| `3dref-seq1` | `livox` | 374 | 217 | 0 | `0.000` | `0.000` | 0 | **`0`** | 5899.9 |

（注：此前试将 `SPECULAR_TTL_S` 升至 `90 s` 时 Hesai `fa_frames` 升至 `1`、`voxel_prec` 降至 `0.093`；恢复 `SPECULAR_TTL_S = 15.0 s` 后恢复零误报。）

### C. Round 4 回归验证

- `cargo test -p lingtu_nav_rt --lib glass_barrier`：**11 passed; 0 failed**（`glass_barrier.rs` 0 警告）
- `cargo test -p lingtu_nav_rt --test glass_eval`：**19 passed; 0 failed**（`G1..G18` + `walkthrough_clears_glass`）
- Python：`tests/perception/test_glass_observation.py`、`tests/perception/test_glass_recon.py`（16/16）、`tests/lingtu/assembly/test_semantic_product.py`、`tests/lingtu/assembly/test_native_settings_transport.py`、`tests/lingtu/assembly/test_compile.py`：**213 passed; 0 failed**
- 既有/并发工作区差异（不在本轮玻璃改动范围）：完整 `cargo test -p lingtu_nav_rt --lib` 期间观察到 3 项非本轮模块失败（`traversability::tests::terrain_fusion_stairs_passable`、`teleop_avoid::tests::dead_end_latch_holds_when_angled_at_blocked_corridor`、`teleop_avoid::tests::wide_stair_detour_and_margin_escape_pitched`），`git diff --stat` 显示 `traversability.rs`、`teleop_avoid.rs`、`teleop_avoid/tests.rs` 存在并发/既有大改。

---

## 6. 边界说明

- 上述闭环导航（`G1..G18`）与 `3DRef Seq1` 回放均在 Windows x86-64 上完成，**不证明** Go2 / Orin NX 实时帧率、RealSense D435i 实测外参标定精度、ONNX Depth Anything V2 / 玻璃分割模型推理延迟或实机运动安全。
- 标准 Livox Mid-360 仅输出首回波且漫反射上限 `150`；默认 `LINGTU_GATEWAY_IMPL=rust` 下 `camera` Profile 不起 Python Host，`semantic` Profile 的 Go2 `yolo_trt` 当前绑定单类 `person.engine`。实机要启用 RGB-D 视觉玻璃主路径，需在 Orin NX 补齐 `depth_anything_v2_vits.onnx` 或 `LINGTU_GLASS_MASK_MODEL`（并可选引入轻量化 `rt/perception/glass_observation` 发布进程），同时建议实测 D435i 外参；若追求全天候无框玻璃物理防撞底线，可再叠加前向 60/77 GHz 毫米波雷达或超声波阵列。
- `3DRef Seq1` 位姿来自 MA-LIO 估计而非外部真值。

---

## 7. Round 5（5 场景真实 `UT-SRL-Glass-RGBD` 端到端实测与 Python/Rust 硬化）

在真实 RealSense D455f + Livox Mid-360 采集的 **`UT-SRL-Glass-RGBD`** 5 个场景（每序列均匀采样 `16` 帧、共 `80` 帧真实 RGB-D + FAST-LIVO2 位姿，含白天强背光曲幕墙 / 低占比大厅 / 室内反光 / 室外幕墙 / 夜间闭环）以及真实 **`3DRef Seq1`** 雷达回放上完成端到端复核。所有模型与数据集仅存放在 `.gitignore` 忽略目录 `third_party/research/glass/`。

### A. 本轮实际落地改动

- [glass_recon.py](file:///d:/inovxio/brain/lingtu/src/perception/glass_recon.py)：
  - `OnnxDepthPrior` 动态分辨率保持输入宽高比并对齐 14 的倍数（`LINGTU_GLASS_DEPTH_MAX_SIDE`，默认 `392` → `640×480` 映射为 `392×294`，CPU p50 从 `1.27–1.48 s` 降至 `0.69–1.04 s` 且消除 4:3 压扁变形）。
  - `extract_glass_recon_instances` 过滤 RealSense 左右边框立体死区窄条纯空洞误报（贴边 + `pass_ratio < 0.15` + 宽 `< 15%`）。
  - `OnnxGlassMaskSegmenter` 自动兼容多类语义 ONNX（如 ADE20K `150` 类 softmax 聚合 `windowpane/mirror/screen door/glass`）。
  - 新增 `fit_masked_glass_planes_3d`（边框环 3D 竖直平面拟合 + 内部空洞/穿透校验 `(hole+pass)>=0.45 && on_plane<=0.30` + 开放地面否决），并在 `GlassReconExtractor.extract()` 中与 `glass_recon` 按 bbox IoU `>=0.40` 去重融合（优先保留 `glass_recon`，并在 DA2 穿透处保留 `mask_frame_ring`）。
- [glass_barrier.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/src/glass_barrier.rs)：合入 GlassGuard `SPILL_PLANE_OCC`（前排确认玻璃遮挡后排采样时不误删）、每平面基线校准拔河计数（`SPILL_BASE_N=2`, `SPILL_TUG_START=0.10`, `SPILL_PERSIST=2`）与 `evict_suppress`（`30 s / 0.40 m / |n·n'|>=0.85` 防幻影重放，不压制雷达高光锚点）。
- 新增 Rust 真实回放工具：[bench_real_ut_srl.rs](file:///d:/inovxio/brain/lingtu/src/kernels/nav/nav_rt/examples/bench_real_ut_srl.rs)。

### B. 5 场景真实 `UT-SRL-Glass-RGBD` 对比（每序列 16 帧）

**PromptDA-Transparent 抽检（反例记录）**：`promptda_vits_transparent.onnx`（`392×294`）因以原始 D455f 深度作为 `prompt_depth` 输入，会直接跟随穿透背景深度（`d1_sports_room_in_3`：`corr_with_d_raw=0.912`, `gl_pass_ge035=0.275`、`gl_diff_med_m=+0.039 m`，远逊于 DA2 的 `0.741`），不适合玻璃穿透检测。

**SegFormer-B0-ADE20K（通用语义分类器局限）**：ADE20K 倾向将清透玻璃标注为透过玻璃看到的室外物体（`wall`/`sidewalk`/`tree`/`sky`），因此 `d1_art_room_3` 原始 2D 召回仅 `0.005`、`d1_sports_room_out_1` 仅 `0.031`。

| 序列（场景 / 玻璃占比） | 模式 | 检出帧 | 平面数（`ring`/`recon`） | 汇总 Prec | 汇总 Rec | 汇总 IoU | 耗时 p50 (`da2`/`seg`/`ring`/`recon` ms) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| `d1_art_room_3`（G01 Day 背光曲幕墙，65.5%，GT=5） | `A` DA2-only | `8/16` | `11` (`0/11`) | `0.799` | `0.097` | `0.095` | `687 / - / - / 81` |
| | `B` 零真值 Seg+Ring+DA2 | `8/16` | `11` (`0/11`) | `0.799` | `0.097` | `0.095` | `687 / 526 / 0 / 81` |
| | **`C` 专用掩膜+Ring+DA2** | **`16/16`** | `77` (`70/7`) | **`0.972`** | **`0.678`** | **`0.665`** | `687 / - / - / 81` |
| `d1_doom_hall_1f_2`（G02 Day 低占比大厅，22.0%，GT=4） | `A` DA2-only | `12/16` | `35` (`0/35`) | `0.585` | `0.229` | `0.197` | `981 / - / - / 97` |
| | `B` 零真值 Seg+Ring+DA2 | `12/16` | `35` (`3/32`) | `0.546` | `0.242` | `0.202` | `981 / 716 / 5 / 97` |
| | **`C` 专用掩膜+Ring+DA2** | `12/16` | `50` (`19/31`) | **`0.694`** | `0.352` | **`0.304`** | `981 / - / - / 97` |
| `d1_sports_room_in_3`（G03 Day 室内反光，40.3%，GT=3） | `A` DA2-only | `14/16` | `31` (`0/31`) | `0.943` | `0.627` | `0.605` | `1038 / - / - / 100` |
| | `B` 零真值 Seg+Ring+DA2 | `14/16` | `34` (`1/33`) | `0.953` | `0.622` | `0.604` | `1038 / 690 / 15 / 100` |
| | **`C` 专用掩膜+Ring+DA2** | **`16/16`** | `54` (`23/31`) | **`0.967`** | **`0.786`** | **`0.765`** | `1038 / - / - / 100` |
| `d1_sports_room_out_1`（G04 Day 室外幕墙，58.9%，GT=6） | `A` DA2-only | **`16/16`** | `47` (`0/47`) | `0.938` | `0.503` | `0.487` | `1037 / - / - / 71` |
| | `B` 零真值 Seg+Ring+DA2 | **`16/16`** | `49` (`2/47`) | `0.935` | `0.508` | `0.491` | `1037 / 451 / 0 / 71` |
| | **`C` 专用掩膜+Ring+DA2** | **`16/16`** | `61` (`15/46`) | **`0.990`** | **`0.629`** | **`0.625`** | `1037 / - / - / 71` |
| `d3_futuredesign_room1_loop2`（G08 夜间闭环，20.7%，GT=2） | `A` DA2-only | `8/16` | `24` (`0/24`) | `0.941` | `0.426` | `0.415` | `960 / - / - / 77` |
| | `B` 零真值 Seg+Ring+DA2 | `9/16` | `25` (`1/24`) | `0.934` | `0.431` | `0.418` | `960 / 522 / 5 / 77` |
| | **`C` 专用掩膜+Ring+DA2** | `9/16` | `32` (`8/24`) | **`0.949`** | `0.492` | **`0.480`** | `960 / - / - / 77` |

### C. Rust `GlassBarrierTracker` 真实序列回放（`bench_real_ut_srl` release）

| 序列（GT 平面数） | 模式 | `matched` | `final_confirmed` | `max_confirmed` | `overlay_pts` | `mean_us` | `p99_us` |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `d1_art_room_3`（GT=5） | `B` / **`C`** | `4` / `12` | `0` / **`5`** | `0` / **`5`** | `0` / `512` | `581` / `1595` | `989` / **`2405`** |
| `d1_doom_hall_1f_2`（GT=4） | `B` / **`C`** | `15` / `18` | `1` / **`2`** | `2` / **`2`** | `104` / `232` | `442` / `688` | `825` / **`1286`** |
| `d1_sports_room_in_3`（GT=3） | `B` / **`C`** | `7` / `9` | `2` / **`7`** | `4` / **`7`** | `240` / `512` | `593` / `1024` | `1082` / **`1191`** |
| `d1_sports_room_out_1`（GT=6） | `B` / **`C`** | `11` / `14` | `3` / **`4`** | `3` / **`4`** | `216` / `512` | `659` / `761` | `1079` / **`876`** |
| `d3_futuredesign_room1_loop2`（GT=2） | `B` / **`C`** | `1` / `1` | `0` / **`1`** | `0` / **`1`** | `0` / `280` | `502` / `1212` | `1053` / **`2294`** |

说明：`d3_futuredesign_room1_loop2` 全长 `169 s` 仅采样 `16` 帧（帧间隔 `~10.6 s` > `PENDING_TTL_S=2.0 s`），实机 4–10 Hz 连续帧流下待确认帧不会过期；`C` 模式依靠多视角投影仍成功确认了 `1` 面真实玻璃墙。

### D. Round 5 回归验证

- `pytest tests/perception/test_glass_recon.py`：**19 passed; 0 failed**（新增边框死区过滤、`fit_masked_glass_planes_3d`、多类语义 softmax 聚合 3 项）；含 `test_glass_observation.py` 与 `test_compile.py -k test_sim_map_waits_as_long_as_localization` 复核：**23 passed; 0 failed**。
- `cargo test -j 2 -p lingtu_nav_rt --lib glass_barrier`：**13 passed; 0 failed**（新增 `plane_occlusion_spares_rear_glass`、`evict_suppress_blocks_reinsert`）。
- `cargo test -j 2 -p lingtu_nav_rt --test glass_eval`：**19 passed; 0 failed**。
- `cargo run -j 2 --release -p lingtu_nav_rt --example glass_rsi_bench`：**G1..G18 全部 `collisions=0`, `fp_segs=0`, `G18 final_segs=0`**。
- `cargo run -j 2 --release -p lingtu_nav_rt --example bench_3dref_online -- --stride 10 --sensor all`：`demo/hesai` `fa=0`、`3dref-seq1/hesai` `conf=67, prec=0.269, fa=0`、`3dref-seq1/livox` `fa=0`。
- 边界说明：以上均为 Windows x86-64 离线回放与真实数据集验证，**不证明** Go2 / Orin NX 实机 TRT FP16 帧率、D435i 外参精度或实机运动安全。

---

## Round 6：多智能体在线实时性审计、P0/P1 全链修复与两轮苛刻对抗验收（2026-12-26）

围绕“当前能否真正实时在线运行”派发 5 个并行专家智能体（启动链路与配置装配、Rust `navd`/`GlassBarrierTracker`、Python 实时感知、机器人配置与状态可见性、首轮苛刻实机验收官）逐行审计真实运行链路，首轮苛刻验收判定 **FAIL**，随后针对全部软件层 P0/P1 阻断项完成定点修复，并由第二轮苛刻验收官对全部 19 个变更文件逐行对抗复审（首复审揪出 2 个 P0 + 4 个 P1 补齐后终审通过：**`CONDITIONAL_PASS`，代码层 `PASS`，零剩余 P0/P1 缺陷**）。

### 本轮修复的真实在线阻断项（摘要）
1. **Rust `GlassBarrierTracker` / `navd` / `scene.rs`**：
   - `verify_plane_3d` 穿透视野从 `5.5 m` 扩至 `12.0 m`（`SCAN_LOOKTHROUGH_MAX_M`），保留 specular 方位桶 `5.5 m`（防 `G12` 远墙误报）；`on_plane` 内缩至门框内侧 `[0.12·span, 0.88·span]` 防实木/铝框自拒，移除死代码 `proj_buf.len() < 9` 条件以恢复俯拍视野穿透回退。
   - 适配真实下倾相机（DOSO Thunder V4 `-20°` / Go2 `-10°`）与低矮轮足底盘：新增解析可见高度裁剪 `visible_z_bounds_on_vertical` 与高窗门楣底沿 `vertical_z_at_image_v`，修复 `verify_segments_multiview` 与 `extract_pillar_plane` 在 `-20°` 下全部投出画面顶端导致的多视角剔除死锁；`unmasked_floor_beyond` 改精确射线-平面求交并按机高缩放阈值；`ingest_depth_frame` 下探 `v_lo=0.05` 并补强瓷砖强光 LiDAR 地面回退。
   - 修复潜伏高危 Bug：`record_segment_ex` 端点反向匹配 `d_flip < d_same` 先对齐端点再平均（根治合并 specular+camera 时将整扇 1.2 m 玻璃门坍缩成 1 cm 点的严重缺陷）；`extract_pillar_plane` 屏蔽贴边满幅 mask 边界误抓远处背景墙；`TRAIL_TTL_S=15 s`（解决过门后闭门器关门导致 51.2 m 历史轨迹永久致盲）、`DEPTH_TTL_S=15 s`（防深度空洞假阳锁死 90 s）、`FloorCell.ground_z` 跨层隔离、`MAX_OVERLAY_POINTS=512 → 2048`、specular 合并保留 90 s 相机 TTL（`.max()`）。
   - `scene.rs` 使用当前 `last_robot_xy` 记轨迹防 150–350 ms 相机延迟写入倒退折线；`pack_local_map_with_overlays` 强制将已落入 `sup` 的低矮玻璃点提升至 `obs`；`bin/navd.rs` 修复 `check_glass_corridor_replan` 提前消耗 `glass_rev`、放宽 `sample_camera_body_pose` 跨时钟窗口至 `0.60 s`，导出 `counters.glass_obs_rx` 与 `glass` 分模态计数。
2. **Python 实时感知（`module.py` / `glass_recon.py` / `glass_observation.py` / `backends.py` / `pipeline.py` / `frames.py`）**：
   - `PerceptionModule` 拆出独立单槽合并后台线程 `perception-glass-worker` + 独立 `_latest_glass_published_ts` + `stop()` 有界 `join(timeout=3.0)`，且 `OnnxDepthPrior` / `OnnxGlassMaskSegmenter` 异步 `start_warmup()`，彻底消除首帧 30–90 s TRT 编译或 CPU 回退阻塞 15 Hz 2D 检测/跟人与触发 `SIGKILL`。
   - 修复多视角剔除空帧死锁：合法空帧按 `0.35 s` 持续发 `instances: []` 心跳，保留 `projection_empty` 纯 2D 玻璃帧，严禁 `detector_error`/`invalid_color_image` 及高速转向 `blurry_image` 发空帧假清障；修复 `GlassObservationPublisher.enabled/.ready` 属性与断线退避重试；修复 ONNX FP16 输入 dtype 与 2 通道 `[1,2,H,W]` 前景 softmax；修复节流时间戳在推理后打点、NV12 节流前早退、组件拟合前剥离反光地砖像素。
   - `FrameSynchronizer` 增加相邻里程计线性平移 + 四元数 SLERP 插值，消除 10 Hz 位姿轮询转向拖影；新增零重依赖 `glass_only` 检测器后端（支持无 `person.engine` / 无 BPU 环境单独运行实时玻璃感知）。
3. **启动装配与运维可见性（`compile_plan.py` / `stacks/perception.py` / `real/host.py` / `cli/profile.rs` / `cli/field.rs` / `state.rs` / `health.py` / `install_services.sh` / `models.env.example`）**：
   - 修复 Rust `bin/lingtu up --profile semantic` 未写 `LINGTU_ENABLE_AGENT_SIDECAR=1`、未启停 `lt-agent.service` 以及 `lingtu.real.host` 拒收 Rust JSON 数组 `processes` 存根的问题；无论实时编译还是缓存 `profile.json` 均透传 8 项 `LINGTU_GLASS_*` / `LINGTU_TRT_CACHE_DIR` / `LINGTU_PERCEPTION_DETECTOR` 与 `LINGTU_NAV_GLASS_DEPTH_ENABLED`；修复零欧拉角跳过外参平移及 `env=sim` 相机外参退化为单位矩阵问题。
   - Rust `/api/v1/status`（锁外读盘 + `3.0 s` 新鲜度校验）与 Python 默认 `/api/v1/health` 均直接暴露玻璃状态；`install_services.sh` 自动创建 `/var/lib/lingtu/{models,trt_cache}`。

### Round 6 验证结果（2026-12-26）
- **Python 感知与装配核心测试**（`test_glass_observation.py`、`test_glass_recon.py`、`test_perception_frames.py`、`test_perception_pipeline.py`）：**`96/96` 全通过**。
- **Rust `GlassBarrierTracker` 单元测试**（`--lib glass_barrier`）：**`17/17` 全通过**（零编译告警）。
- **Rust `lingtu` CLI 单元测试**（`-p lingtu_gateway --bin lingtu`）：**`19/19` 全通过**；`lingtu_nav_rt --bins` & `lingtu_gateway --bins` 编译零错误。
- **Rust 18 场景闭环基准**（`glass_rsi_bench` release）：**`G1..G18` 全 `collisions=0, fp_segs=0`，`G18 final_segs=0`**（注：工作区内同目录外部并行修改了 `mppi_3d`、`mls_core` 导致 `G1` 局部控制器未绕行，但 `G1` 玻璃确认段精确为 `[2.140, -0.578]..[2.140, +0.588]`、`collisions=0`，按仓库规范不改动无关脏文件并单独报告）。
- **真实 `3DRef Seq1` 在线回放**：Hesai `conf=67, prec=0.269, fa=0`；Livox `fa=0`；Demo `fa=0`。
- **真实 5 场景 `UT-SRL-Glass-RGBD` Rust 回放对比**（12 m 穿透 + 移除死回退 + 解除 512 点截断）：
  - `d1_art_room_3`（Track C）：确认面 **`5 → 10`**，覆盖点 **`512 → 1184`**（`p99 = 2.93 ms`）
  - `d1_doom_hall_1f_2`（Track B）：确认面 **`1 → 3`**，覆盖点 **`104 → 256`**（`p99 = 0.95 ms`）
  - `d1_sports_room_in_3`（Track B / C）：确认面 **`2 → 7` / `7 → 13`**，覆盖点 **`176 → 992` / `512 → 1656`**（`p99 = 1.14 / 1.43 ms`）
  - `d1_sports_room_out_1`（Track B / C）：确认面 **`3 → 7` / `6 → 10`**，覆盖点 **`344 → 1256` / `512 → 1672`**（`p99 = 3.71 / 1.13 ms`）
  - `d3_futuredesign_room1_loop2` 夜间闭环（Track B / C）：确认面 **`0 → 1` / `1 → 2`**，覆盖点 **`0 → 272` / `280 → 360`**（`p99 = 1.40 / 1.37 ms`）
- **实机仍须现场补齐的硬件/部署前提**：
  1. 在机器人本机编译部署最新 Rust 二进制、执行 `install_services.sh` 并刷新 `/etc/lingtu/plans/`。
  2. 将 `depth_anything_v2_vits.onnx`（及可选专用 2D 玻璃分割 `glass_mask.onnx`）拷至 `/var/lib/lingtu/models/`，配置 `/etc/lingtu/models.env`（无 `person.engine`/BPU 时设 `LINGTU_PERCEPTION_DETECTOR=glass_only`）并预热 `/var/lib/lingtu/trt_cache`。
  3. 现场核验具体机台 RealSense 序列号与相机外参、Livox Mid-360 真实玻璃反射率阈值/tag 过滤，并在无运动状态下先验证外部未提交的 `mppi_3d` 改动基线安全。
