# 灵途记忆与探索协同架构报告：P0–P2 设计、文献对照与实测基线

本文整理灵途（LingTu）当前视觉情景记忆主线与 **P0 物体身份连续性**、**P1 时态场景关系**、**P2 建议性主动视角与记忆驱动前沿探索** 三个增量模块的架构衔接、2024–2026 前沿论文取舍、Rust/Python 双路径实现及定量实验结果。

> **2026-12-14 更新。** 前五节记录独立实验和当时的设计。第六节记录首轮接线。后续已接入查找建议、跨重启的任务回执、可撤回的同物标注和按独立到访统计的支撑面历史。入口及实测见[从一次找物任务到下次决策](embodied-search-memory.md)。旧实验数值按运行时版本保留。

---

## 1. 首轮实验的出发点与分工

Codex 已经在现有 `visual_frames` 与 Host 框架上打通了一条经过验证的情景-空间记忆主线（详见 [visual-memory-design.md](./visual-memory-design.md)、[episodic-spatial-memory.md](./episodic-spatial-memory.md) 及 [复盘材料说明](../../artifacts/research/visual-memory-episodes-20261213/README.md)）：

- **情景回放与证据链**（[`episodic.py`](../../src/memory/spatial/episodic.py)）：围绕 `SiteEvent` 建立 `seen` → `surface` → `partial` → `blocked` → `clear` / `out_of_view` 状态机，支持按 `since` / `as_of` 时间范围重建变化窗口。在 Bonn RGB-D 搬箱序列中，通过找回最后一张表面证据帧（帧 180），原位可观测变化区间由 `4.52412 s` 收窄至 `1.77603 s`（收窄约 `61%`）。
- **三维深度反证**（[`visibility.py`](../../src/memory/spatial/visibility.py) & Rust `depth_grounding`）：根据相机移动重投影采样面，区分“视线被遮挡（不能判空）”与“穿射背后背景（原处确已空出）”。
- **已有瓶颈（对应 P0 / P1 / P2）**：
  1. **P0（身份连续性）**：纯全局图像嵌入（如 CLIP CLS）在同类异体或局部换色上分辨力不足，且缺少“同框必异体 / 几何不符 / 外观不符 / 重现候选 / 外观相似且旧址未清则保持不确定”的形式化证据晶格。
  2. **P1（时态关系记忆）**：系统能检索单个物体的坐标，但缺少带生命周期与视角标签的 `on` / `under` / `next_to` / `left_of` / `right_of` 空间关系图，也缺少站点判空时的自动关系撤回与历史 `as_of` 还原。
  3. **P2（主动消除记忆疑问）**：对于长期未复查、被遮挡（如 [viewpoints.json](../../artifacts/research/visual-memory-interaction-20261213/viewpoints.json) 中仅背面带蓝标的同款杯）或已 `clear` 需要周边再寻的目标，尚未形成绕过遮挡且面向显著标记法向的建议性 NBV 候选点与记忆引导的前沿重排逻辑。

### 协同边界与所有权分工

| 模块 / 文件 | 责任归属 | 与 Codex 主线的衔接方式 |
|---|---|---|
| [`src/perception/encoding/dino.py`](../../src/perception/encoding/dino.py) | 本轮新增 `DinoEncoder.encode_with_patches` | 读取 DINOv3 空间 patch token，剔除 register token 并按深度前景掩码筛选局部特征 |
| [`src/memory/spatial/identity.py`](../../src/memory/spatial/identity.py) | 本轮新增 P0 身份连续性模块 | 消费 `episodic.SiteEvent` 与 `AppearanceCue`，输出不夸大确定性的 `IdentityVerdict` |
| [`src/memory/spatial/relations.py`](../../src/memory/spatial/relations.py) | 本轮新增 P1 时态关系图 | 每帧提取 `on`/`under`/`next_to` 与视角相关 `left_of`/`right_of`，响应 `clear` 自动撤回 |
| [`src/decision/semantic_navigation/active_viewpoints.py`](../../src/decision/semantic_navigation/active_viewpoints.py) | 本轮新增 P2 建议性探索模块 | 仅输出带 `requires_authorization=True` 的 NBV 候选点与重排前沿，不直接驱动底盘 |
| [`src/kernels/perception/vision_core/src/patch_match.rs`](../../src/kernels/perception/vision_core/src/patch_match.rs) | 本轮新增 Rust 视觉计算核 | 提供 `patch_mnn_similarity`、`patch_mnn_batch` 与 `score_nbv_ring`；兼容 `LINGTU_VISION_CORE_DISABLE=1` |

---

## 2. 2024–2026 前沿论文调研与灵途取舍（克制原则）

结合 [`AGENTS.md`](../../AGENTS.md) 中的 HERO 克制约束与当前依赖边界，我们对 2024–2026 具身三维记忆与主动探索代表工作做如下梳理：

| 方向 | 代表论文 | 核心机制 | 灵途采纳（Adopt） | 灵途舍弃（Reject） |
|---|---|---|---|---|
| 动态开放词表三维场景图 | **Khronos** (RSS 2024), **Clio** (RA-L 2024), **ConceptGraphs** (ICRA 2024) | 开放集实例聚类 + 时空片段状态追踪，分离静态背景与动态对象 | 保留几何与表面历史证据，不盲目用新帧覆盖旧位姿 | 不引入重型在线 Mesh/TSDF 实体融合流水线替代现有 Rust `mapd` / `online_grid` |
| 局部动态更新与可操作交互图 | **DynaMem** (2024), **DovSG** (RA-L 2025), **OpenFunGraph** (CVPR 2025) | 基于点云可见性与局部重观测增量增删物体及局部关系边 | 采用局部增量更新思想：仅在 `clear` 时触发相关关系边撤回（`retract_site`） | 不为常规导航引入全场景每帧 LLM 边重构 |
| 长期情景记忆与具身问答 | **3D-Mem** (CVPR 2025), **ReMEmbR** (2024), **WorldMM** (2025), **Interactive Episodic Memory** (CVPR 2026) | 按“视觉帧 + 时空检索 + SQLite 工具化查询”服务长周期记忆问答，避免全帧重编码 | 强化 `episodic.py` + `identity.py` + `relations.py` 对同一底层 `visual_frames` 复用，支持 `as_of` 时间切片与“无法确定”诚实拒答 | 拒绝新增第二套记忆数据库、拒绝后台守护式 VLM 自动重描述 |
| 目标重定位与假设演化 | **RELOCATE** / **3DVQL**, **HGR** (Hypothesis Graph Refinement) | 将物理空间中的候选假设保持为显式多假设集合，仅当观测消解歧义时收敛 | 在 `assess_site_identity` 中以 5 态认识论晶格显式保留 `uncertain_lookalike` 与 `relocated_candidate` | 不强行对孪生无标记物体做单假设硬绑定 |
| 遮挡逃逸与主动探索 | **OA-NBV**, **GenNBV**, **IVAM-Nav** | 利用几何视线遮挡、局部法向与语义先验规划高信息增益视角 | `score_nbv_ring` 联合 2D 栅格 Bresenham 视线通畅度、被挡方位角避让与异常标记平面法向对齐；`score_frontiers_with_memory` 利用旧址空出与支撑面先验重排前沿 | 严格限制为 `requires_authorization=True` 建议输出，禁止绕过 `navd`/`lingtu-driver` 运动仲裁；拒绝端到端 RL/VLM 闭环黑盒策略 |
| 密集局部 Patch 匹配 | **Talk2DINO** / **DINOv3** 密集特征与互最近邻 (MNN) | 剥离 register tokens 后提取前景空间 patch 做双向 MNN 匹配，捕捉全局 CLS 丢失的局部徽标/纹理差异 | 在 `DinoEncoder.encode_with_patches` 提取空间 patch 网格并按深度前景框下采样，结合 CIELAB 颜色直方图与排序 3D 包围盒尺寸 | 不在 Rust 中为大规模稠密 `(196, 384)` 矩阵重写有不安全指令集（unsafe SIMD）的 BLAS GEMM；尊重 OpenBLAS 优势并在 `#![forbid(unsafe_code)]` 下提供安全批量零矩阵分配核 |

---

## 3. P0 / P1 / P2 独立模块设计与 Codex 无冲突接入契约

所有模块均严格遵守 [`config/architecture_layers.yaml`](../../config/architecture_layers.yaml)：`memory/*` 仅依赖 `core`、`kernels` 与同级 `memory.spatial.episodic`，不反向导入 `perception` 或 `decision`；`decision/*` 按单向依赖同时消费 `memory.*` 与 `perception.*`。

### 3.1 P0：物体身份连续性（`identity.py` + `dino.py` + `patch_match.rs`）

- **提取层**：[`DinoEncoder.encode_with_patches(crop_bgr, fg_mask=None)`](../../src/perception/encoding/dino.py) 跳过 DINOv3 register token（切片 `seq_np[-n_spatial:]`），将二维深度前景掩码通过 `Image.Resampling.BOX` 下采样至对应 patch 网格并保留覆盖度 `>= 0.25` 的前景 patch（过小目标退化至中心 `60%` 区域）。
- **深度前景与颜色工具**：[`depth_foreground_mask`](../../src/memory/spatial/identity.py) 以局部前景高分位隔离墙面背景，[`extract_lab_hist`](../../src/memory/spatial/identity.py) 与 `bhattacharyya_sim` 提取归一化 CIELAB 直方图，[`extent_compatibility`](../../src/memory/spatial/identity.py) 对三维尺寸排序比对以容忍绕竖轴旋转。
- **认识论 5 态晶格**（`assess_site_identity(events_a, events_b, cue_a=None, cue_b=None, distractor_sim=None) -> IdentityVerdict`）：
  1. `distinct_co_visible` 的 `is_proven=True` 仅用于同一次拍摄中两个不同位置的直接目击。选定两张旧照时，第三张同框图不能证明这两张旧照里的对象不同。
  2. `distinct_geometry` 保留三维尺度冲突。部分可见和拍摄角度会改变观测尺寸。
  3. `distinct_appearance` 保留颜色、直方图或局部纹理冲突。第 2、3 项均为 `is_proven=False`、`needs_disambiguation=True`，建议 `compare_observations`。
  4. `relocated_candidate`（`is_proven=False`, `needs_disambiguation=False`）：原位已 `clear`、几何外观一致且对已知干扰物具备 MNN 裕度，记为强迁移候选但仍不声称绝对同一。
  5. `uncertain_lookalike`（`is_proven=False`, `needs_disambiguation=True`）：外观相似但原位未清（仅 `blocked`/`seen`）或缺少辨识特征裕度，主动标记需视角消歧。
- **Rust 内核**：[`patch_match.rs`](../../src/kernels/perception/vision_core/src/patch_match.rs) 提供单对 `patch_mnn_similarity` 与面向检索库批处理的 `patch_mnn_batch`（使用 `normalize_valid_rows` 紧致化、2×4 寄存器分块 `dot2x4_f32`、16 行 L1 分条及 `std::thread::scope` + `py.detach` 多核并行），不分配 `N_a × N_b` 稠密矩阵。

### 3.2 P1：时态场景关系图（`relations.py`）

- **单帧几何抽取**：[`extract_frame_relations(entities, snapshot_id, ts, observer_yaw=None, near_m=0.55, contact_tol_m=0.08)`](../../src/memory/spatial/relations.py) 基于 `LocatedEntity(site, label, position, extent_m)` 提取：
  - **视角无关世界关系**：`on` / `under`（XY 投影重叠 + Z 接触容差）与 `next_to`（XY 近距且高度层相容）；
  - **视角标注方向关系**：当提供 `observer_yaw` 时，在相机水平右轴方向计算带 `viewpoint_yaw` 标签的 `left_of` / `right_of`，避免对桌面翻转观测产生互斥伪矛盾。
- **时态生命周期管理**（`TemporalRelationGraph`）：
  - `observe_frame(...)` 更新已有 `active` 边的 `last_ts` 与 `support_snapshots`，新增或重激活关系边；
  - `retract_site(site, ended_ts, snapshot_id="", reason="site_clear")` 在某站点被 [`visibility.py`](../../src/memory/spatial/visibility.py) 判空或搬走时级联将该站点作为主体或客体的 `active` 边置为历史态（记录 `ended_ts`、`ended_by_snapshot`、`end_reason`），但绝不删除历史记录；
  - `query(site=..., label=..., predicate=..., as_of=..., active_only=...)` 支持任意历史时刻 `as_of` 的状态重建（满足 `first_ts <= as_of` 且未在该时刻前被撤回）；`to_dict()` / `from_dict()` 支持直接随现有存储持久化。

### 3.3 P2：建议性主动视角与记忆驱动探索（`active_viewpoints.py` + `patch_match.rs`）

- **显著标记法向估计**：[`estimate_mark_normal(points_3d, observer_xyz)`](../../src/decision/semantic_navigation/active_viewpoints.py) 对显著差异区域的 3D 点云做 PCA 最小特征向量拟合，并朝观测相机定向。
- **遮挡逃逸与标记对齐 NBV**（`propose_inspection_views` -> Rust `score_nbv_ring`）：
  - 在同心半径环上遍历候选位姿，严格剔除占据栅格与 8 邻域障碍近邻，并以 Bresenham 视线追踪保证到目标点射线无遮挡；
  - 综合考量被挡观测方位角逃逸度（`occlusion_escape`）、对齐显著特征法向的可见度（`mark_vis`）与机器人行进代价（`1 + dist_weight * travel_m`），做最小 30° 方位去重；
  - 所有候选统一强制标注 **`requires_authorization=True`**（纯建议层，交由上层授权后再进入 `navd` 安全检查）。
- **记忆引导前沿重排**（`score_frontiers_with_memory`）：
  - 对直接落在已证伪 `clear` 旧址上的前沿施加 `refuted_clear_site` 抑制（`-0.45`）；
  - 在 `clear` 站点外围 `relocation_r` 半径内施加迁移先验光环加权；当提供家具支撑面位置 `support_positions` 时，显式优先邻近桌台/柜面的前沿（`relocation_near_support`）而非裸露走廊前沿；
  - 对处于 `blocked` / `stale` / `partial` 状态的未决站点前沿提供合理不确定度加权。

### 3.4 最初拟定的接入点

1. **`scene_memory.py` / `conversation_runtime.py`**：在检测到同类目标多站点或复查对比时，提取 `AppearanceCue` 并调用 `assess_site_identity`（多候选检索可用 `patch_mnn_batch_score`）；把 `IdentityVerdict` 状态附加到回答证据结构中。
2. **每帧入库管线与 `visibility.py` 判空回调**：构造帧内 `LocatedEntity` 列表喂入 `TemporalRelationGraph.observe_frame(...)`；当 `review_surface` / `review_change` 返回 `clear` 时调用 `retract_site(site, ended_ts, reason="site_clear")`；面对“昨天杯子在谁旁边”之类追问，调用 `query(as_of=...)`。
3. **`semantic_planner` 探索决策前端**：当决策需要消歧或重寻时，构造 `MemorySiteHint` 调用 `propose_inspection_views` / `score_frontiers_with_memory`，经用户/任务策略确认 `requires_authorization` 后再下发标准导航目标点。

---

## 4. 实测验证结果与边界说明

以下所有数值均逐字取自本机可复现实验输出 [results.json](../../artifacts/research/memory-exploration-bridge-20261214/results.json)（执行脚本：[run_experiments.py](../../artifacts/research/memory-exploration-bridge-20261214/run_experiments.py)）。

### 4.1 实验室数据集与编码器真实约束声明

- 本地磁盘检查确认 HuggingFace 缓存中无 DINOv3 权重，离线复用 `%LOCALAPPDATA%/Temp/lingtu-review-memory-1212/open_clip_model.safetensors` 的 OpenCLIP `ViT-B-32` 提取 `7×7`（49 个 `768D`）空间 token（`output_tokens=True`）及全局 CLS；`DinoEncoder.encode_with_patches` 则在单元测试中使用构造特征张量验证 register token 剥离与前景下采样逻辑。
- MuJoCo `rgbd.npz` / `twins.npz` / `badge-views.npz` 与 Bonn 数据集时间戳（`bonn-after.json`）为真实离线回放资产；12 组物体搬移前沿重排对比为可控合成房间消融；`196×384` patch 批量计时为 DINOv3 尺度合成张量对照；`patch_mnn_clip_pair_benchmark` 为真实 OpenCLIP 前景裁剪张量（`42..49 × 768`）对照；未连接任何实体机器人，不对实机效果作未测推断。

### 4.2 P0 身份连续性与孪生辨识的首轮结果

> 表中红换蓝一行的 `true / false` 是旧判定。新代码对此类冲突返回 `false / true`。6,600 对同物照片的对照中，主色在 19 对上冲突，来自 2 件实物。[修正前](../../artifacts/research/embodied-agent-20261214/identity-measured.json)与[修正后](../../artifacts/research/embodied-agent-20261214/identity-after.json)均保留原始冲突。

| 实验场景 | 输入观测 | 全局 CLIP CLS 余弦 | `patch_mnn_frac` / `sim` | Lab 颜色相似度 | `IdentityVerdict.state` (`is_proven` / `needs_disambiguation`) |
|---|---|---:|---:|---:|---|
| 同框双杯（`two.png` 左右杯） | 同帧相距 `0.367 m` | `0.9924` | `0.551` / `0.9555` | `0.971` | `distinct_co_visible` (`true` / `false`, 置信度 `1.0`) |
| 同处红换蓝（`before` vs `replaced`） | 距离 `0.01 m`，主色突变 | `0.97` | `0.551` / `0.9172` | `0.5865` | `distinct_appearance` (`true` / `false`, 置信度 `0.85`) |
| 异处同类重现（`before` 判空 + `other_place`） | 相距 `0.373 m`，无强区分裕度 | — | `0.6122` / `0.9537` | `0.9539` | `uncertain_lookalike` (`false` / `true`, 置信度 `0.65`) |
| 遮挡后双杯未换位/暗中互换（`twins.npz`） | 旧址仅 `blocked` 未 `clear`（`0.38 m`） | — | `0.4524` / `0.9429` | `0.9562` | 均诚实维持 `uncertain_lookalike` (`false` / `true`) |
| `badge-views.npz` 正面 vs 背面（stay vs swap） | 无标记 `matched`（前后）& 有标记正面 `marked_front` | `1.0` | `1.0` / `1.0`（44–46 点） | `1.0` | 完全不可区分 |
| `badge-views.npz` 有标记背面（`marked_back`） | 蓝标暴露于背面 | **`0.9752`** | **`0.9348`** / `0.983`（43 点） | `0.9975` | 背面视点成功捕获差异，正面视角完全漏检 |

### 4.3 P1：时态关系与自动撤回定量结果

- **MuJoCo 桌面跨日与视角翻转**：录入 `desk`、`cup_l`、`cup_r`、`monitor` 在正面（`yaw=+pi/2`）与背面（`yaw=-pi/2`）的观测后，共记录 `6` 条涉及 `site_cup_l` 的边；其中 `cup_l` 相对 `cup_r` 在正面视点标记为 `['left_of']`，在 180° 背面视点自动标记为 `['right_of']`（间距 `0.38 m`）。当 `site_cup_l` 在 `t=2000.0` 被 `retract_site` 判空后，**历史查询 `as_of=1500.0` 仍保留全部 `6` 条活跃边**，而当前活跃边精确归零（`current_active_count = 0`，单次撤回 `6` 条）。
- **Bonn 动态搬箱真实时间戳联动**：以 [bonn-after.json](../../artifacts/research/visual-memory-episodes-20261213/bonn-after.json) 实际时间戳建模：帧 98 目击（`1548265289.85044`）、帧 180 表面仍在（`1548265292.59853`，`active_at_t180 = 1`）、帧 233 深度判空（`1548265294.37456`），执行 `retract_site` 后箱子-地面关系边立即撤回（`retracted_at_233 = 1`，`active_after_t233 = 0`）。

### 4.4 P2：遮挡逃逸视角、前沿重排与 Rust 性能对照

- **背部蓝标 NBV 视角建议**：从 `marked_back_stay` 真实像素提取 **`259` 个蓝色标记三维点**，PCA 拟合表面法向 `[0.004, 0.9999, -0.0093]`；在前景被 `-0.30 m` 屏风遮挡且已记录前侧阻塞位姿 `(0.19, -0.99)` 时，`propose_inspection_views` 选出的 Top-1 候选位姿精确绕至标记正前方 `(-0.145, 0.925, z=0.0, yaw=-1.5708)`，指标为 `score=0.66361`、`gain=0.98614`、`occlusion_escape=0.97481`、`mark_vis=0.99999`、`travel_m=1.9441`、`reason="opposite_occlusion_mark_aligned"`、`requires_authorization=true`。
- **搬移重寻前沿探索消融（12 次对比试验）**：仅按几何前沿得分排序的基线 Top-1 命中率 **`0 / 12`**，平均累计探索距离 **`11.097 m`**；启用 `score_frontiers_with_memory` 联合已清空站点抑制与周边家具支撑面先验后，Top-1 命中率升至 **`12 / 12`**，平均距离降至 **`2.297 m`**（累计路径缩短 **`79.3%`**）。
- **Rust vs Python（含纯 Python 回退）配对计时（Windows CPU，25 轮正反交替，前 3 轮预热）**：

| 基准任务 | 规模设定 | Python 中位耗时 (ms) | Rust 中位耗时 (ms) | 加速比 | 最大数值误差 |
|---|---|---:|---:|---:|---|
| 几何 NBV 环域射线评分（`score_nbv_ring`） | `50` 目标 × `72` 视角，`120×120` 障碍栅格 | `81.776` | **`11.135`** | **`7.34×`** | `max_score_diff = 0.0` |
| 真实 OpenCLIP 裁剪成对 MNN（`patch_mnn_score`） | `32` 对 × `[42..49] × 768` | `29.401` | **`24.936`** | **`1.18×`** | `max_frac_diff = 0.0`, `max_sim_diff = 9.10e-8` |
| DINOv3 尺度批量 MNN（`patch_mnn_batch`） | `196×384` 查询 vs `32×196×384` 检索库 | **`61.379`** | `66.226` | `0.93×`（优化前为 `190.057 ms` / `0.41×`） | `max_frac_diff = 0.0`, `max_sim_diff = 4.71e-8` |

> [!NOTE]
> **对 `patch_mnn_batch` 为何处于 `0.93×`（与 OpenBLAS 持平）的诚实说明**：`vision_core` 强制 `#![forbid(unsafe_code)]`，Windows `x86_64-pc-windows-msvc` 默认仅编译 SSE2 标量/128-bit 指令，而 NumPy 的预编译 OpenBLAS 在 `196×384` 稠密矩阵乘法上直接调用多线程 AVX2+FMA `sgemm`。本轮通过 `normalize_valid_rows` 紧致化、2×4 寄存器分块、`16` 行 L1 分条与 `std::thread::scope` 已将 Rust 侧延迟从 `190.057 ms` 压低至 `66.226 ms`（自身提速 **`2.87×`**），且免去 `N×M` 相似度矩阵分配。后续无需为了在 `196×384` 稠密 GEMM 上强行击败 OpenBLAS 而打破 `#![forbid(unsafe_code)]` 或引入额外重依赖；在小规模局部特征（`42..49` patch）及非 BLAS 几何光线追踪（`7.34×`）中 Rust 已取得稳定收益。

---

## 5. 下一步与实机演进路线

1. **接入进展。** 关系查询、身份比较与建议视角已进入 `OnlineSceneMemory`，`plan_search` 可从任务回执和当前档案提出下一步。位姿建议仍由已获授权的任务评估，未改变前沿执行策略。
2. **DINOv3 实网权重验证**：在具备目标权重与 GPU 的环境执行 `DinoEncoder.encode_with_patches` 真机特征对比，标定实景照明与视角变化下的 `patch_mnn_frac` 与 `bhattacharyya_sim` 经验阈值。
3. **MuJoCo 闭环消歧复测**：在 `twins` / `viewpoints` 场景中运行完整的“`blocked` → 提出 `propose_inspection_views`（经授权移动至背面）→ 捕获蓝标 → 收敛身份判定”闭环任务。
4. **实机无运动回放门禁**：基于真实录包（保持 `requires_authorization=True` 与 `navd` 命令零绕过）在平台现场完成离线回放与耗时测试，再考虑授权实机消歧走位。

---

## 6. 主线接线完成与 MuJoCo 4.0.1 闭环主动消歧实测

在 Codex 本轮记忆迭代落定后，已将 P0 / P1 / P2 正式接入 [`OnlineSceneMemory`](../../src/decision/semantic_navigation/scene_memory.py)（零新增数据库表、零新依赖、零直接运动下发）：

### 6.1 `OnlineSceneMemory` 新增与增强接口

| 层级 | 接口 / 挂载点 | 作用与兼容性 |
|---|---|---|
| P1 | `_relation_graph(as_of)` 与 `query_relations(...)` | 依照拍摄时间重建支撑、邻接和观察者相关方位。新观测可结束旧关系，历史查询只用当时已有的记录。 |
| P0 | `assess_sites(...)` 与 `compare_sightings(...)` | 区分位置历史和选中的两次直接目击。外观或几何冲突建议 `compare_observations`，要求到场的动作仍需授权。 |
| P0 | `_region_recall` 附加 `identity` 字段 | 在现有返回结构中增量附加 `state`、`is_proven`、`needs_disambiguation`、`color_sim`、`reasons`，复用已解码裁剪图，不改变既有字段与分页排序 |
| P2 | `propose_memory_views(...)` | 直接读取 `OnlineSceneMemory` 内记录的 `blocked` / `partial` 观测位姿并结合可选 3D 标记点云 PCA 法向输出建议性 NBV 候选（全部 `requires_authorization=True`） |
| P2 | `rank_frontiers_with_memory(...)` | 自动消费 P1 中目标关联的 `on` 支撑面关系与未清空支撑家具地标，抑制已 `clear` 区域并优先邻近支撑面迁移前沿 |

配套集成测试：[`tests/decision/test_memory_p0_p1_p2_wiring.py`](../../tests/decision/test_memory_p0_p1_p2_wiring.py)。

### 6.2 MuJoCo 4.0.1 真实渲染闭环实验（逐字取自 [closed_loop_results.json](../../artifacts/research/memory-exploration-bridge-20261214/closed_loop_results.json)）

复现脚本：[closed_loop_mujoco.py](../../artifacts/research/memory-exploration-bridge-20261214/closed_loop_mujoco.py)、[closed_loop_eval.py](../../artifacts/research/memory-exploration-bridge-20261214/closed_loop_eval.py)；可视化四联图：[closed_loop_storyboard.png](../../artifacts/research/memory-exploration-bridge-20261214/closed_loop_storyboard.png)。

1. **阶段 1（正面初始目击，`t=10.0 s`）**：双杯均不可见蓝标（`blue_px_left=0`、`blue_px_right=0`）；P1 自动记录 `cup_L` `on` `desk`、正面视角方向 `left_of`。
2. **阶段 2（屏风遮挡，`t=20.0 s`）**：真实 `DepthView` 判出 `site_desk` `partial`（`surface=12, blocked=13`），`monitor` 与双杯均为 `blocked`（`25` 点）。
3. **阶段 3（遮挡后双杯重现，`t=30.0 s`）**：`mem.assess_sites` 诚实返回 `state="uncertain_lookalike"`（`confidence=0.65`, `color_sim=0.9737`, `extent_ratio=0.9125`, `distance_m=0.38`），给出 `disambiguation.action="inspect_alternate_view"`、`requires_authorization=true`、`blocked_snapshots=["snap_02"]`。
4. **阶段 4（授权后 P2 建议视角）**：利用遮挡前 `326` 个蓝标三维点估计法向并避开后墙（`y>=1.07 m`）与屏风（`y=-0.25 m`），Top-1 建议位姿为 **`(-0.145, 0.845, 1.18)`**（`yaw=-1.5708`, `score=0.67252`, `gain=0.98614`, `occlusion_escape=0.97481`, `mark_vis=0.99999`, `travel_m=1.8653`, `reason="opposite_occlusion_mark_aligned"`, `requires_authorization=true`）。
5. **阶段 5（在 P2 Top-1 位姿实时渲染 MuJoCo 4.0.1）**：
   - **未互换（`stay`）**：`stay_blue_px_left = 340`，`stay_blue_px_right = 0`；
   - **暗中互换（`swap`）**：`swap_blue_px_left = 0`，`swap_blue_px_right = 280`；
   - P1 背面视角方向同步记录为 `['right_of']`。
6. **阶段 6（真实空桌判空与前沿重排，`t=50.0 s`）**：移除左杯渲染空桌面后，深度复查给出 `clear`（`through=25`），`cup_L` 活跃关系边从 `as_of=15.0` 的 **`4` 条** 精确撤回至 **`0` 条**；`rank_frontiers_with_memory` 将邻近支撑桌面 `f_neighbor_desk_b` 排至 Top-1（`score=0.98267`, `memory_delta=+0.33267`, `relocation_near_support`），走廊 `f_bare_corridor` 次之（`0.89937`, `relocation_halo`），已判空桌面 `f_cleared_desk_a` 降至末位（`0.35`, `memory_delta=-0.45`, `refuted_clear_site`）。

| OpenCLIP `ViT-B-32` (`7×7` 空间 token，离线权重) 对比 | `cls_cos` | `lab_bhattacharyya` | `patch_mnn_frac` | `patch_mnn_sim` | `mnn_count` |
|---|---:|---:|---:|---:|---:|
| 正面初始左 vs 右（`front_left_vs_right`） | `0.9841` | `0.9755` | `0.4667` | `0.9275` | `21` |
| P2 背面 `stay` 左 vs 右（`nbv_back_stay_left_vs_right`） | **`0.9125`** | **`0.9022`** | **`0.3061`** | **`0.8864`** | `15` |
| P2 背面左位 `stay` vs `swap`（`nbv_back_left_stay_vs_swap`） | `0.9538` | `0.9952` | `0.8776` | `0.975` | `43` |
| P2 背面右位 `stay` vs `swap`（`nbv_back_right_stay_vs_swap`） | `0.9682` | `0.9962` | `0.898` | `0.9776` | `44` |

> **边界提示**：上述 `stay` vs `swap` 整杯裁剪中蓝标面积占比较小，因此 `lab_bhattacharyya` 仍达 `0.9952` / `0.9962`，而局部分辨由显式标记像素（`340/0` vs `0/280`）与 OpenCLIP 空间 patch MNN / CLS 联合捕获；仍基于 MuJoCo 4.0.1 与离线 OpenCLIP `ViT-B-32` 权重，尚未在实体机器人或 DINOv3 真机权重上验证。

### 6.3 回归测试说明

除 P0/P1/P2 新测试与全部 6 组 Codex 契约测试（`test_memory_interaction.py`、`test_memory_crops.py`、`test_region_recall.py`、`test_visual_episodes.py`、`test_visual_notes.py`、`test_scene_changes.py`）通过外，在扩大回归检查中观察到 1 项与本轮改动无关的已有失败：`tests/decision/test_incidental_memory.py::test_known_object_approach` 中 `GoalResolver` 对中文指令 `"帮我找笔记本电脑"` 返回 `path=slow confidence=0.000 candidates=0` 并停留在 `RESOLVING`（而同一用例中 `world_memory.snapshots` 与 `world_memory.recall('帮我找笔记本电脑')['evidence']` 均已正常记录/返回 `laptop`）。
