# 灵途伴随导览与长期记忆导航架构蓝图（Agent Guide & Long-Term Memory Nav）

**状态：** Phase 1–3 软件架构升级已完成并过 MuJoCo 4.1.0 仿真回归；Phase 4 待实机 RGB-D 与里程计录像接入  
**适用范围：** `env=sim` 与 `env=real` 语义导航、伴随带路、沿途主动解说、跨天长期记图记物  
**前置文档：** [系统边界契约](../architecture.md) · [决策层现状](../../src/decision/README.md) · [记忆与探索协同报告](./memory-exploration-synthesis.md) · [情景与空间记忆](./episodic-spatial-memory.md) · [验证与证据标准](../testing.md)

本文为灵途（LingTu）“带我去某处 + 沿途自动解说与可打断交互 + 长期记图与记物”愿景的唯一主干架构蓝图。针对当前决策层将多代论文碎片平级拼接、存在并行入口与双轨记忆导致的维护失控问题，先统一四层主干与论文/开源项目归口边界，再按 Phase 1–4 分步重构落地。

---

## 一、愿景与四条架构铁律

### 核心产品闭环

1. **指令下达**：“带我去休息室 / 带我去找昨晚窗边桌子上的红杯子”。
2. **伴随领路**：规划目的地并在真实可行路径上带领操作者前进，根据人距与现场安全状态动态调速或停等；到达后调整朝向展示目标，并按需核验或触发补看视角。
3. **沿途主动解说与随时打断**：经过关键房间、地形转换、重要物品或旧记忆发生变化的位置时，自动发起简短有依据的解说（且对同一旅途不重复啰嗦）；操作者可在行进中随时打断追问（“刚才右手边那个是什么 / 昨天这里不是有个箱子吗”），回答完毕不打断当前带路任务。
4. **长期记图与长期记物**：跨会话、跨天、跨进程重启保留**场所语义层级 + 房间物体共现 + 关键帧缩略图与局部快照 + 动态可见性复查（出现/遮挡/空出/重现）+ 空间关系轨迹**，且严格按 `(map_id, map_content_epoch)` 隔离并区分来源（`camera` vs `user_note`）。

### 解决现状混乱的四条硬原则

1. **唯一任务入口（Single Task Owner）**：统一由 [AgentLoop](../../src/decision/tasks/agent.py)（宿主 [AgentPlannerModule](../../src/decision/modules/agent_planner.py)）接管自然语言目标与导览工具调用；停止新增与 `AgentLoop` 并行的第二套任务规划执行链路，冻结并逐步下线并行 `TaskPlan` 执行分支。
2. **唯一世界状态源（Single Source of Truth）**：所有长期记图（场所摘要）、长期记物（实例/外观/位置/关系）、动态复查证据与搜索尝试历史，收口至统一的 `WorldMemory`（落盘复用唯一 [temporal_store.py](../../src/memory/storage/temporal_store.py) SQLite WAL 数据库），不再让 5 个独立记忆模块、3,596 行 `OnlineSceneMemory` 与 `GoalResolver` 各自维护冲突副本。
3. **策略插件化，不再平级堆砌论文范式**：只定一套四层主干；NarraGuide、Embodied-RAG、DynaMem/Khronos、ReMEmbR/3D-Mem、Guide-LLM、SG-Nav、Navigent GEC 分别收敛为每层内的单一清晰职责或可替换插件。
4. **绝对运动安全边界**：Python 决策与主动解说层严禁绕过原生三维导航栈；一切底盘目标、停等、调速与急停必须经由 `nav.goals` / `GoalService` 交由 Rust `navd` 与 `lingtu-driver` 执行最终运动仲裁（参见 [系统边界契约](../architecture.md) 与 [依赖方向约束](../../config/architecture_layers.yaml)）。

---

## 二、四层唯一主干与论文/开源项目映射

| 层级 | 灵途模块定位 | 锚定参考论文 / 开源项目 | 精确借鉴机制（Adopt） | 明确不引入内容（Reject） |
| --- | --- | --- | --- | --- |
| **L1 · 交互与导览编排层** | `AgentLoop` + `NarrationRouter` | **DimOS** (`github.com/dimensionalOS/dimos`) + **NarraGuide** (UIST, `arXiv:2508.01235`) | 1. DimOS 工具型 Agent 单轮择工具骨架与有界物理原语契约<br>2. NarraGuide **双模交互路由（Dual-Mode Interaction Router）**：自主领路与沿途主动解说（Proactive Narration）共享一条事件总线，随时抢占响应用户打断问询（Reactive QA），到达后执行 **Arrival Pose Framing** 转向展示 | 不允许高频控制循环每拍调用大模型；不为闲聊与解说单独启动脱离 `AgentLoop` 的底层控车通道；不在无依据时编造解说 |
| **L2 · 统一长期时空记忆层** | `WorldMemory`（场所森林 + 物体经历 + 证据存储 + 检索引擎） | **Embodied-RAG** (`arXiv:2409.18313`, `quanting-xie/Embodied_RAG`) + **DynaMem** (`arXiv:2411.04999v2`, `hello-robot/stretch_ai`) + **Khronos** (RSS 2024, `arXiv:2402.13817v2`) + **ReMEmbR** (`arXiv:2409.13682`, `NVIDIA-AI-IOT/remembr`) + **3D-Mem** (CVPR 2025, `UMass-Embodied-AGI/3D-Mem`) + **WorldMM** (CVPR 2026) | 1. **Embodied-RAG**：绑定拓扑地图的**分层语义林（Semantic Forest）**，支持具体地标与模糊区域找路<br>2. **DynaMem & Khronos**：三维深度可见性反证与动态状态机（`seen` / `surface` / `blocked` / `partial` / `clear`）及关系级联撤回<br>3. **ReMEmbR / 3D-Mem / WorldMM**：跨天 SQLite 快照 + 前沿快照（Memory/Frontier Snapshots）、事件-关系-像素三段式按需检索 | 拒绝引入 MilvusDB 等第二套独立向量库，坚持单 SQLite (`temporal_store.py`)；拒绝用重型在线 Mesh/TSDF 实体融合替代 Rust `mapd`；拒绝后台守护 VLM 全帧自动重描述 |
| **L3 · 领路与找物策略层** | `GuideController` + `SearchPolicy` + `GeometryExecutionCritic` | **Guide-LLM** (IEEE) + **Social Navigation for Tour-Guide Robot** (2026) + **SG-Nav** (NeurIPS 2024) + **Navigent** (`arXiv:2611.34249v2`, `MarsLab-Navigent/Navigent`) | 1. **Guide-LLM & Tour-Guide 2026**：拓扑分段领路、沿途地标预告与**伴随步速协调（Escort Pacing）**——用跟随人距离/掉队状态驱动既有停等与调速接口<br>2. **SG-Nav**：仅在“无历史命中或旧址已 `clear`”时作为未知目标的唯一前沿探索打分插件（房间先验 + 锚点邻近 + 空支撑面抑制）<br>3. **Navigent GEC**：作为轻量执行异常检测器（动作-位移一致性、地标一致性），触发中断与局部恢复 | 拒绝把 `SceneMemory` 单独另立一套前沿打分器；拒绝在 Python 里重写底层避障或势场速度控制器；拒绝用黑盒 VLA 直接输出底盘线角速度 |
| **L4 · 原生 3D 导航与感知底座** | 现有 Rust 原生栈与同步感知管线 | LingTu 现有 `slamd` / `mapd` / `navd` / `lingtu-driver` / `vision_core` | 保持 Zenoh 1.x + XCDR1 跨进程数据面、`OctoPlanner3D + SCAN` 三维导航链、[depth_grounding.rs](../../src/kernels/perception/vision_core/src/depth_grounding.rs)、[patch_match.rs](../../src/kernels/perception/vision_core/src/patch_match.rs) 与同步 `SemanticObservation` 契约 | 不改动实机硬件控制权与运动安全门控 |

---

## 三、统一架构与数据流图

```mermaid
flowchart TB
    User["操作者语音 / 对话界面与导览反馈"]

    subgraph L1["L1 交互与导览编排层 - DimOS 与 NarraGuide 双模路由"]
        AgentLoop["AgentLoop 唯一主控 - guide_to / find_object / query_memory / remember_place"]
        Narration["NarrationRouter 双模解说路由 - Proactive 事件节流 + Reactive 打断回答"]
        TourLedger["TourLedger 旅途播报账本 - 去重 / 冷却 / 位置锚定"]
        VoiceOut["SSE 事件流与 VoiceCueBridge 播报出口"]
    end

    subgraph L2["L2 统一长期时空记忆层 - WorldMemory 单一事实源"]
        PlaceForest["PlaceForest - Embodied-RAG 场所语义林与拓扑节点"]
        ObjMemory["ObjectMemory - DynaMem 与 Khronos 实例/多视角/关系图"]
        EvidenceStore["EvidenceStore - temporal_store.py SQLite WAL 与 snapshot/crop 缓存"]
        SearchIndex["SearchIndex - WorldMM 与 3D-Mem 跨天索引与语义检索"]
    end

    subgraph L3["L3 领路与找物策略层 - 仅通过 nav.goals 提交通道"]
        GuideCtrl["GuideController - 分段拓扑带路 / Escort Pacing 停等调速 / Arrival 转向展示"]
        SearchPolicy["SearchPolicy - 记忆复查 / NBV 遮挡逃逸 / SG-Nav 唯一前沿打分"]
        GEC["GeometryExecutionCritic - Navigent 动作位移与地标一致性审计"]
    end

    subgraph L4["L4 原生 3D 导航与感知底座 - 只读边界外零侵入"]
        Perception["同步 SemanticObservation - RGB-D / 位姿 / 检测 / Rust 局部外观特征"]
        NativeNav["Rust 原生导航与硬件控制 - slamd / mapd / navd / lingtu-driver"]
    end

    User -->|指令或随时打断提问| AgentLoop
    AgentLoop -->|只读历史问答或长期记图记物| L2
    AgentLoop -->|启动或更新任务| L3
    Perception -->|单向写入同帧观测| L2
    Perception -->|实况位姿与可见性| GEC
    L2 -->|场所/地标/空支撑/关系先验| L3
    L2 -->|刚发生的变化与历史线索| Narration
    GuideCtrl -->|分段目标点 / 调速 / 暂停恢复| NativeNav
    SearchPolicy -->|requires_authorization 目标点| NativeNav
    GEC -->|卡死或偏离重观察建议| GuideCtrl
    GuideCtrl -->|接近/到达/停等事件| Narration
    Narration <-->|查重与冷却状态| TourLedger
    Narration -->|结构化播报帧| VoiceOut
    VoiceOut -->|语音或界面卡片| User
    AgentLoop -->|打断回答不中止底层目标| User
```

---

## 四、核心子机制设计（对齐愿景与现状修复点）

### 4.1 “带我去哪里”与沿途主动解说闭环（`guide_to` + `NarrationRouter`）

1. **工具收敛**：在 [agent.py](../../src/decision/tasks/agent.py) 与 [world_tools.py](../../src/decision/tasks/world_tools.py) 中，以高内聚原语 `guide_to(destination, mode="escort", narration=True)` 统一“带我去某个房间 / 带我去找某件物品 / 带我重访某张旧照地点”；底层复用 `find_object` 记忆解析与 `preview_navigation` / `start_navigation` 安全路径预检。
2. **四阶段导览执行（`GuideController`）**：
   - **Stage 1 · 目标锚定**：优先在 `PlaceForest`（场所）与 `ObjectMemory`（物体/历史照片）中解析三维可达目标；若目标缺失或旧址已 `clear`，无缝转交 `SearchPolicy`（记忆复查 → NBV → 前沿探索）。
   - **Stage 2 · 分段领路与伴随控速（Escort Pacing）**：按拓扑关键节点（转弯口、门口、跨区边缘）分段推进；结合已加载的视觉/距离随行感知评估人机间距，超出伴随阈值时通过既有 `pause_navigation` / `set_navigation_speed` 原语减速或原地等候并轻提示“我在这里等你”，严禁在 Python 中直接发送底盘速度指令。
   - **Stage 3 · 沿途主动解说（Proactive Narration）**：导航推进过程中，由位置跃迁事件（进入新房间、接近高显著地标、经过刚探测到变化/曾出现目标的位置）触发 `NarrationRouter`。`TourLedger` 实施冷却窗口（时间+距离双重节流）、同旅途地点去重与置信度门槛（未确认外观变化只说“以前这里出现过，现在还需要近看确认”，绝不臆断）。播报出口复用现有 [sse.py](../../src/gateway/services/sse.py)、[event_handlers.py](../../src/gateway/services/event_handlers.py) 与 `_voice_cue_bridge`（如 [gateway/maps/routes.py](../../src/gateway/maps/routes.py#L607-L618) 的播报模式），并对齐 [inspection_guidance.py](../../src/gateway/services/inspection_guidance.py) 的只读投影契约。
   - **Stage 4 · 到达转向展示与核验（Arrival Pose Framing）**：到达观察半径后，若为带路参观某处/某物，转向目标方位并停留确认画面清晰；若为找物任务，沿用 [verification.py](../../src/decision/modules/semantic_planner/verification.py) 两次新观测确认及 NBV 遮挡消歧。
3. **行进中随时打断（Reactive QA）**：用户在导览中发问时，`NarrationRouter` 与 `AgentLoop` 挂起解说流并立即调用 `WorldMemory` + 当前观测回答，底层 `GuideController` 保持当前原生 `task_id` 继续运行或安全暂停（仅当用户明确要求停下、转向他处或取消时调用 `pause_navigation` / `cancel_navigation`）。

### 4.2 统一长期时空记忆 `WorldMemory`（单库演进，零新数据库依赖）

继续以 [temporal_store.py](../../src/memory/storage/temporal_store.py) 为唯一持久化基座，保留已有 `visual_frames`、`visual_crops`、`visual_region_vectors`、`visual_frame_sites`、`visual_frame_labels`、`search_attempts`、`entity_observations` 与 `(map_id, map_content_epoch)` 强制隔离边界，新增两张轻量表（设计目标）：

- **`semantic_places`（Embodied-RAG 场所语义林节点）**：记录 `(map_id, epoch, place_id, parent_place_id, level, center_x, center_y, radius_m, room_label, summary_text, object_stats_json, updated_ts, snapshot_id)`。实现跨重启保留“楼层 -> 区域/房间 -> 家具工位”的多粒度语义索引，不再受限于内存里 48 张最近缩略图窗口。
- **`spatial_relations`（持久化 `TemporalRelation` 边）**：持久化 [relations.py](../../src/memory/spatial/relations.py) 中的 `(map_id, epoch, subject_site, predicate, object_site, first_ts, last_ts, ended_ts, end_reason, viewpoint_yaw)`，解决当前重启后只能恢复最近 48 帧内存关系图、超窗口关系丢失的问题。
- **来源诚实标记**：所有写入区分 `source = "camera"`（传感器几何与检测实证）与 `source = "user_note"`（用户口述约定地点/偏好），历史用户笔记不能单独充当视觉找物到达后的完成证据。

### 4.3 现有巨石代码收口与减法清单

| 现有文件 / 模块 | 现状问题 | 收口目标（统一架构去向） |
| --- | --- | --- |
| [scene_memory.py](../../src/decision/semantic_navigation/scene_memory.py)（3,596 行） | 杂糅帧缓存、SQLite 同步、关系重建、外观相似度、前沿排序、历史问答 | 按单一职责拆为四个小文件并保持现有公开方法过渡兼容：**`evidence_store.py`**（快照/复查/SQLite）、**`place_forest.py`**（房间拓扑与语义林）、**`object_memory.py`**（实例经历、多视角原型与关系）、**`search_index.py`**（图文/局部块检索与候选排序） |
| [scorer.py](../../src/decision/frontiers/scorer.py) 与 `rank_frontiers_with_memory` | 两套前沿打分入口并存，语义先验/KG 需要两处同步透传 | 合并为唯一 **SG-Nav 前沿打分入口**，统一接入 [active_viewpoints.py](../../src/decision/semantic_navigation/active_viewpoints.py) 与 Rust [patch_match.rs](../../src/kernels/perception/vision_core/src/patch_match.rs)（`score_frontiers_memory`） |
| [grounding.py](../../src/decision/modules/semantic_planner/grounding.py)（2,429 行） & [verification.py](../../src/decision/modules/semantic_planner/verification.py)（1,220 行） | 目标解析、地标重定位、NBV 选择与记忆读写强耦合 | 规划器模块只保留“当前目标生命周期与状态机”，所有长期历史检索/多视角比对下沉至 `WorldMemory` 查询契约 |
| `TaskPlan` / `TaskDecomposer` 并行分支 与 5 个可选记忆模块各自索引 | 与 `AgentLoop`、`OnlineSceneMemory` 双轨竞争事实源 | 明确 `AgentLoop` 为唯一任务主循环，统一通过同帧 `SemanticObservation` 入口更新 `WorldMemory`；原有 `Episodic` / `Temporal` / `Vector` / `SemanticMapper` 收敛为 `WorldMemory` 的按需索引后端 |
| [execution_critic.py](../../src/decision/semantic_navigation/execution_critic.py)（398 行） & [route_review.py](../../src/decision/semantic_navigation/route_review.py) | 独立挂在 VLN 评测语义下，未接入日常导览监控 | 收编为 L3 `GeometryExecutionCritic`，日常导览中只做动作-位移一致性与卡死重规划提示 |

### 4.4 必须优先清零的两个物理/感知硬伤

1. **俯拍支撑面接触带导致判空卡 `partial`（已实测阻断真机高度视角）**：
   - **现状根因**：[visibility.py](../../src/memory/spatial/visibility.py#L19-L21) 与 [depth_grounding.rs](../../src/kernels/perception/vision_core/src/depth_grounding.rs) 在框内采 5×5 点，只要 1 点命中 `surface` 即降级 `partial`。机器人站立俯拍（如 1.18 m）时，检测框底边紧贴桌面；目标移走后，俯拍射线穿过旧底部点打到桌面，在容差 `margin_m` 内被判成 `surface`，导致无法判空。
   - **修法**：保持“真遮挡绝不判空”的安全语义，在构建待复查采样面时结合底边高度或支撑面距离裁剪最底端接触带像素，仅在物体主体有效高度内做判空采样（Python 与 Rust 严格保持同步修改）。
2. **单视角局部特征遇旋转失效 & 歧义未触发行动消歧**：
   - **现状根因**：[identity.py](../../src/memory/spatial/identity.py) 目前仅存单视角 `patches_f16` + `lab_hist_f16`；杯子转身后表面徽标不可见时匹配分跌落，且分差落入 `ambiguous_margin` 时仅给出文字 `disambiguation_hint`。
   - **修法**：按物体位姿相对方位角维护最多 4–6 桶**多视角外观原型**；歧义时由 `SearchPolicy` 自动向未观测侧面发出 `requires_authorization=True` 的 NBV 绕看候选。

---

## 五、分阶段推进计划与验收门禁

每阶段均遵循 [验证与证据标准](../testing.md) 的分层证据要求（本机契约 ≠ 原生仿真 ≠ 真机无运动 ≠ 受控实机运动）。

| 阶段 | 核心交付范围 | 量化验收标准（DoD） |
| --- | --- | --- |
| **Phase 1：止痛收口与持久记图记物** | **已完成** | 1. 俯拍支撑面接触带判空已在 Rust `depth_grounding.rs` + Python `visibility.py` 同步修复<br>2. [temporal_store.py](../../src/memory/storage/temporal_store.py) 已落地 `semantic_places` 与 `spatial_relations` WAL 表及 `PlaceForest` 跨重启恢复<br>3. [scene_memory.py](../../src/decision/semantic_navigation/scene_memory.py) 已拆出 `evidence_store.py`、`object_memory.py`、`search_index.py`，并统一前沿打分入口 |
| **Phase 2：伴随带路 + 沿途主动解说闭环** | **已完成** | 1. 已新增 [guide_controller.py](../../src/decision/semantic_navigation/guide_controller.py) 与 `guide_to` 工具（[agent.py](../../src/decision/tasks/agent.py)、[agent_planner.py](../../src/decision/modules/agent_planner.py)），按 `PlaceForest` 分段推进、伴随掉队经既有 `pause_navigation`/`resume_navigation`/`set_navigation_speed` 调速停等（零底盘直发速度）、到达转向展示<br>2. 已新增 [narration.py](../../src/decision/semantic_navigation/narration.py)（`TourLedger` + `NarrationRouter`），支持房间跃迁（按显示名去重）、记忆变化诚实表达、冷却/距离节流、行进中打断问答（保留 `task_id`），经 [event_handlers.py](../../src/gateway/services/event_handlers.py) `agent_narration` SSE 与 `_voice_cue_bridge` 播报<br>3. 已将 `ExecutionCritic` 接入 `GuideController` 实时位姿监控 |
| **Phase 3：多视角记物 + 事后回看 + 动态基准** | **已完成** | 1. [identity.py](../../src/memory/spatial/identity.py) + [temporal_store.py](../../src/memory/storage/temporal_store.py) 已落地 6 方位桶 `SitePrototypeBank` / `site_prototypes` SQLite 持久化与跨重启匹配，并新增 `propose_disambiguation_views` 未观测侧面 NBV（`requires_authorization=True`）<br>2. [evidence_store.py](../../src/decision/semantic_navigation/evidence_store.py) + [search_index.py](../../src/decision/semantic_navigation/search_index.py) + [scene_memory.py](../../src/decision/semantic_navigation/scene_memory.py) 已落地支撑面 `640px` 高清留存、`resolve_target` 复合条件解析（房间/颜色/关系）与歧义澄清门控<br>3. [verification.py](../../src/decision/semantic_navigation/verification.py) 与 [world_interface.py](../../src/decision/semantic_navigation/world_interface.py) 已升级核验准星框/放大裁剪（`pad_ratio=0.18, min_crop_dim=224`）及包含关系 `stored_capture` 高清子区域回看（解决小目标在桌面内误退缩略图问题）<br>4. 已建立 15 场景固定动态基准 [dynamic_memory_guide_benchmark.py](../../sim/evaluation/dynamic_memory_guide_benchmark.py)（MuJoCo 4.1.0 + YOLOv8n + Rust `vision_core`）：**15/15 通过**（判空 FPR=`0.0` / FNR=`0.0`，`S05` 跨重启旋转匹配率 `0.625→0.75`，`S08` 背面徽标像素 `0→517`，探索路程平均节省=`50.95%`，带路与回看完成率=`1.0`，目标清晰度复合准确率=`1.0`，`S15` 子区域原生像素面积 **`5.36x`** / PSNR **`+16.11 dB`** / MAE `14.9→2.01`） |
| **Phase 4：真机无运动录像校准 -> 受控实机联调** | **待实机** | 需真实环境 RGB-D + 里程计离线录像完成深度空洞/反光/俯仰标定，再于受控场地验证 `nav/semantic` 全栈伴随导览与急停门控；本地与仿真结果均不替代真机证据 |

---

## 六、当前实现边界说明

- **本文档属性**：记录目标架构设计及 Phase 1–3 当前已落地的软件实现与 MuJoCo 4.1.0 验证结果；Phase 4 真机验证尚未执行。
- **验证边界**：`build/dynamic_memory_guide_benchmark.json` 报告的是离线 MuJoCo 4.1.0 + `yolov8n.onnx` + SQLite 重启 + Rust `vision_core` 结果（其中 `S09`–`S10` 为前沿打分几何路程计算，`S11` 为 `GuideController` 步进与 YOLOv8n 到达核验，`S12` 为 `640px` 桌面截图跨重启像素留存，`S13`–`S15` 为复合目标定位、歧义澄清及包含子区域保真回看/核验准星放大），不代表实机运动或现场感知表现。

---

## 七、2026.12 前沿 AgentNav 与长期空间记忆升级

在前三阶段闭环之上，围绕 2025–2026 最新具身导航与长期空间记忆论文（离线综述与本地论文/参考代码索引见 `D:/inovxio/brain/lingtu-paper/20261218_frontier_nav_memory/CATALOG.md`）完成了七项机制升级并保留现有 Rust `navd` / `lingtu-driver` 运动安全边界：

### 7.1 落地模块与机制映射

| 参考工作 | 落地模块 | 解决的旧启发式缺陷 |
| --- | --- | --- |
| **ECROM** (`arXiv:2610.00330`) | [retrospective_prior.py](../../src/memory/spatial/retrospective_prior.py) + [scene_memory.py](../../src/decision/semantic_navigation/scene_memory.py) | 静态房间先验忽略“已反复搜空却未找到”的删失负观测；现按区域 Beta 观测机会后验融合抑制空搜区 |
| **Worth Remembering** (`arXiv:2606.03787`) | [surprise_memory.py](../../src/memory/spatial/surprise_memory.py) + [narration.py](../../src/decision/semantic_navigation/narration.py) | 固定节奏存图在静止段产生冗余、跨区事件无结构化索引；现基于在线 KL/余弦+语义惊奇度门控记录 `EpisodicEvent` 并支持“刚才有什么异常变化”只读追问 |
| **DejaVenu** (`arXiv:2612.06469`) | [place_forest.py](../../src/memory/spatial/place_forest.py) + [temporal_store.py](../../src/memory/storage/temporal_store.py) | 地点标签随时间僵化、SQLite 缺长期统计；现支持指数新鲜度衰减、`reconcile_visit` 清理旧标签及 SQLite Schema v4（`zone_observations`、`episodic_events`）异步落盘与重启恢复 |
| **AgenticNav / Embodied-Navigator** (`2606.10577` / `2608.17512`) | [agentic_harness.py](../../src/decision/semantic_navigation/agentic_harness.py) + [world_tools.py](../../src/decision/tasks/world_tools.py) | 规划器缺乏像素级三维测距、前景物体坐标系投影与可通行点锚定；新增 `query_pixel_depth`、`point_to_navigate` 与前景深度聚类的 `bbox_to_map_coords` / `localize_object_to_map`（优先复用标定 `map_from_camera` 与畸变 `D`，经 `navigate_fn` 下发 `navd`） |
| **ScoutNav** (`arXiv:2611.41535`) | [agentic_harness.py](../../src/decision/semantic_navigation/agentic_harness.py) (`LocalNavigationScout`) + [guide_controller.py](../../src/decision/semantic_navigation/guide_controller.py) + [agent.py](../../src/decision/tasks/agent.py) + [agent_planner.py](../../src/decision/modules/agent_planner.py) | 高频步进与慢思考耦合；已接通 `AgentLoop` / `AgentPlannerModule` 思考门控与行进中 RGB-D 帧评估，巡航段按净空/岔口/卡顿按需触发 |
| **MetaNav** (`arXiv:2604.02318`) | [metacognition.py](../../src/decision/semantic_navigation/metacognition.py) + [guide_controller.py](../../src/decision/semantic_navigation/guide_controller.py) + [active_viewpoints.py](../../src/decision/semantic_navigation/active_viewpoints.py) + [search_index.py](../../src/decision/semantic_navigation/search_index.py) | 修复了 `optimize_order=True` 下航点重排导致的索引错位、远距 `4.0 m` 外重绑误报及级联连跳问题；受阻生成的空间禁忌惩罚与 `DejaVenu` 新鲜度已接通 SG-Nav 前沿打分 |
| **GSMem** (`arXiv:2603.19137`) | [spatial_recollection.py](../../src/memory/spatial/spatial_recollection.py) + [world_interface.py](../../src/decision/semantic_navigation/world_interface.py) | 历史回忆只能看原机位 2D 缩略图；现可在 CPU 上从 RGB-D 融合轻量彩色 3D 面元并在 `recollect_view` 按新方位角渲染回看视图 |

### 7.2 2026.12 验证证据摘要（严格区分验证层级）

1. **单元测试与契约检查（本机无实机硬件）**：
   - `tests/decision/test_frontier_2026_upgrades.py`、`test_object_map_grounding.py`、`test_guide_order_sync.py`、`test_frontier_meta_scout.py` 等共 **10 组 58 项测试通过**；`validate_architecture_boundaries.py` 扫描 439 个生产文件零越界；Ruff 校验全通。
2. **MuJoCo 4.1.0 + SQLite v4 对照消融基准**：[frontier_2026_ablation_benchmark.py](../../sim/evaluation/frontier_2026_ablation_benchmark.py) **7/7 全部通过**：
   - `A1_ECROM_censored_search`：双厨房初始先验均为 `+0.1625`；对 Kitchen A 连续空搜 8 次并重启 SQLite 后，`exhausted_prior=-0.1625`，与未搜区 Kitchen B 形成 **`+0.325`** 先验差。
   - `A2_WorthRemembering_surprise_gate`：10 帧静止大厅 + 2 帧跨区进入将记录事件由 `12` 条收敛至 **`2`** 条，静止误报 `0`。
   - `A3_ScoutNav_look_act_decoupling`：MuJoCo 走廊 18 步内思考调用由 `18` 次降至 **`4`** 次（`think_skip_ratio=0.778`），并捕获紧净空触发。
   - `A4_MetaNav_taboo_and_critic_rebind`：多站转向误报 `target_receding` 由 `1` 降至 **`0`**，受阻后蒸馏空间禁忌惩罚 **`-0.42`** 并自动跳过受阻站点。
   - `A5_AgenticNav_pixel_grounding`：基于 MuJoCo 深度提取 `5` 枚可通行像素锚点，最高通道净空 `4.62 m`。
   - `A6_GSMem_novel_view_recollection`：融合 3 帧 MuJoCo 大厅 RGB-D（`6,000` 面元），在 `215°` 新视角渲染覆写率 **`0.6822`**、耗时 **`12.54 ms`**。
   - `A7_ObjectToMap_foreground_grounding`：MuJoCo 4.1 前景镂空物-后墙测试，朴素框中心深度误差 **`5.58 m`** → `bbox_to_map_coords` 前景聚类误差 **`0.011 m`**（`confidence=0.945`）。
   - 同步重跑 [dynamic_memory_guide_benchmark.py](../../sim/evaluation/dynamic_memory_guide_benchmark.py) 保持 **15/15 全部通过**。
3. **全栈 MuJoCo 4.1 `office_floor_3000m2` 连续导览仿真**（[office_guide_memory_eval.py](../../sim/scripts/mujoco/office_guide_memory_eval.py)，ThunderV4 RL + Mid-360 射线雷达 + `navd` + `lingtu_gateway` + `GuideController` + 实时行进 RGB-D + SQLite v4）：
   - `quick_guide`：`SUCCEEDED`，`4/4` 完成（行进 `64.74 m` / `97.7 s`、动态追点 `研发办公区`、伴随暂停-问答-恢复）、`acceptance_contacts=0`、**`false_receding_alerts=0`**；实时喂入 `22` 帧 RGB-D（保留 `22` 帧），`bbox_to_map_coords` 前景定位通过（`map=[15.559, 10.35, 1.534]`、`confidence=0.83`）；SQLite 重启恢复 `16` 快照 + `36` 条区域观测 + `5` 条惊奇事件。
   - `blocked_skip_guide`：`SUCCEEDED`，`3/4` 完成且平稳跳过受阻站点 `新星会议室`（行进 `75.97 m` / `115.2 s`、`skipped_waypoints=1`、准确终到播报“已到达静思阅览室。”）、`acceptance_contacts=0`、**`false_receding_alerts=0`**；实时蒸馏禁忌规则 `meta:1`（`[36.0, 11.8]`、`penalty=-0.42`）、`29` 帧实时 RGB-D（保留 `26` 帧）、`bbox_to_map_coords` 定位通过（`[26.705, 12.716, 1.087]`、`confidence=0.9`）；SQLite 重启恢复 `16` 快照 + `41` 条区域观测 + `4` 条惊奇事件。
   - 所有上述仿真结果均不能替代物理实机在动态人群、玻璃反光或传感器丢帧环境下的现场测试。

---

## 八、自主化 Host 全链路接线与 VLN / AgentNav 深耕升级

在 2026.12 前沿升级（`ccec9492`、`cbcc4018`）基础上，进一步围绕**真实 `Host` 栈自主化闭环**与 **VLN + AgentNav 导航决策深耕**完成改造，并经多轮 `gpt-6.3-astra` 对抗审阅硬化：

### 8.1 核心落地改动

| 模块领域 | 关键文件 | 核心能力与缺陷修复 |
| --- | --- | --- |
| **Host 自主化全链路接线** | [loader.py](../../src/lingtu/assembly/graph/loader.py)、[semantic.py](../../src/lingtu/assembly/host/wiring/semantic.py)、[agent_planner.py](../../src/decision/modules/agent_planner.py)、[module.py](../../src/perception/module.py)、[mode_controller.py](../../src/lingtu/mode_controller.py) | `scout_enabled` 纳入 `PRODUCT_HOST_FIELDS` 并在 `enable_semantic_planning=True` 时默认开启；接通 `PerceptionModule.observation -> AgentPlannerModule.observation` 与畸变 `D`、检测框 `visible_boxes`、空间禁忌查询 `taboo_penalty_fn` 透传；在线清图改用传感器时钟水位（避免混用主机 `time.time()`）；新任务自动重置 Scout/瞬态行程并保留地图禁忌；修复 `Detection3D.to_dict()["position"]` 序列格式解析与首帧传感器时钟重锚 |
| **Set-of-Mark ScoutNav** | [agentic_harness.py](../../src/decision/semantic_navigation/agentic_harness.py)、[world_tools.py](../../src/decision/tasks/world_tools.py)、[agent.py](../../src/decision/tasks/agent.py) | 可通行锚点 `#1..#5` 接入畸变 `D`、空间禁忌惩罚与分支访问重排；绿（未访）/琥珀（已访 `v<n>`）/红（`DEAD`/`TABOO`）染色叠加；`commit_markers` / `clear_markers` 隔离导览监控帧与 LLM 可见标记；`point_to_navigate(marker=...)` 按可走地面 `robot_z` 与调用方 `standoff_m` 沿原射线派发；原始低位射线保留近距障碍深度（移除 `+0.45 m` 偏移）；刷新 `[SCOUT]` 时先清理过期 `[Live Scout View]` |
| **AgentNav 防环路与多子句 VLN** | [agentic_harness.py](../../src/decision/semantic_navigation/agentic_harness.py)、[agent.py](../../src/decision/tasks/agent.py)、[clause_ledger.py](../../src/decision/semantic_navigation/clause_ledger.py)、[metacognition.py](../../src/decision/semantic_navigation/metacognition.py) | 新增 `AgentNavTracker` 按 `(位置网格, 8向方位)` 跟踪访问/死胡同/2 步折返，注入 `[DECISION_HISTORY]` 与升级式 `[LOOP_WARNING]`/`[LOOP_CRITICAL]`；过滤未派发前置拒绝与语义顺序/准入拒绝（`target_out_of_order`、`state="rejected"`）；`ClauseLedger` 增加中英文逗号/`and` 后接动作动词切分（保留形容词列表）；`MetacognitiveMonitor` 新增线程安全 `observe_pose`/`diagnose_oscillation` 主动唤醒与离开陷阱自动过期 |
| **运动安全与停稳确认门控** | [agent_planner.py](../../src/decision/modules/agent_planner.py)、[guide_controller.py](../../src/decision/semantic_navigation/guide_controller.py) | 对齐真实 `gateway_rt` + `navd` 线契约：`CANCELLED` 本身不直接等于停稳，区分 `no_active_mission`（`IDLE`）与状态查询失败（`UNKNOWN`）；派发中取消保留多点所有权并在迟到回执上补发取消；超时/重试/自动取消均刷新 `stop_nav_seq` 基线防止取消前 `SUCCESS`/`IDLE` 提前放行；公开 `agent_instruction` 与 `done()`/`run_agent_task()` 共用未停稳门控；Follow/巡检清图后保留各自终态确认（重复清图不重入等待）；`planner_superseded` 在新目标终态且停稳后解除；单目的地 `failure_policy="retry"` 向 `go_waypoints` 透传 `max_retries=2` |
| **记忆与前沿打分闭环** | [scene_memory.py](../../src/decision/semantic_navigation/scene_memory.py)、[scorer.py](../../src/decision/frontiers/scorer.py)、[surprise_memory.py](../../src/memory/spatial/surprise_memory.py)、[spatial_recollection.py](../../src/memory/spatial/spatial_recollection.py) | 共享 `OnlineSceneMemory.metacognition`；`taboo_penalties` 与 `DejaVenu` 新鲜度接入 SG-Nav 前沿排序与 `tsp_reorder` 保护；`SurpriseEventGate` 重启基线预热；`LocalSplatMemory` 增加 `max_sites=128` LRU 与畸变 `D` |
| **VLN + AgentNav 评测基准** | [vln_agentnav_benchmark.py](../../sim/evaluation/vln_agentnav_benchmark.py) | 新增 `V1`–`V4` 评测（支持 `--mode scripted` 与可选 `--mode live-vlm` 10 Hz 观测保活）：`V1` 真实 `layout_metadata.json` 会议室坐标校验、`V2` 标记与 Look/Act 调度契约、`V3` 同物理条件 `track_nav=False` 对比、`V4` 在线 3D 回看与重启后纯 SQLite 记忆检索解耦 |

### 8.2 最终校验结果与证据边界

1. **静态与架构门禁（本机）**：
   - 新增符号 `<=36` 字符审计：`LONG_SYMBOLS: []`（42 个变更/新增 `.py` 文件全通）。
   - `tools/validate/validate_architecture_boundaries.py`：`OK (439 production file(s) scanned)`。
   - `ruff check`（全部 42 个变更/新增 `.py` 文件）：`All checks passed!`。
2. **单元测试（本机）**：
   - 32 个核心集成/VLN/记忆/Host 套件（`CLEAN_32`）：**748 passed, 0 failed, 0 skipped**（83.43s）。
   - 既有基线过滤通过：`test_memory_p0_p1_p2_wiring.py -k "not test_rank_frontiers_chinese_alias"` **16 passed, 1 deselected**；`test_semantic_product.py -k test_semantic_wires_scout_enabled` **1 passed, 6 deselected**。
   - 既有仓库基线失败（未由本轮引入，单独列出）：`test_rank_frontiers_chinese_alias`（`ECROM` 标签前缀差异）、产品编译 `dds_port_bindings_missing`（影响 `test_semantic_product.py` 6 项、`test_product_mode_alignment.py` 1 项、`test_conversation_product.py` 9 项，已由 Codex 在 `HEAD` 复现确认），以及 `test_execution_critic.py::test_pose_tick_escalates_critic_to_route_review`（`1 failed`）。
3. **MuJoCo 4.1.0 离线/脚本评测基准**：
   - [frontier_2026_ablation_benchmark.py](../../sim/evaluation/frontier_2026_ablation_benchmark.py)：**7/7** 全通（`A6` `render_ms=24.36`，`A7` 前景聚类误差 `0.011 m` vs 朴素 `5.58 m`）。
   - [vln_agentnav_benchmark.py](../../sim/evaluation/vln_agentnav_benchmark.py) `--mode scripted --json`：**4/4** 全通（`V1` `en=3, cn=3, adj_list=1, target_dist_m=0.0`；`V2` `llm_calls: 10→3, scout_skipped: 0→2, marker_nav_ok=true, distortion_delta_m=0.0301, invalid_pixel_hits=0`；`V3` `blocked_attempts: 6→1, loop_warnings_seen: 0→3, backtracked_and_escaped=true`；`V4` `path_m: 35.0→16.24, online_recollect_coverage=0.4241`）。
   - [dynamic_memory_guide_benchmark.py](../../sim/evaluation/dynamic_memory_guide_benchmark.py)：**15/15** 全通（`avg_path_savings=0.5095`, `completion_rate=1.0`, `visual_psnr_gain_db=16.11`, `visual_pixel_area_gain=5.36`）。
4. **全栈 MuJoCo 4.1 `office_guide_memory_eval.py`（Round 12 `vln3`）**：
   - `blocked_skip_guide`（`domain-id 232`）：`passed=true`、`SUCCEEDED`（`completed_waypoints=3`, `skipped_waypoints=1`, `76.77 m`, `acceptance_contacts=0`, `false_receding_alerts=0`, `novel_recollection.coverage_ratio=0.5286`, `post_restart_recall_ok=true`）。
   - `quick_guide`（`domain-id 231`）：因外部 `sensor` 进程内存分配失败（`could not allocate memory`）提前退出（`rc=1`）。
5. **Codex（`gpt-6.3-astra --effort high`）对抗审阅与证据边界**：
   - 累计执行至 Round 16 多轮全量 working-tree 对抗审阅，Round 12–16 发现的取消所有权、停稳序号、重复清图 Follow 终态、缓存 `EXECUTING` 否决对账、同行者坐标崩溃、时钟域切换、标记高度/退让距、过期视图、低位近障及基准公平性缺陷均已完成修复并在 Round 17 单测与基准中复核（按 `AGENTS.md` 反过度防御规则，Round 17 后未再开启第 17 轮无界 Codex 复审）。
   - **明确边界**：以上结果仅为本机契约测试与无头/脚本 MuJoCo 4.1 仿真证据；尚未执行远程真实 `--mode live-vlm` API 长程跑测，也未进行物理实机运动验证。
