# 地图与规划四阶段处理流程（采集 → 存图 → 精修 → 规划）

**Status:** Current
**Audience:** Developers, Field Operators
**Runs on:** Local, Jetson

**核心原则**：在线实时链路与离线精修彻底切开。主程序只保留轻量、通用的感知/规划/控制核心；单张地图特有的脏点、融合人影、重影门洞、玻璃标注与多模态融合精修，放到阶段 3 由 Agent 或单图脚本隔离处理，**绝不为了救单张脏图让主程序膨胀**。

---

## 一、四阶段架构与流转

```mermaid
flowchart LR
    S1["1. 采集\n室内: LiDAR + IMU + 深度图\n室外: LiDAR + IMU + 深度图 + GPS/RTK"] -->|"原始点云 + 轨迹 + 深度关键帧\n(室外附 GNSS)"| S2["2. 存图\nSaveMap + PGO + map_audit"]
    S2 -->|"建图合格 / 已自动修复"| S4["4. 规划\nmls_core + MPPI 3D + 楼梯步态"]
    S2 -->|"存在空洞 / 残影偏多 / 需标玻璃 / 需融合"| S3["3. 精修与融合\npcd-map-surgeon Agent / 单图脚本"]
    S3 -->|"盲审 PASS\n回写 map.pcd + glass.json"| S4
```

---

## 二、采集分流：室内 vs 室外（统一必存深度图）

采集启动时明确指定场景类型 `scene_type`（`indoor` / `outdoor`），写入 `metadata.json` 并决定采集与落盘校验规则：

| 采集项 | 室内（`indoor`） | 室外（`outdoor`） | 落盘产物（`<map_dir>` 内） | 用途 |
| --- | --- | --- | --- | --- |
| **LiDAR + IMU** | 必采 | 必采 | `map.pcd`、`patches/`、`poses.txt`、`trajectory_tum.txt`、`keyframes.timestamps.txt` | 3D 骨架地图、回环优化与标准 TUM 位姿（`slamd` 在线过滤 `84.5%` 动态人车） |
| **深度图像（Depth）** | **必采必存** | **必采必存** | `depth/*.png`（`16UC1`，`depth_scale=0.001`）、`depth/index.csv`、`calibration.json` | 与雷达做深度融合（近场盲区补洞、透明玻璃检测、离线重建与语义融合）；录制侧同步落无损 `gray16le / ffv1 .mkv` + `camera_depth.mcap` |
| **GPS / GNSS** | 不要求（忽略弱信号） | **必采必存** | `gnss.csv`、`trajectory.geojson`（RFC 7946）、`georef.json`（`lingtu.map_georef.v1`）、`gnss_priors.txt` | 室外标准 GPS 轨迹与地理配准（WGS-84 ↔ ENU ↔ map）、长距离抑漂、多图拼接与室外 RTK 重定位 |

### 深度图保存约束（低开销、可直接做融合）
- **按关键帧/位姿触发保存**（位移 `>= 0.40 m` 或转角 `>= 15°`，上限 `2 Hz` / `2000` 帧，避免 30 Hz 原始流撑爆磁盘；5 分钟采图约 300–500 帧、`~40–60 MB`）。
- **无损 16-bit 毫米深度**：地图侧落标准 TUM `16UC1` PNG（`depth_scale = 0.001 m`）；全量录制侧（`lingtu_camera_recorder --stream depth`）落无损 `gray16le` + `ffv1` `.mkv` 与 `camera_depth.mcap`，严禁有损 H.264 压缩深度。
- **逐帧位姿与内外参自包含**：
  - `calibration.json`（`lingtu.map.calibration.v1`）：固化 `robot_id`、`lidar_extrinsic_body`、`camera_extrinsic_body`、`camera_intrinsics`（`width/height/fx/fy/cx/cy/depth_scale_m/distortion`）与 `gnss_antenna_offset_body_m`，不随后续重标定失效；
  - `depth/index.csv`：标准 CSV（`kf_id,timestamp_s,depth_file,tx,ty,tz,qx,qy,qz,qw,valid_ratio`，TUM `xyzw` 四元数）；PGO 闭环优化后按时间戳线性+SLERP 自动重对齐到最新 `poses.txt`，确保离线深度反投影与 `map.pcd` 严丝合缝。
- **室外 GPS 强校验**：`scene_type = "outdoor"` 提交存图时检查 GNSS 落盘状态；既无有效 `georef.json` 也无有效 `/gnss/fix` 时，`map_audit` 标记 `warn` 与 `"缺少定位"`，不静默丢弃。

---

## 三、四阶段职责边界与产物契约

| 阶段 | 执行主体 | 核心职责 | 明确不做 |
| --- | --- | --- | --- |
| **1. 采集** | `slamd` + `camera_rt`（室外含 GNSS） | 实时建图与 `1°` 球面在线动态过滤；按关键帧同步抓取深度图；室外同步记录 GNSS 先验与地理锚点 | 离线补洞、玻璃语义标注、单图特例规则 |
| **2. 存图** | `maps_rt::SaveMap` + `map_audit` | PGO 闭环（室外联合 GNSS 先验）→ 同步归档深度关键帧与 `georef.json` → `< 1 s` 纯 Rust 体检与零误伤独立浮空残影清理 → 原子写盘 `map_audit.json` 并透出 `/api/v1/maps` | 猜贴墙融合人影、修发胖门洞、判开关门 |
| **3. 精修与融合** | `pcd-map-surgeon` Agent / 单图脚本 | 仅针对异常图或融合需求介入：利用 `map.pcd` + `depth/`（室外加 `georef.json`）做 4 类精准手术（删融合残影、深度融合补盲洞、玻璃 `wall ↔ door` 标注进 `glass.json`、门洞净宽核查）；复杂个案可为该图写一次性脚本 | **不改主程序代码**；不直接覆盖未备份原图 |
| **4. 规划与控制** | `mls_core` + `mppi_3d` + `lingtu_driver` | 消费干净的 `map.pcd` + `glass.json`（室外含 `georef.json`）：3D 多层搜路、5 cm 垂向 ESDF 避障、有界微退脱困、`flat ↔ stairs` 楼梯步态切换 | 不在每次加载地图时反复猜脏点云与重影 |

---

## 四、阶段 2 → 3 → 4 交接与盲审门禁

### 1. 存图分流（`map_audit.json`，`lingtu.map.audit.v1`）
- **直接进规划**：`pass`（`建图合格`）或 `repaired`（`已自动修复`），且室外图具备有效 `georef.json`。
- **转交阶段 3 精修**：`warn`（`存在空洞` / `残影偏多` / `点云稀疏` / 室外缺少 GPS），或需做深度图融合与玻璃门/墙标注。

### 2. 阶段 3 精修 5 步闭环（独立于主程序）
精修工具封装于 [pcd-map-surgeon](https://github.com/Kitjesen/pcd-map-surgeon)：
1. **原图冻结**：首次精修保留 `<map_dir>/map.raw.pcd`，全程在临时副本上操作。
2. **多源诊断**：读取 `map.pcd`、`poses.txt`、`depth/`（及室外 `georef.json`），输出可视化体检图与缺陷清单。
3. **精准手术或单图脚本**：常规清理直接走 Skill 4 类命令；遇特定图独有问题（如双墙重影门洞、深度反投影补玻璃或近场盲洞），针对该图写一次性小脚本处理，**脚本随图归档或用完即弃，不合入主程序**。
4. **盲审门禁（`judge`）**：结构保留 `>= 94.0%`、地面 `>= 96.5%`、楼梯 `>= 96.0%`、删点 `<= 15.0%` 且对比图复核无误，任一越线即 `REJECT` 回滚。
5. **原子回写**：通过后原子替换 `map.pcd`、写入 `glass.json` 并刷新 `map_audit.json`，规划器重载即生效。

---

## 五、主程序防膨胀红线

| 问题特征 | 归属位置 | 原则 |
| --- | --- | --- |
| 跨场景共性物理/传感能力（动态去鬼影、深度关键帧采集、室外 GNSS 落盘、5 cm 门楣 ESDF、楼梯步态与坡度、窄口微退） | **主程序** | 通用收益大、代码简洁可测 |
| 单张地图特有缺陷（贴墙人影、某次采图门洞重影、特定玻璃分布、单图深度融合修补） | **阶段 3（Agent / 单图脚本）** | 修一次全链路永久干净，主程序零膨胀 |
| 物理净宽小于车宽的不可通行区域 | **退回精修或重采** | 规划器必须拒进保安全 |

---

## 六、当前落地状态对照

| 能力模块 | 状态 | 验证证据 |
| --- | --- | --- |
| `slamd` 在线动态过滤（阶段 1） | **已落地** | KTH 00 召回 `42.4% → 84.5%`，静态保留 `99.955%`，Mid-360 20k `0.99 ms` |
| 室内/室外采集分流 + 标定快照 + 标准 TUM/GPS + 16-bit 深度关键帧（阶段 1–2） | **已落地** | `capture_bundle.rs` + `mapd` + `save_coord.rs` + `gateway_rt` 支持 `scene_type`、`calibration.json`、`trajectory_tum.txt`、`gnss.csv`、`trajectory.geojson`、`georef.json` 保留、16-bit `depth/*.png`（Python `PIL` 逐像素校验一致）及 PGO 位姿 SLERP 重对齐；室外缺 GPS 标 `缺少定位` |
| 录制器无损深度流（阶段 1） | **已落地** | `lingtu_camera_recorder --stream depth` + `lingtu_recorder` 支持 `16UC1 → gray16le / ffv1 .mkv` + `camera_depth.mcap`，拒绝有损编码 |
| `SaveMap` 自动盲审 `map_audit.json` + `/api/v1/maps` 透出（阶段 2） | **已落地** | 纯 Rust `0.2–0.6 s`，独立残影安全切除 + 越线整图回滚 |
| `pcd-map-surgeon v1.1.0` 交接与深度融合（阶段 3） | **已落地并上线 GitHub** | `handoff <map_dir>`（冻结 `map.raw.pcd` + 按图 `--custom-script` + 盲审 `PASS/REJECT` 原子回写）+ `fuse-depth`（近场盲洞补全拒跨悬崖 + `glass_hints.json` 检测） |
| 规划与楼梯控制（阶段 4） | **已落地并瘦身收口** | `mls_core` 剥离纯 `.pcd` 启发式修图 `-1,365` 行，带轨迹保持双车型 `80/80 (100%)` + `118/118`（冷建图 `6.4–6.9 s`）；`mppi_3d` 微退 + 5 cm ESDF + 盲区后退支撑修复后 Wave-8 闭环 **`19/19 (100%)`** 零碰撞；`navd ↔ lingtu_driver` 楼梯步态切换 + `45°` 俯仰保护与坡度阈值已打通 |
