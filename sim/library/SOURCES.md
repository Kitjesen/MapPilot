# 场景与素材来源记录

最近一次资源核对为 2026-12-05。下文保留各批次的获取日期和验证范围。

## 2026-12-05 四足导航场景来源

优先试用三个有代表性的空间：多房间公寓、工业仓库和带平台的双层楼梯。前两者用于建图、重定位、语义巡检和绕障，第三个用于暴露上下层重叠、楼梯转弯和净空问题。

| 来源 | 可以拿到什么 | 许可与 LingTu 接入条件 |
| --- | --- | --- |
| 亮源新创 LightNav-0.5 | 12 月 3 日报告提出 Light World Engine，以程序描述场景，改变布局、物体、光照和交通等条件，并生成路线与标注。官方报告 10,000+ 环境、约 20,000 小时训练数据。公开仓库附 ProcTHOR `val_2` 公寓；本次未找到全量世界引擎或训练场景下载。 | 公寓几何与材质由 Ai2 提供，CC BY 4.0。MuJoCo 演示代码有独立 Apache-2.0 许可，0.5 模型另有 Light License。场景可以单独取用，无须下载模型权重。[技术报告](https://www.lightorigins.cn/blog/lightnav-0.5) · [公寓演示](https://github.com/lightorigins/LightNav-0.5/tree/56fceb8ee07b0cdbc46230719829bf0813a7fe33/mujoco_demo) · [授权说明](https://github.com/lightorigins/LightNav-0.5/blob/56fceb8ee07b0cdbc46230719829bf0813a7fe33/THIRD_PARTY_NOTICES.md) |
| TUM / Physicl Scenes | 6,499 个人工场景，包括 4,999 个家庭房间、1,300 个公共室内和 200 个室外，约 11.5 万个独立资产。含米制几何、碰撞壳、部件语义、PBR；质量与惯量由部件材质推算。适合公共场所视觉、遮挡和光照变化。 | 官方 Data 栏仍为 Coming soon，未见可下载场景包及适用数据许可。论文测试的是静态场景中的移动抓放。后续优先抽样公共室内和室外路线。[项目与数据状态](https://liu115.github.io/physicl-scenes/#data) · [论文及局限](https://arxiv.org/abs/2611.33137) |
| Ai2 MolmoSpaces | 230,000+ 场景定义及元数据；提供 MuJoCo MJCF 和 Isaac USD 资源，可按子集取用。首个公寓可直接沿用亮源样例，之后再取 ProcTHOR 验证集中的其他布局。 | 非 Objaverse 数据子集标注 CC BY 4.0；Objaverse 子库的汇编许可与单件许可并存。官方的 `commercial_safe` 在数据生成时筛对象，基准回放仍使用指定资产。[发布说明](https://allenai.org/blog/molmospaces) · [下载与数据卡](https://huggingface.co/datasets/allenai/molmospaces) · [资产级许可查询](https://github.com/allenai/molmospaces/blob/main/docs/assets.md) |
| NVIDIA PhysicalAI-SimReady-Warehouse-01 | 一个完整仓库与 753 个 OpenUSD 资产，约 15 GB。主场景引用子文件，可抽取货架、装卸区及通道，组合巡检路线。 | 该数据集明确 CC BY 4.0。带 USDPhysics 碰撞体，动态物件仍需配置刚体。从一条通道开始核对比例、接触和点云，再扩展到整仓。[官方数据卡、目录和主场景](https://huggingface.co/datasets/nvidia/PhysicalAI-SimReady-Warehouse-01/blob/main/README.md) |
| Open Robotics SubT Urban | `Urban Stairwell Platform` v9 与 `Urban 2 Story` v14，两件均为 SDF + DAE。一个连接高低平台，一个包含楼梯和电梯井，可专测同一 XY 上的多层支撑。 | 两个模型均为 CC BY 4.0。SDF 用 DAE 作静态碰撞；转 MuJoCo 时要保留每级踏面、平台和井口，单个凸包会填平凹处。材质还引用其他 Fuel 资源。[楼梯模型与许可](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Urban%20Stairwell%20Platform) · [双层模型与许可](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Urban%202%20Story) · [MuJoCo 网格接触](https://mujoco.readthedocs.io/en/stable/XMLreference.html#asset-mesh) |
| Princeton Infinigen | 用可重复的种子生成室内布局、自然地形和植被。适合为固定路线改变植被遮挡，或为同一任务生成新布局。 | 主仓库 BSD-3-Clause，第三方组件随其许可。整室导出为无关节 USD，官方整室测试范围为 Isaac Sim 室内场景；MJCF 导出说明针对可动单体。进入 LingTu 前仍需准备三维接触几何。[项目](https://infinigen.org/) · [导出边界](https://github.com/princeton-vl/infinigen/blob/main/docs/source/ExportingToSimulators.md) |
| ETH Zürich GrandTour | ANYmal D 四足实采 LiDAR、相机、IMU、机身状态和参考轨迹。可按任务找工厂、车站、林地的实测片段，比较仿真中的遮挡、点云和定位漂移。 | 实采记录可通过 Zarr 下载，数据 CC BY-SA 4.0。作为回放对照，独立于可互动三维世界数量。[项目、许可与下载](https://grand-tour.leggedrobotics.com/) |

### 本次取得的样本

- `build/asset-research/procthor-val2-mujoco.zip` 包含公寓 `scene.xml`、依赖文件、原始路径映射、署名、许可说明和本机加载记录。上游固定在 `56fceb8ee07b0cdbc46230719829bf0813a7fe33`。原始路径有 Windows 不支持的冒号及过长文件名，本地包用短路径重写 MJCF 文件引用，保留网格和纹理原始字节。MuJoCo 3.10.0 成功编译并执行一次 `mj_forward`，解析 3,448 个 geom、2,143 个 mesh 和 92 张纹理，几何位置均为有限值。本次验证范围是独立场景加载。
- `build/asset-research/subt-urban/stairwell-v9.zip` 和 `two-story-v14.zip` 为 Fuel 原始包，同目录有单件来源与许可。已经读到 SDF 中的 `meshes/stairwell_platform.dae` 和 `meshes/2story.dae` 碰撞引用；材质包含外部引用。后续需要按踏面与平台准备 MuJoCo 接触几何。

### 如何扩充场景和任务

亮源的 INSIGHT-Bench v1 另有 1,097 条评测样例，涉及 210 个场景。发布包附带其中 10 个 Habitat-GS 场景和对应的 279 条样例，其他场景按上游条件获取。其自由相机、平面距离与终帧视野评分适合语义找物。四足路线需要另测支撑、净空和安全停止。[数据与许可](https://huggingface.co/datasets/LightOriginsHQ/Light-INSIGHT-Bench) · [评分说明](https://huggingface.co/datasets/LightOriginsHQ/Light-INSIGHT-Bench/blob/main/LICENSE-NOTES.md)

首轮建议为每类空间选两条路线，分别测原始布局、移动一处障碍、改变照明，共 18 个待运行任务。场景几何、路线和随机种子分别计数，同一底图的变体放在同一训练或评测分组。沿用现有 [SimCatalog](../catalog/README.md) 和 [WorldImporter](../catalog/importers/world.py)。静态 MJCF 候选入口要求内联几何、来源映射和测量，不接受带外部文件引用的原始 MJCF。先选一小段同步准备 MuJoCo 接触和 UE 视觉，跑通建图、存图、重载定位、到点或安全停止后，再扩展布局。

## 已选定产品背景：Factory Environment Collection

2026-10-20，用户确认实际 UE 工厂预览“很不错，作为我们产品的背景素材”。
这套工厂已用于产品默认首页，不再只是待领取候选。首页背景接入与可驾驶工厂地图是不同交付。

- 来源：Denys Rutkovskyi 的 Factory Environment Collection，
  [Fab 商品](https://www.fab.com/listings/2ee66462-8c2b-4303-892c-83f7fc0d9b3e)。
  已通过用户账号领取、下载；领取时页面标示 Standard License。
- 原始素材缓存：`D:/epic/FabLibrary/Factory Environment Collection-2ee66462`。
- 独立工作工程：`D:/epic/Projects/FactoryPreview/FactoryProject.uproject`。
- 选定画面：`/Game/Maps/Demonstration` 的生产线走廊、黄色机械臂、天窗与管线构图。
  实际 UE 5.8.1 预览见
  `D:/epic/Projects/FactoryPreview/Saved/AssetIntake/factory-demonstration-live-20261020.jpg`。
- 已确认：真实编辑器渲染；Outliner 中 11,872 个 Actor。基础资源检查登记了
  790 个 StaticMesh、62 个 Material、381 个 MaterialInstanceConstant、716 个 Texture2D。
  数量不是逐项视觉或交互验收。
- 当前用途：产品工业主题背景。首页背景表现与机器人选择页的可交互模型展示分开，
  不为背景加载整座工厂，也不把平面背景标为可驾驶地图。
- 实际接入：`/Game/RobotSim/Maps/LingTuFrontEnd` 已设为项目 `GameDefaultMap`。
  页面使用重新输出的 `Resources/FrontEnd/factory-corridor.png`，不再默认进入黑色机器人展台。
  正常默认启动实拍：`build/unreal-tests/factory-menu-20261020/home-render/home.png`。
  该次启动未使用 `LingTuDevRuntimeUIRender`，日志确认加载新入口并开始播放原创菜单音乐。
- 首次接入已输出无编辑器工具栏、无光标、无调试标签的真实 UE 场景画面；
  保留生产线工业主题，不用 AI 概念图冒充已渲染资源。
  图中现有工具栏与右下 Current Context 只属于参考截图，不进入产品 UI。
- 待处理：旧工程光照提示 18,822 个对象待重建；画面泛光和边缘色散需要收敛。
  旧叉车蓝图依赖 PhysXVehicles，尚未适配 UE 5.8，不能标记为可驾驶。
- 原始受限资源保留在 D 盘外部素材目录，不放进公开原始素材仓库。
  需要可驾驶工厂时，另行迁移选定区域及依赖、建立同源 MuJoCo 碰撞，保留 LingTu 物理权威。

Rural Australia 已领取但尚未下载，保持独立的自然环境候选，不混入本次工厂背景。
下文的 2026-10-18 获取说明是历史记录，以上状态优先。

## 山地场景预览：Mountain Outpost HF

本轮先做山地，不复用工厂院区素材。预览产物位于：
`build/mountain-outpost-hf-20261018/`。

| 层级 | 来源 | 用途 | 状态 |
| --- | --- | --- | --- |
| 山崖 | [Poly Haven Mountainside](https://polyhaven.com/a/mountainside) | 远景岩壁与山体主体 | 已下载，CC0，Blender预览已用 |
| 植被 | [Poly Haven Pine Tree 01](https://polyhaven.com/a/pine_tree_01) | 松林层次与遮挡 | 已下载，CC0，Blender预览已用 |
| 岩石 | [Poly Haven Rock 09](https://polyhaven.com/a/rock_09) | 路侧散石与近景锚点 | 已下载，CC0，Blender预览已用 |
| 地表 | [Poly Haven Rocky Terrain 02](https://polyhaven.com/a/rocky_terrain_02) | 地形颜色、法线、粗糙度 | 已下载，CC0，Blender预览已用 |
| 光照 | [Poly Haven Meadow HDRI](https://polyhaven.com/a/meadow) | 自然天空与环境光 | 已下载，CC0，Blender预览已用 |

预览脚本：`sim/tools/assets/build_mountain_outpost_hf.py`。
该场景包含确定性地形网格、贴地巡检路、山崖、岩石、松林、测量/传感器杆和一个小型设备台；它仍然是 Blender 视觉预览，不代表 UE 导入、MuJoCo 碰撞或机器人导航已经验收。

Real3D/CG港候选：[山顶天文台地编场景](https://www.real3d.site/?type=productinfo&id=1145)。页面描述为 UE5.2–5.7、367 个静态网格和 4K 纹理，但它是付费下载且当前未取得授权文件；在用户购买或提供已授权压缩包前，保持候选，不复制进生产素材库。

## 已下载并归档

| 来源 | 内容 | 本地状态 |
| --- | --- | --- |
| [Poly Haven Barrel 02](https://polyhaven.com/a/Barrel_02) | 蓝色储料桶、金属盖；作者Jorge Camacho | `industrial/ph_barrel/1.0.0`；带贴图；碰撞代理单体已测，UE未接 |
| [Industrial Storage Cart](https://polyhaven.com/a/industrial_storage_cart) | 金属双层推车；作者Jule Bielitz | `industrial/ph_storage_cart/1.0.0`；轮子与门待拆 |
| [Modular Industrial Pipes 01](https://polyhaven.com/a/modular_industrial_pipes_01) | 八个管路模块；作者Jorge Camacho | `industrial/ph_industrial_pipes/1.0.0`；阀门手轮待拆 |

三项均来自[Poly Haven官方CC0素材许可](https://polyhaven.com/license)，下载了2K完整PBR依赖。
保留来源和作者，不宣称为LingTu原创；API请求标识为LingTu-AssetLibrary。
GLB内嵌贴图，FBX与可编辑Blender工程均保留。不是从3A商业游戏中提取的资源。

## UE来源候选与历史获取记录

### Factory Environment Collection：2026-10-18 历史检查

[Fab商品页](https://www.fab.com/listings/2ee66462-8c2b-4303-892c-83f7fc0d9b3e)
2026-10-18重新核对，官方页面显示Free和Add to My Library，描述为完整工厂环境。
本次网页文本未提供可确认的许可证选项和完整UE版本清单；不沿用此前的版本上限作为当前结论。
账号是否已领取尚未核实，本机检查的项目与常见缓存目录中未找到该完整包。

[Epic官方介绍](https://www.unrealengine.com/blog/free-factory-environment-collection-now-available)
列出850+网格、430+材质、700+贴图，包含可驾驶叉车、机械臂、输送带和交互机械。
这些是发布方描述，不是本机性能或兼容性验收。

迁移方式：独立副本打开/升级验证，再按模块迁移Content；不要覆盖RobotSimUE项目设置。
先选厂房结构、货架、管线、设备细节和贴花。可借鉴交互蓝图，但与机器人接触的刚体仍由MuJoCo控制。
本项目使用UE5.8，需以实际下载版本在独立副本验证，不能把网页宣传当作兼容性测试。

### 山地首选：Landscapes Pack

[Fab商品页](https://www.fab.com/listings/c6a8fa58-84f1-4bb8-935d-a3467e9fe58d?lang=en)
2026-10-18官方页面显示Free和Add to My Library。作者DigitalTrisStudio描述含山地、雪地、草地等地形，
8K高度图/splatmap、岩石、草和地表材质。作为基地室外山地与山地驾驶地图的候选基础，
不是已搭好的机器人基地，也不是仅用于背景的图片。
尚未确认账号入库、下载、具体许可选项或UE5.8兼容性；不能标记为已安装。

### 森林细节备选：Electric Dreams Env

[Fab商品页](https://www.fab.com/listings/d79688f5-29be-4fb2-a650-2d4a813f5306?lang=en)
Epic Games官方免费示例，包含Quixel森林资产和PCG场景。
页面明确标注UE-Only Content。仅考虑UE视觉内容与示例工作流；不默认允许导出为独立MuJoCo资产包。
本轮不下载或整包启动这个较重示例，不把它混入浅色基地主题。

### 2026-10-18 执行状态与接入决定（历史）

- 主线采用Factory Environment Collection的结构/维护区，加Landscapes Pack室外地形；保持浅色现代基地主题。
- 免费商品页已核对；浏览器自动控制在Edge和内置浏览器均发生连接/导航超时，未完成领取按钮操作或下载。
  这是控制连接失败，不是账号未登录的证据。需要用户通过Fab/Launcher手动完成入库或提供已授权下载目录。
- 若首次领取出现协议，交由用户确认；本轮没有代为接受协议或购买付费商品。
- 下载后先在独立工程验证，再用UE迁移所需Content及依赖；不覆盖RobotSimUE的Config、插件或运行入口。
- 基地首页先做一个固定机位可对照验收的真实UE画面，再扩展可驾驶区域；概念图不计为实现场景。
- 与机器人发生接触的地面、墙、门等需要匹配MuJoCo碰撞表示；现成蓝图/Chaos交互不自动替代会话物理权威。
- [Fab Standard License摘要](https://www.fab.com/eula)允许将素材整合进项目，不允许独立转售/再分发原始素材；
  精确权利以该商品适用协议为准。受限源文件不进入公开原始素材仓库，UE-Only内容单独遵守其限制。

## 基地地面：本轮已下载

[Poly Haven Hangar Concrete Floor](https://polyhaven.com/a/hangar_concrete_floor)，作者Dimitrios Savva，CC0。
通过现有`polyhaven_environment_intake.py`下载4K Diffuse、OpenGL Normal、Roughness三张贴图并保存`source.json`：
`sources/polyhaven/textures/hangar_concrete_floor/4k/`。
这是源材质，不是UE材质实例或完整场景；尚未导入UE。
该扫描含磨损/裂纹，只作为维护区局部材质候选，不能整张强烈铺满浅色基地来冒充概念稿中的干净抛光地面。

### 备选：Warehouse Environment

[Fab商品页](https://www.fab.com/listings/ef0311b7-fd62-414a-b2c3-66ba95d8a21d)
发布方说明165+模块化资产、4K材质、Nanite/Lumen支持；面向较高性能机器。
历史限时免费信息不能当成当前免费。尚未核对账号报价/领取，不购买。

### 工厂建筑单体

[Industrial building plant factory 1](https://www.fab.com/listings/02d5d2ea-76bc-4536-98d4-7e8b86188ce5)
商品页显示免费，FBX/GLB等格式。尚未领取和核对具体下载许可，先保留候选。

## 材质扩展

[ambientCG](https://ambientcg.com/)提供可用于UE材质的PBR资源；[许可](https://docs.ambientcg.com/license/)为CC0。
下一批优先补混凝土、沥青、金属板与地面磨损，不用更多随机设备掩盖场景材质问题。
本轮未下载该站素材，亦未声称已建立UE材质实例。

## 接入验收

1. 先检查尺寸、UV/法线、贴图通道与许可，保留原始来源。
2. 正常应动的零件必须独立：轮子、门、手轮；贴图不能在拆分时默默丢失。
3. 视觉网格与简化碰撞代理分开；质量/摩擦无实测时标注设计假设。
4. UE真机预览、接触、驱动、受阻、Reset逐项验收后才晋升为可运行资产。

## 场景动态行人：OpenRobotics Walking person v3

- 来源：[Gazebo Fuel OpenRobotics / Walking person](https://app.gazebosim.org/OpenRobotics/fuel/models/Walking%20person)（v3），原始作者 OpenRobotics（OSRF / MakeHuman 导出），**CC0 v1.0 Universal**。
- 本地转换脚本：`sim/tools/assets/prepare_walking_person_mjcf.py`（Blender 5.2 平滑减面 + 分材质 OBJ/PNG 导出）。
- 本地产物：`sim/packages/scenarios/industrial_park_walking_person/physics/assets/walking_person/`（含 `ATTRIBUTION.txt`），接入 `person_rgbd.xml`（身高 1.72 m、面向 `+Y`、可视化网格在 group 0、胶囊碰撞体在 group 3）。
