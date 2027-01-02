# GEODE Stairs Alpha 真实多层楼梯

2026-10-20 补充。官方场景明确是有台阶、墙面的楼梯间，手持录制；不是隧道或合成楼梯。

- [官方项目页及序列表](https://thisparticle.github.io/geode/)
- [官方代码仓库和真值说明](https://github.com/PengYu-Team/GEODE_dataset)
- [官方 stairs_alpha 数据目录](https://drive.google.com/drive/folders/1BWYAoK4P5ZXJNIieR4HtHSv_NRKddf3j)
- [官方原始 bag](https://drive.usercontent.google.com/download?id=1kXVkfnGLTBvPtYQ4vBozdV5yvXsDGU1c&export=download&confirm=t)

官方序列表给出 Stairs_Alpha：Velodyne VLP-16 + Xsens MTi-30，手持，345 秒、301.06 米，中等难度。补这套是为了覆盖真实上下楼、多层重叠表面、墙根/台阶与地面保护；不会将本套标定套用到现场机器人。

## 本地文件

| 文件 | 内容 |
| --- | --- |
| `raw/stairs_alpha.bag` | 官方 ROS1 bag，已完整下载 3,975,025,551 字节 |
| `calibration/alpha_config.yaml` | 官方 alpha 标定，4,801 字节；LiDAR、IMU、相机外参与IMU噪声 |
| `ground_truth/stairs_alpha.txt` | 官方 TUM 格式参考轨迹，502,174 字节、3,447行 |
| `metadata/upstream-README.md` | 发布者原始说明快照 |
| `metadata/official-page.html` | 官方场景和序列表快照 |
| `metadata/bag-inspection-20261020.json` | 完成下载后的完整索引与首批实际载荷检查 |

## 实际 bag 检查

完整索引可读：3,494个未压缩chunk；包时间跨度 **345.527792229 秒**。

| 实际话题 | 类型 | 条数 |
| --- | --- | ---: |
| `/velodyne_points` | `sensor_msgs/PointCloud2` | 3,456 |
| `/imu/data` | `sensor_msgs/Imu` | 34,556 |
| `/left_camera/compressed` | `sensor_msgs/CompressedImage` | 3,455 |
| `/right_camera/compressed` | `sensor_msgs/CompressedImage` | 3,455 |

已读前2帧点云和200条IMU实际载荷。原始点字段是 `x/y/z/intensity` float32、`ring` uint16、`time` float32，每点22字节。点时间存在负值（首帧约−0.09953至+0.00131秒），转换不能当作无符号帧内偏移直接复制。两帧都有非有限坐标，原包标记 `is_dense=false`；转换时必须显式处理并记录，不能盲目沿用“全点有限”的假设。详情见检查JSON。初始200条加速度范数中位数 **9.767244 m/s²**，相邻IMU头时间差中位数 **9.762257 ms**；这支持按SI原始值继续核对，而不是沿用AIST的g单位缩放。最终转换还需核对时间字段语义、全流时序和外参，不在本轮假设完成。

## 参考轨迹的能力边界

**这不是独立动捕/全站仪连续轨迹真值。** 发布者说明楼梯轨迹由 PALoc 将扫描对齐到 Leica RTC360 参考地图得到。Alpha 的轨迹有位置和四元数，可做同参考条件下的评价，但不能当作与LiDAR估计完全独立的绝对真值，也不能据此给出无条件的定位精度结论。

原始轨迹时间 `1705542304.08553` 至 `1705542648.66169` 秒，覆盖344.57616秒，三维轨迹累计约301.05954米。参考Z跨度23.62502米，支持检查真实多层高度变化；不将它称为逐点地面或动态语义标注。

官方 `stairs.las` 参考地图为15,633,240,915字节，本轮未下载；其官方入口记录在manifest中。当前只补一个3.975GB录制和必要标定、轨迹。Gamma虽然包更小，但官方明确其楼梯轨迹因Avia窄视场漂移缺失，因此本轮选择Alpha。

## 校核和使用状态

下载检查阶段只核对了输入，未运行算法；随后的 2026-10-20 WSL 原生 LTLIO 转换和回放见下一节，当时定位未跑通。2026-10-21 Windows 完整建图结果另记在末节，跨平台差异未隔离。实际 bag 话题、消息条数、点字段和 IMU 样本见检查 JSON 与 manifest，不能把“文件可读”记为“算法通过”。Patchwork++、保存清理和现场执行不在 10-20 回放结果内。

许可：已核对的官方网页和仓库README未给出明确数据许可证；**不推断商业使用或再分发许可**。当前仅本地研究使用，来源和实际字节见 `download-manifest.json`。

## 2026-10-20 原生回放更新

完整 VLP16 + Xsens MTi30 录制已转换并回放。原始 3456 帧点云和 34556 条 IMU 均被读取；约 2814 万非有限点不参与几何，247 帧保留原始最大时刻的 NaN 返回以维持扫描末端。前一版载体删除该末端造成最多 20.939 ms 偏移，相关旧结果已标记 `uncertified-end-timing-*` 并撤为非正式基线。

修正时间载体后，默认设置仍发布 749 个姿态后进入 `LOST: ltlio_velocity_out_of_bounds`；仅离线关闭速度门槛的诊断输出 2033 个姿态后严重发散，最终为 `LOST: ltlio_position_covariance_out_of_bounds`。完整读取输入不是全程定位成功，未改变生产参数来通过这条测试。

PALoc/地图配准派生的参考不能当独立密集真值，分发轨迹的 IMU/LiDAR 参考点尚未完全核定。默认前段 749 个共同时刻，在 IMU 参考假设下条件位置 RMSE 约 1.326 m；另按发布外参转 LiDAR 的结果分别报告，不选择较小值作为真值。该分数只覆盖约 75 秒，不能代表完整约 345 秒录制。

修正、精确配置、全量计数、覆盖范围、两种参考点条件、旧失败撤销及最终输出留存于本机归档 `build/scene-next-20261020/new-data/README.md`。没有新增 ROS、rosbags、机器人运行依赖或产品级 Velodyne 支持。

## 2026-10-21 Windows 完整建图与规划

使用保留扫描末端的同一 LTU1 载体和字节一致 YAML，当前 Windows 原生运行读取全部
**3,456 帧点云、34,556 IMU**，发布 **3,430 位姿**，最终 **TRACKING**，无输入错误或丢帧。
原生回放 727.078 s，保存 10.097 s；现有保存链产出 **6,243,593 点、303 关键帧**，
manifest 完整、零 dropped。本轮没有闭环图优化，不能称为闭环校正地图。

估计轨迹 Z 跨度 **23.324 m**，参考跨度 **23.625 m**，实际三维与侧视图可见往返楼梯结构。
3430 个时刻经一次无尺度 SE(3) 拟合，条件位置 RMSE **0.769 m**、p95 **1.838 m**；
PALoc/地图派生参考与未完全认证的参考点/杆臂限制不变，不是独立绝对精度结论。

保存真实射线构建原生 OctoMap 用时 181.094 s；分辨率 0.10 m，支撑膨胀和自由层/膨胀
均为零，`evidence_source=saved_rays`。没有填充未知空间或虚构地面。
固定 **15→45 s** 原生全局规划返回 `empty_path`。另加独立 **20→22 s** 局部对照，
返回 **26 点、2.707 m**，路径几何和连续机体扫掠通过；第 0/7/24 段坡度 1.0 超过 0.57735，
所以 `motion_diagnostic_valid=false`、`segment_motion_failed`，不能说可执行。

**旧 WSL 749 姿态后 LOST 的结果继续有效。** 旧审计中的 23 份源码有 22 份数值核心/包装
与本轮逐字节相同，唯一改动是 replay 的可选保存、帮助和元数据，传感处理循环没改；
两份 YAML 相同。完整 online_mapping、依赖和编译参数没有全部等价证明，旧 WSL 实际
flags 未取到，因此不能把新 TRACKING 归因为算法修复、门限变化或某个已证实的编译选项。
平台/依赖/数值与调度的差异尚待隔离。离线回放也未达到本序列实时速度，不是板端实时资格。

完整 PCD、射线、三维查看器、Arial 10 pt 三视图及真实路径图、失败请求和复现命令留存于本机归档 `build/dataset-mapping-20261021/README.md`。本轮没有 Product 仿真执行、
地图激活或实机运动，不覆盖保存重载定位与整机导航资格。

### 后续规划修正

保持原地图、起终点和运动限制，支持机体高度模式改用独立 Z 搜索步长并检查米制边坡度，
**20→22 s** 原请求返回 **26 点、2.630 m**，最大段坡度 **0.5**，路径、连续扫掠和运动
诊断均通过；原 **15→45 s** 请求仍无路径。该短段通过不代表已经跨楼层或执行楼梯运动。

局部 X=30..34、Y=2..4、Z=−0.3..0.2 m 的 687 个 PCD 表面体素中，537 个没有保存
扫描命中；所选关键帧完整不等于表面覆盖完整。更密保存对照只改间隔为 0.15 s，关键帧
303→1,301，3,430 个估计位姿与原轨迹逐值相同。该候选旧占据构建曾内存不足；随后使用
WSL 最终 `0.3.2` 构建器成功，保存 16,783,728 点，原短路线继续通过，原长路线仍失败。
同区 occupied 150→356。两种策略重新选择的关键帧只重合 131 帧，不是单纯向原集合追加。
原始失败、更密构建与同条件复测留存于本机归档 `build/dataset-planning-fix-20261021/README.md`。本轮直接 replay-save
没有经过 Product SaveService 的动态清理，原记录与资格边界保留。

