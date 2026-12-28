# 运行产物与验收证据

这里存放本地运行输出，不是产品代码目录。
日志、录制、截图、报告和运行快照由各工具写入；只有本说明纳入 Git。

- 每次验证使用独立目录，保留日期、场景和结果；不要覆盖仍被引用的证据。
- 编译中间文件和测试缓存放在 `build/`。正式地图、模型和标定使用各自规定的持久存储位置，不依赖临时验证目录中的唯一副本。
- 已结束的大型实验与论文产物整包归档到仓库外，保持报告与证据的目录关系；确认可重建且不再被使用的临时内容才删除。
- 发布与现场证据保留版本、机器人、环境及失败项。仿真结果不能作为实机通过结论，归档也不代表问题已解决。

记录要求见 [Testing and Evidence](../docs/testing.md#evidence-record)。本机精炼后的算法结果汇总与机器可读索引位于 `test_results/README.md` 与 `test_results/INDEX.json`（均本地忽略，不入库）。

## 目录布局与关联研究报告

| 子目录约定 | 存放内容 | 对应入库研究报告 |
| --- | --- | --- |
| `artifacts/research/` | 室外/全地形规划对比、视觉情景记忆、具身搜索与检索交互实验室原始输出 | [outdoor-navigation-2026-12-26.md](../docs/research/outdoor-navigation-2026-12-26.md)、[episodic-spatial-memory.md](../docs/research/episodic-spatial-memory.md)、[visual-memory-design.md](../docs/research/visual-memory-design.md)、[memory-exploration-synthesis.md](../docs/research/memory-exploration-synthesis.md)、[embodied-search-memory.md](../docs/research/embodied-search-memory.md) |
| `artifacts/nav/` | MLS / DimOS 路由对比、3D 导航回放与场景门禁产物 | [rolling-risk-inspection-2026-12-13.md](../docs/research/rolling-risk-inspection-2026-12-13.md) |
| `artifacts/maps/` | DUFO/离群点/墙体修复/表面补全/No-Go 与房间建图诊断归档 | [go2-offline-mapping.md](../docs/operations/go2-offline-mapping.md) |
| `artifacts/localization/` | 建图与重定位恢复验证快照 | [go2-offline-mapping.md](../docs/operations/go2-offline-mapping.md) |
| `artifacts/mujoco_*`、`artifacts/linux_e2e_*` | MuJoCo 原生导航验收与 Linux 全链路闭环快照 | [docs/testing.md](../docs/testing.md) |

## 历史归档

2026-09-29 起，早期验证与现场运行快照（54 个条目、4,302 个文件，约 4.45 GiB）已移出代码仓并归档至外部存储，清单与恢复方法记录于对应归档根目录的 `ARTIFACTS.md`。需要复查时按清单取回，恢复前确认不覆盖同名新结果。
