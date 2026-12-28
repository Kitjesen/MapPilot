# 实机准备交接报告（WIP 草稿）

> **⚠️ 醒目状态声明：WIP 草稿 — 当前不可判定实机就绪（NOT READY FOR FIELD DEPLOYMENT）**
>
> - **快照时间**：`2026-12-27 04:46 (+08:00)`（文件名中的 `2026-12-27` 仅表示草稿创建日期；用户仅口头提及“明天”，**不构成确认的实机测试日程日期**；04:46 更正 `lingtu_nav_ctrl` 当次实测汇总）。
> - **当前仍有 5 个子代理在 5 个独立导航 crate 中执行修复与复测**，工作区存在未提交改动且多项编译/单测存在已知失败或仍在等锁执行。
> - **严禁直接拿当前脏工作区打包部署或驱动实机。** 所有“可上机”判定必须以后续子代理全部收口、全仓串行构建与安全回归全绿并更新本文件为 `FINAL` 版本为准；若急需稳定版本，请严格按第 6 节回退到已验证基线。
> - **证据边界**：本轮未连接任何实机、未推送远端、未部署；所有离线点云、单测与仿真通过**均不等价于实机通过**。

---

## 1. 当前版本与工作区快照

| 项目 | 当前值 |
| --- | --- |
| 仓库路径 | `d:\inovxio\brain\lingtu` |
| 当前分支 | `feat/unified-nav-slam-glass-vln-20261226` |
| 当前 `HEAD` | `d40940dd`（对应远端已推送 PR [#99](https://github.com/Kitjesen/MapPilot/pull/99)，9 commits ahead of `origin/main`） |
| `origin/main` 基线 | `cdfb8b6d`（`chore(nav,driver,gateway): simplify nav/chassis controls and integrate PR #98 fixes`） |
| 另两个本地 worktree | `lingtu-guide-multipoint` (`cb7b4ed2`)、`lingtu-multipoint` (`8e292f0f`)，均保持未动 |
| 脏工作区规模（04:41 快照，04:46 未新起构建） | **29 个已修改文件**（`+5,975 / -5,697` 行），按 crate 严格互斥，无多代理同文件写冲突 |

### 脏工作区修改文件清单（相对于 `HEAD` `d40940dd`）

| 归属子代理 / 批次 | 独占目录 | 已修改文件（04:41 快照） | 当前状态（04:46 更新） |
| --- | --- | --- | --- |
| **V2-SaveMap-Dufo-Fixer**（已完成） | `src/kernels/maps/` | `map_dufo/src/dufo.rs` (+201/-), `maps_rt/src/save_coord.rs`, `maps_rt/src/service.rs`, `map_core/src/bin/prune.rs` | **已收口**（`107/107 PASS`，0 警告） |
| **V2-MLS-All-Fixer**（运行中） | `src/kernels/nav/mls_core/` | `adjacency.rs`, `cache.rs`, `edges.rs`, `ground_query.rs`, `nodes.rs`, `pcd.rs`, `planner.rs`, `query.rs`, `session.rs`, `state.rs`, `surfaces.rs`, `tests.rs` | **未收口**（前次 `153/154`，修复后复测尚无结果） |
| **Phase1-NavGeom-Surgeon**（运行中） | `src/kernels/nav/nav_geom/` | `body.rs`, `scan_grid.rs` (`2,597` 变更，含大量删除) | **未收口**（`50 passed / 10 failed`） |
| **Phase1-NavLocal-Surgeon**（运行中） | `src/kernels/nav/nav_local/` | `esdf_3d.rs`, `local_map.rs`, `surface_classify.rs` | **未收口**（修完 `E0609` 后该次单测 `FAILED: 99 passed / 8 failed`） |
| **Phase12-NavCtrl-Surgeon**（运行中） | `src/kernels/nav/nav_ctrl/` | `mppi_3d/{mod.rs, rollout.rs, seeds.rs, tests.rs}`, `nav_fsm.rs`, `recovery.rs` | **未收口**（该次复测已结束：`FAILED: 167 passed / 20 failed`，`172.88s`） |
| **Phase1-NavRT-Surgeon**（运行中） | `src/kernels/nav/nav_rt/` | `bin/navd.rs`, `navd/scene.rs`（未触碰 `glass_barrier.rs`） | **未收口**（初测 `E0560` 已修，复测仍在等锁尚无结果） |

---

## 2. 验证进度、已知失败与锁等待记录（04:46 WIP 快照）

> ⚠️ 下列数据仅反映 `2026-12-27 04:46` 瞬时快照，**以后续子代理收口后的全仓串行复测为准**。当前已明确禁止主会话打断子代理或额外并发启动 `cargo`，以避免加剧 `build/cargo-target/.cargo-lock` 锁等待。

### 2.1 当前可见证据（进行中波次）

| 模块 / 套件 | 命令（子代理当次运行） | 当次可见结果（04:46） | 备注 / 已知失败 |
| --- | --- | --- | --- |
| `lingtu_map_dufo` + `lingtu_maps_rt` | `cargo test -p lingtu_map_dufo -p lingtu_maps_rt -j 2 --offline` | **PASS（107/107，0 警告）** | `50` dufo + `48` maps_rt lib + `2` mapctl + `6` mapd + `1` maps_e2e；`prune.rs` 已同步新增 `skip_removed_and_backup_write: false`（全仓编译待复核） |
| `lingtu_mls_core`（V2-MLS-All-Fixer） | `cargo test -p lingtu_mls_core --lib --bin octoplanner3d_headless -j 2 --offline` | **前次 FAILED（153/154）；修复后复测无结果** | 前次 1 项阶梯保留断言失败；修复后的复测仍在运行/等锁，尚未完成 release 构建与 `official_global_planner.py` 复测 |
| `lingtu_nav_geom`（Phase1-NavGeom-Surgeon） | `cargo test -p lingtu_nav_geom -j 2 --offline` | **FAILED（50 passed / 10 failed）** | 35° 上楼运动学、`hit_bounds` 接入与去冗余改动后存在 10 项测试未对齐，子代理正在处理 |
| `lingtu_nav_local`（Phase1-NavLocal-Surgeon） | `cargo test -p lingtu_nav_local -j 2 --offline` | **FAILED（99 passed / 8 failed）** | 此前 `E0609` 编译错误已修，修后该次单测汇总 **99 passed / 8 failed**，尚待排查修复 |
| `lingtu_nav_ctrl`（Phase12-NavCtrl-Surgeon） | `cargo test -p lingtu_nav_ctrl --lib -j 2 --offline` | **FAILED（167 passed / 20 failed，172.88s）** | `task-117` 已结束；20 项失败涵盖**楼梯恢复、障碍、绕行、虚空和逆行**等核心安全与控速用例，收口后须逐项核对根因、检查测试覆盖并在最终工作区复测 |
| `lingtu_nav_rt`（Phase1-NavRT-Surgeon） | `cargo test -p lingtu_nav_rt --lib --test glass_eval -j 2 --offline` | **等锁中（尚无复测结果）** | 初测编译失败 **`E0560`**（`Header` 字段应为 `stamp` 而非 `stamp_sec`/`stamp_nanosec`），已修复，修复后的复测仍在等待 Cargo 锁 |
| Cargo 共享目录锁 | 共用 `build/cargo-target/.cargo-lock` | **存在排队锁等待** | 5 个子代理争抢同一目标目录锁导致复测排队拉长；收口前不再新起并发构建 |

### 2.2 基线 `HEAD` (`d40940dd` / PR #99) 已留档验证（供对比与回退参考）

以下结果为**本轮未提交改动之前**（`d40940dd`）的实测记录，**不代表当前脏工作区已通过**：
- `cargo check --workspace --bins --offline -j 2`：34/34 crate PASS，0 警告
- `lingtu_slam_core` + `lingtu_slam_rt`：172/172 PASS；Python 定位契约：20/20 PASS
- `lingtu_mls_core`：150/150 PASS；`official_global_planner.py`：7/7 PASS
- `lingtu_nav_geom` (60/60)、`lingtu_nav_ctrl` (191/191)、`lingtu_nav_rt --lib` (155/155)、`glass_eval` (19/19)
- `outdoor_local` 144 组步高：0–25 cm 12/12 放行，28–48 cm 0/12 全部阻断
- `local_avoidance_ab_bench` (17 场景)：0 碰撞，15/15 可通全到点
- Python 契约回归：assembly/nav/localization `321/321`、glass/route `23/23`、decision/memory `92/92`、VLN/world `9/9`

---

## 3. 安全专项与回归待验清单（收口后必须逐项实跑并填回本表）

| 验证维度 | 计划验证命令 / 套件 | 当前状态（04:46） |
| --- | --- | --- |
| **全仓构建** | `cargo check --workspace --bins --offline -j 2` | **未运行**（待 5 路收口） |
| **急停（E-STOP）** | `cargo test -p lingtu_motion_core -p lingtu_gateway -p lingtu_nav_rt --lib`（急停锁存、零速硬刹、恢复门控）+ `pytest tests/lingtu/test_mode_controller.py` | **未运行** |
| **指令超时 / 死人开关** | `motion_core` `cmd_vel_timeout_ms` / `runner.rs` 失联停机 + `nav_rt` `driver_control_stale` 取消任务 | **未运行** |
| **传感器 / 定位失效退化** | `cargo test -p lingtu_slam_core -p lingtu_slam_rt` + `nav_rt` 雷达断流/陈旧停止、SLAM `DEGRADED`/`Lost`/跳变安全回退 | **未运行** |
| **碰撞与速度限制** | `lingtu_nav_geom`、`lingtu_nav_local`、`lingtu_nav_ctrl`、`outdoor_local`（144 组步高）、`glass_eval`（19/19）、`local_avoidance_ab_bench`（17 场景）、`barn_routes`（BARN 300）、`tight_space_heading`、`nav_invariants_fuzz` | **未运行** |
| **故障退化** | `zero_disp_stall_escalates`（零位移升级 `REPLAN_STUCK`）、`required_dufo_fails_closed`（存图失败不覆盖旧图）、模式切换失败回退静止 `teleop_avoid` | **部分（DUFO 已过，其余未复测）** |
| **实扫 3D 路线与四号机双层楼梯** | `verify_v2_all.py`（80 条 + Z-shift + 4.15 m 护栏禁爬）+ 四号机 `map_1226_2240_fixed` 12 条跨层（`CF01–CF12`）与栏杆 OBB 复核 | **未运行** |
| **实机无运动 / 受监管运动验收** | 目标真机（Thunder V4 / Go2）现场上电、急停、重定位与低速实走 | **未执行（严禁以仿真替代）** |

---

## 4. 当前阻塞风险

1. **【P0 阻塞】5 个核心导航 crate 尚未全部编译与单测通过**：当前存在多项明确失败或无复测结果（`mls_core` 前次 `153/154` 复测待出、`nav_geom` `50 passed / 10 failed`、`nav_local` `99 passed / 8 failed`、`nav_ctrl` 已结束为 **`FAILED: 167 passed / 20 failed`（`172.88s`，涵盖楼梯恢复、障碍、绕行、虚空与逆行等）**、`nav_rt` 修完 `E0560` 后等锁尚无结果），在全仓清零失败、核对根因与覆盖并复跑安全专项前**严禁打包上机**。
2. **【P0 风险】跨 crate 语义联动风险**：本次同时修改了 `nav_local`（`kf_cols` 分离、`L_HIT/L_MAX`、Pass 2/4）、`nav_geom`（35° 上楼盒、`hit_bounds`、去冗余）、`nav_ctrl`（真随机 MPPI、放开 `vx<0`、自适应 ESS、去 `eval_batch4`/`act_bias_vy`）与 `nav_rt`（`ref_route_on_stair`、`scene.rs`、`scan_blocked` 减速），单 crate 通过不代表联合闭环安全，必须通过 `outdoor_local` + `glass_eval` + `local_avoidance_ab_bench` + `barn_routes` + `nav_invariants_fuzz` 联合验真。
3. **【P1 风险】Thunder V4 后顶 `lidar2` 净空未现场核对**：当前 `config/robots/doso/thunder_v4/robot.yaml` 保持保守配置 `collision_clearance_above: 0.35 m`（`h = 0.74 m`），上机前需核对目标机物理最高点（含后顶雷达/天线/顶载）是否 `<= 0.74 m`；若高于 `0.74 m` 必须先调大配置再跑。
4. **【P1 风险】实时动态/悬空障碍未经过真机闭环验证**：所有避障与楼梯结果仍为离线实扫或仿真，真机 Mid-360 振动、反光玻璃、低矮台阶与底盘延迟需按第 7 节分阶段受监管实测。
5. **【P2 风险】Cargo 目标目录并发锁等待**：5 个子代理串行争抢 `build/cargo-target/.cargo-lock`，可能拉长夜间收口时间；最终全量回归须在全部子代理空闲后串行执行。

---

## 5. 审阅与整合原则（子代理收口后立即执行）

1. 等 5 个子代理全部空闲后再做 `git diff` 逐 crate 审阅，优先检查：
   - **急停/硬刹底线**：任何改动不得延缓 E-STOP、失能、越界、`FinalSafety` 硬刹或超限台阶阻断；
   - **零静默吞错**：`DUFO required` 失败、悬崖/深坑、头顶碰撞（含楼梯底板 soffit、0.65 m 门框/桌腿、中庭楼梯、挂墙箱、45° 管道）均必须保持阻断；
   - **最小化冲突**：若某项 Phase 2 减法在联合回归中引入安全退化（如 `BARN`、`ab_bench`、`outdoor_local` 或 `glass_eval` 出现任意碰撞/失败），优先回退该局部删减、保安全底线通过。
2. 全部验证完成后，**覆盖更新本文件为 `FINAL` 最终交接报告**（填入全部真实命令、通过数、日志路径、残余失败项与明确 Go/No-Go 结论）；全程保持**不推送、不部署、不连接实机**。

---

## 6. 回退办法（若明早需要立即退回稳定版本）

> ⚠️ 执行回退前请确认没有仍在运行的子代理；以下均为本地操作，不触发推送。

### 方案 A：保留 PR #99 已验证基线（`d40940dd`），仅丢弃当前夜间未提交脏改动
```powershell
# 1. 先备份当前夜间 WIP 改动为补丁（防止丢失成果）
git diff > C:\Users\99563\lingtu-wip-backup-20261227.patch

# 2. 将工作区恢复到已通过全量回归的 PR #99 HEAD (d40940dd)
git checkout -- .
git status -sb
```

### 方案 B：完全回退到远端已合入主线 `origin/main`（`cdfb8b6d`）
```powershell
# 1. 先备份当前夜间 WIP 改动
git diff > C:\Users\99563\lingtu-wip-backup-20261227.patch

# 2. 清理未提交改动并切回 main (cdfb8b6d)
git checkout -- .
git checkout main
git status -sb
```

---

## 7. 受监管分阶段实机检查清单（待审核提案 — 当前 NOT READY 禁止执行运动步骤）

> **⚠️ 强制安全门禁与适用声明：**
> - **当前明确为 `NOT READY FOR FIELD DEPLOYMENT` 状态，严禁执行本清单中的任何运动步骤。**
> - 本清单仅为**待审核提案（Draft Proposal）**，不构成可直接执行的作业规程；须在最终交接报告解除全部阻塞并完成正式构建部署后，先由**机器人及场地负责人按设备厂商安全规程完成风险评估、硬件急停验证与物理隔离防护验收**，方可逐阶段放行。
> - **人员安全隔离原则**：测试期间所有人员必须**远离机器人运动包络及楼梯/高差跌落区域**；任何动态避让或路径阻挡验证**严禁人员进入行进路径**，必须使用适当的**非人体替代物**（如轻质可移动软质替代物）。
> - **非通用参数声明**：测试速度、测试距离、安全隔离半径与停机延时**均不设通用安全默认值**，须由现场负责人结合具体机型、载荷、地面附着与风险评估现场设定。
> - 本清单全部条目当前均为 **【未验证】** 状态。

### 阶段 0：断驱/静置检查（零运动，【未验证】）
- [ ] 核对机器人物理配置与 `robot.yaml` 一致（站立 `base_link` 离地高度、含顶载/后雷达最高点、传感器安装外参），由负责人按厂商规程复核急停、电池、散热与遥控接管优先级。
- [ ] 启动服务后检查 `lingtu status`、所有 systemd 服务健康、端口 `5050` 可达、雷达点云与 IMU 频率稳定、默认开机模式为 `teleop_avoid`。
- [ ] **实测硬件急停与软件 E-STOP**：触发急停确认驱动立即锁闭输出且 `mode_controller` 拒绝模式切换；复位后确认保持静止待命不自启动。
- [ ] **实测指令超时保护**：在无持续指令输入或受控模拟断链时确认 `cmd_vel_timeout_ms` 生效，底盘可靠归零。

### 阶段 1：静止感知与定位验证（零运动，【未验证】）
- [ ] 切换 `map` 静止观察：点云无明显歪斜、无自车体误检障碍、无持续重定位报错。
- [ ] 加载已有场地地图切入 `nav`（不下发目标）：在断驱/受控状态下确认初始重定位收敛及 `overlap` / `fitness` 与地图对齐精度（无穿墙/错层）。
- [ ] 受控验证传感器断流或重定位退化告警：确认系统按预期拦截或降级停机，不盲目输出速度。

### 阶段 2：隔离平地人工遥控与避障验证（`teleop` → `teleop_avoid`，【未验证】）
- [ ] 确认人员已撤离运动区、远程急停就绪后，按现场负责人设定的低速上限在 `teleop` 下测试前进/后退/横移/原地旋转，确认底盘响应无卡顿、无异常偏航。
- [ ] 切入 `teleop_avoid`，在行进前方布设明显的非人体软质障碍物及玻璃/反光面测试物：以负责人审定的低速逼近，确认平稳减速刹停且无高频顿挫；向远离障碍方向可顺畅退离。

### 阶段 3：隔离平地自主导航与非人体动态避障（【未验证】）
- [ ] 按现场负责人设定的距离与限速下发短距直线目标：检查起步、匀速、到点停稳平滑度，无 `driver_control_stale` 误取消。
- [ ] 在人员远离运动区的前提下，使用受控移动的**非人体替代物**横穿路径：确认实时避让或平稳让行，替代物移出后无残留“幽灵静态墙”持续堵死路径。
- [ ] 使用静态**非人体替代物**阻挡去路：确认持续受阻后按预期触发 `REPLAN_STUCK` 重规划或安全停机，不无限原地顶撞。
- [ ] 验证中途 `POST /api/v1/mode/stop`、软件急停与遥控器抢权：确认立即切回安全停机或遥控接管。

### 阶段 4：建图 → 存图 → 重载闭环（【未验证】）
- [ ] 在隔离平地完成建图并执行 `SaveMap`：核对 `metadata.json` 中 `dynamic_clean.applied == true`、`source_report.dynamic_filter.success == true`，且保存目录同时存在 `map.pcd` 与 `poses.txt` / `trajectory.txt`。
- [ ] 重载刚保存地图，在隔离平地完成一次受控短距往返验证。

### 阶段 5：复杂地形验证（坡道 / 楼梯 / 跨层，【未验证】）
- [ ] **严格放行前提**：仅在物理隔离防护与防跌落缓冲到位、远程硬件急停链路实测有效、人员完全撤出运动区与跌落区、并经受训场地/机器人负责人逐项确认后，方可按“缓坡 → 单段上行 → 单段下行 → 折返中间平台”顺序分步开展。
- [ ] 重点核查：上行接近梯口不误停、下行悬崖/台阶边缘不越界、折返中间平台远离栏杆角且不触发误杀、超限高台阶（高于设备配置上限）可靠拒行。
- [ ] 跨楼层点选目标时确认目标高度与楼层一致（若 API 省略 Z，多楼层必须返回 `409 ambiguous_goal_floor` 而非静默吸错层）。
