# AGENTS.md

This file contains only repository-wide instructions that must stay in context
while changing LingTu. Operational commands, component catalogues, and detailed
architecture live in the linked documentation.

## HERO Anti-OverDefense

=== 范围约束(约束你提议什么修法,不约束你找什么)===
凡是这里真的有问题,都要报——包括听起来罕见但本项目确实会产生的情况。
然后把修法收在范围内:
1. 这不是一篇安全攻防论文。可以校验,禁止过度防御。除非本项目另有说明,默认操作者是
   自己机器上的合作者;如果它真有对手,它会写明,以那个范围为准。
2. 不要加哈希/校验和/指纹,除非它替代了一个实质上更贵的操作,并且结果会改变下一步做什么。
3. 禁止防御性脚手架:不为这里不会发生的情况加 feature flag、迁移框架、兼容层、包装层。
4. 禁止钻牛角尖:冷门编码、符号链接竞态、RTL 文本、毫秒级竞态一律不在范围内,
   除非该情况经由本项目**受支持的用法**可达——它的文档示例、它公开的接口、它真实的
   数据。可达即可,不需要你复现出来;但"理论上构造得出"不算。
5. 该判断的地方就判断,不要换成评分表、检查清单,或对已经定论的东西再跑一遍校验。
6. 以上都不覆盖用户、本项目自己的约定、或更高优先级规则明确要求的安全、迁移、校验与
   审阅。那些是被要求的,是活儿本身,不算范围外。
已经见过的形状,供你校准。是例子不是清单——一个真问题不会因为"长得像其中一条"就被驳回:
  H  为了比对两个表格的差异,给每一行都算哈希——直接比单元格就能回答
  H  写下一堆校验和文件,而没有任何代码会去读它们
  E  给一个没有用户、没有部署的应用做账号安全加固
  R  用一整夜对自己的补丁反复审计,而功能一行没写
  R  一个对任何提交都给不通过的审阅者
  O  一层守卫的理由是上一层守卫,而不是需求
另有两种长得像上面、但不是的。这些要报:
  ✓  用摘要比对来跳过重读一个你已经有的大文件
  ✓  本项目自己的文档示例就会产生的那种"听起来罕见"的输入
跑任何检查之前先回答:这次运行会检测出什么具体的失败?真出现了我下一步会做什么不同的事?
答不上来就别跑。
对的就说对。不要为了交差硬找问题。

## Code Simplicity

User requirements recorded on 2026-10-29:

- Do not speculate about rare races or edge cases and add complexity. Before
  adding optional protection, explain the concrete failure, observed likelihood
  (or state that it is unknown), and estimated code added. Get the user's
  agreement before implementing it; do not expand the agreed scope.
- Validate external data once at its owning entry boundary. Internal code uses
  the established types and guarantees; do not repeat the same defensive checks.
- Extract a function only when its logic is reused, it encapsulates substantial
  detail, or it represents an independent concept. Do not extract trivial code
  merely because the main function calls it once.
- Keep the main function focused on the normal business flow. Put substantial
  validation and implementation details in helpers under the preceding rule;
  do not turn the flow into a chain of trivial one-use wrappers.
- Comments explain non-obvious constraints and counterintuitive decisions.
  Do not narrate code whose purpose is already clear.
- Keep new function, variable, and test names concise (2-4 words, typically
  <= 36 characters); never encode full sentences or test conditions into
  symbol names. Put scenario details in a short comment above the symbol.

These rules do not remove the required trust-boundary, data-loss and motion-safety
work below. Domain decisions are distinct from repeated input validation.

## Project Boundary

LingTu is an autonomous-navigation system for quadruped robots. Field targets
are selected through the supported RobotConfig and RunPlan for each real
platform; do not hard-code one robot model as the product target. The native
field runtime uses the pure-Rust Zenoh 1.x + SHM (`lingtu_zenoh_bus`, OMG
XCDR1) cross-process data plane; historical `dds` names remain in CLI, config,
and topic contracts, and CycloneDDS (`ddsc`) is linked only inside
`lingtu_driver --features go2` for Unitree's external `unitree_sdk2`. Rust
(`src/kernels/`) owns field LiDAR, SLAM, maps, terrain, navigation, recording,
native gateway, and driver hot paths; Python owns the Host framework and
semantic/API layer.

Productization currently prioritizes the shared mapping -> map save/reload ->
localization -> autonomous navigation workflow, including safe task termination.
Do not narrow robot support during this simplification. Preserve existing
RobotConfig, calibration, and adapter boundaries; judge changes against the
delivery scope in [`docs/roadmap.md`](docs/roadmap.md).

Use the following terms with exactly one meaning:

| Term | Owns | Does not own |
| --- | --- | --- |
| `env` | The outer runtime environment. Public values are exactly `real` and `sim`. | Product behavior or an endpoint. |
| `Product` | Immutable, env-independent operating-mode declaration. | Deployment targets or runtime side effects. |
| `RunPlan` | Resolved Product inside one env, including concrete processes and Host configuration. | User intent or mutable runtime state. |
| `ProductControl` | The complete lifecycle transaction inside one fixed env. | Env switching or domain algorithms. |
| `Host` | Managed Python application containing Gateway, Agent, adapters, and selected Modules. | Native process ownership. |
| `Module` | Typed in-process Host runtime unit. | Cross-process lifecycle management. |
| `DDS` | Native typed cross-process data plane (implemented over Zenoh 1.x + SHM + XCDR1 via `lingtu_zenoh_bus`; legacy `dds` names retained). | Product policy or process lifecycle. |
| `RobotConfig` | Static physical robot, device, and calibration data used by `real`. | Runtime mode selection. |
| `Endpoint` | Concrete HTTP, DDS, or native-service access point. | An env or Product identity. |

## Product And Process Ownership

- Startup hardware assembly (`Profile`: `standard`, `camera`, `semantic` under
  `config/system/profiles/`) is launched once and stays resident (`lingtu up` /
  `lt-stack.target` on port `5050`). Default boot mode is `teleop_avoid`.
- Runtime mode transitions (`teleop`, `teleop_avoid`, `map`, `nav`, `explore`
  under `config/system/modes/`) run online without restarting services through
  `RuntimeModeController` (`src/lingtu/mode_controller.py`), exposed directly
  on `GatewayModule` at `/api/v1/mode` (`GET`, `POST /switch`, `POST /stop`)
  and `lingtu mode <mode>` / `lingtu status` / `lingtu down`.
- `tracking` and `inspection` are tasks/skills inside `nav` mode (enabled by
  the `camera` / `semantic` Profile), not separate top-level modes.
- Every online mode switch preserves motion-safety gates: block while
  `SaveMap` or `lingtu_recorder` is active, confirm `navd` zero-speed stop
  before reconfiguring `mapd`/`slamd`/`navd`/`lingtu_explore_dds`, and fall
  back safely to stationary `teleop_avoid` on failure.
- `lingtu.assembly` resolves startup configuration without side effects.
- Field lifecycle commands call `python -m lingtu.control` (`up`, `mode`,
  `status`, `down`) directly or via `scripts/lingtu`. Do not put mode policy
  or readiness loops in Bash.

## Dependency Direction

High layers may depend on lower layers only. Waypoint/path dispatch is message
flow, not a package dependency.

```text
All Modules -> core/ (Module, In/Out, Registry, utils, msgs)

nav/        must not import perception/, decision/, drivers/, gateway/
perception/ must not import nav/, decision/, drivers/, gateway/
decision/   consumes perception through runtime messages, not nav/gateway imports
drivers/    must not import nav/ or semantic code except lazy registration
gateway/    must not import nav/, semantic/, or drivers/
```

Use existing factories, registries, and `runtime.registry` before direct backend
imports. Machine-enforced ownership lives in
[`config/architecture_layers.yaml`](config/architecture_layers.yaml).

## Where Changes Belong

| Change | Source of truth |
| --- | --- |
| Startup hardware profiles and runtime modes | `config/system/profiles/*.yaml`, `config/system/modes/*.yaml`, `src/lingtu/assembly/profiles.py` |
| Online mode controller (shared real + sim) | `src/lingtu/mode_controller.py`, `src/gateway/routes/mode.py` |
| Product capabilities, logical roles, topics | `config/system/products/*.yaml` |
| Real or sim implementation mapping | `config/system/envs/*.yaml` |
| Product resolution and immutable artifact | `src/lingtu/run_plan.py`, `src/lingtu/assembly/compile_plan.py`, `src/lingtu/assembly/config/` |
| Public stack CLI (`up`/`mode`/`status`/`down`) | `src/lingtu/control.py` |
| Shared switch values | `src/lingtu/switch_contracts.py` |
| Real/systemd persistent stack start and stop | `src/lingtu/real/switch.py` |
| Sim/subprocess stack start and stop | `src/lingtu/sim/switch.py` |
| systemd process execution/readiness | `src/lingtu/real/systemd.py` |
| Sim direct-child execution | `src/lingtu/sim/process.py`, `src/lingtu/sim/identity.py` |
| Host Module graph | `src/lingtu/assembly/host/`, `src/runtime/host.py` |
| Physical devices and calibration | `config/robots/<vendor>/<model>/robot.yaml`, `config/devices.yaml` |
| Native algorithms/services | Their owning Rust crates under `src/kernels/` (and retained C++ seams under `src/`) |

## Runtime Safety Boundaries

- Product sources are ROS-free. Use native typed Zenoh/XCDR1 (`lingtu_zenoh_bus`)
  at process boundaries and direct calls inside one native service. ROS surfaces
  are explicit compatibility paths only.
- In `real`, native navigation owns final motion arbitration. Only
  `lingtu-driver` may forward the checked command to Brainstem. Do not bypass
  planning, safety, or the declared command owner.
- Keep the TopoNav3D + SCAN navigation chain based on 3D geometry. Fix
  collision, swept-path, ground-support, and elevation queries in 3D; do not
  substitute a 2D cost or traversability map. Local surface fits must preserve
  distinct surfaces at the same XY. Retain observed ground, unknown-space
  evidence, and the robot's executable motion constraints. A projection may
  suggest candidates or aid inspection, but cannot authorize motion.
- Global routes own support, step, slope and no-go regions. Support, step and
  slope are encoded once in the prepared multi-level surface graph (`TopoNav3D`
  / `lingtu_toponav`); route queries search that graph and apply only policy
  (bounds, no-go, temporary blocks) instead of re-sweeping every edge,
  connector and shortcut. Exact body-to-voxel collision belongs to SCAN, which
  checks the body against live data.
- Field `mapd` owns live map state, standalone traversability owns
  `/nav/traversability`, and save-time pruning owns persistent-map cleanup.
  Python map layers are development/simulation fallbacks and must not compete
  with field owners.
- The real `nav` Product consumes native `slamd` status through its adapter.
  Do not switch it to a managed localizer without intentionally changing
  process and sensor ownership.
- A local test does not prove simulation; simulation does not prove the field;
  a running process does not prove readiness for motion.
- Preserve calibration and bounded tuning knobs at hardware boundaries. Keep
  the selected platform's architecture, accelerator availability, and native
  memory behavior in mind.

## Working Rules

- Prefer deletion and existing utilities over new abstractions or dependencies.
- For navigation behavior or threshold changes, compare against a pinned official upstream implementation and its parameters. Record the local difference, its reason, and matched before/after evidence; do not present local extensions as upstream defaults.
- Keep diffs small, reversible, and behavior-preserving unless behavior change
  is explicitly requested.
- Do not add dependencies without explicit approval.
- Preserve unrelated user or teammate changes in a dirty worktree.
- New Python comments are English; legacy Chinese comments may remain.
- Treat trust-boundary validation, data-loss prevention, motion safety, and
  explicitly required migration/compatibility work as required work, not
  over-defense.
- Critical shared surfaces require extra care: runtime Module/Host assembly/stream/
  registry, Product compilation and control, navigation safety, robot/device
  configuration, and explicit full-stack wiring.

## Verification

- Before running a check, name the concrete failure it can reveal and what
  would change if it fails.
- Run the narrowest test that proves the modified behavior, then only the
  directly affected lint/type/build checks.
- Do not claim hardware behavior without evidence from the named target
  platform. Keep local contract, native MuJoCo, field no-motion, and supervised
  field-motion evidence distinct.
- Known repository-wide baseline failures do not excuse new diagnostics on the
  touched surface; report both separately.

## Current References

- Architecture index and sources of truth:
  [`docs/architecture.md`](docs/architecture.md)
- Current documentation and claim boundaries: [`docs/README.md`](docs/README.md)
- Product/runtime-graph contract:
  [`config/system/README.md`](config/system/README.md)
- ProductControl package guide: [`src/lingtu/README.md`](src/lingtu/README.md)
- Products, environments, lifecycle, and build: [`docs/getting-started.md`](docs/getting-started.md)
- Robot-side operations: [`docs/operations.md`](docs/operations.md)
- Go2/NX connections and field handoff:
  [`docs/operations/go2-offline-mapping.md`](docs/operations/go2-offline-mapping.md)
- Validation levels and gates: [`docs/testing.md`](docs/testing.md)
- Simulation architecture: [`sim/ARCHITECTURE.md`](sim/ARCHITECTURE.md)
- External/Gateway integration boundary: [`docs/api.md`](docs/api.md)


<!-- harness2-native:start -->
## Harness2 workflow improvement

For an explicit `$harness2` request or recurring task-procedure failures that benefit from comparison, load `C:/Users/99563/.codex/skills/harness2/SKILL.md` and read `.harness2/profile.json`. Use a bounded offline comparison inside the current task workflow; retain its owner, acceptance criteria, budget, and continuation state. Refresh latest task facts before probing. Ordinary edits keep their existing domain workflow.
<!-- harness2-native:end -->
