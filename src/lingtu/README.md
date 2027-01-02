# LingTu Runtime Stack & Online Mode Control

LingTu separates **boot-time hardware assembly (`Profile`)** from **online operating modes (`Mode`)**:

- **Boot once (`lingtu up` / `lt-stack.target`)**: Launches the persistent native stack (`lidar`, `driver`, `slamd`, `mapd`, `traversability`, `navd`, `explore`, and `Host` listening directly on HTTP port `5050`) in default `teleop_avoid` mode. Profiles (`standard`, `camera`, `semantic` under `config/system/profiles/`) select hardware and perception modules.
- **Switch online (`lingtu mode` / `POST /api/v1/mode/switch`)**: `RuntimeModeController` (`src/lingtu/mode_controller.py`) transitions cleanly across the five first-class modes without restarting processes or dropping Web/SSE connections:
  - `teleop`: direct manual teleoperation (no local obstacle avoidance)
  - `teleop_avoid`: default standby; SCAN obstacle-avoiding teleop (hold `M` for raw manual escape)
  - `map`: live mapping or resume mapping (`--map NAME`), with toggleable SCAN obstacle avoidance (`--avoid` / `--no-avoid`)
  - `nav`: saved-map localization + autonomous navigation (`--map NAME`, optional `--initial-pose`), absorbing `tracking` and `inspection` as nav tasks/skills
  - `explore`: autonomous exploration (live mapping when `--map` omitted; saved-map coverage when `--map` provided)
- **Shut down (`lingtu down`)**: Confirms zero-speed stop and stops the persistent stack.

## Quick Start

```bash
# Start persistent stack once (defaults to teleop_avoid)
scripts/lingtu up --robot doso/thunder_v4 --env real --profile standard

# Switch modes online without restarting services
scripts/lingtu mode map --avoid
scripts/lingtu mode nav --map office --initial-pose 0 0 0
scripts/lingtu mode explore --map office
scripts/lingtu mode teleop_avoid

# Inspect live mode and stop cleanly
scripts/lingtu status --json
scripts/lingtu down
```

Remote HTTP/gRPC access to an already running robot belongs to `lingtu.sdk` (`/api/v1/mode`, `/api/v1/mode/switch`, `/api/v1/mode/stop`).

Standalone camera, LiDAR, SLAM, navigator, and detector wrappers were removed.
Those capabilities live in domain Module packages and are selected by
`lingtu.assembly`; the internal Host module assembly mechanism remains in
`runtime.host`.

Host is still part of the formal Product runtime. On real hosts,
`lt-host.service` defaults to pure-Rust `lingtu_gateway`
(`LINGTU_GATEWAY_IMPL=rust`, with optional `lt-agent.service` on `5053`) and
runs [`real/host.py`](real/host.py) when `LINGTU_GATEWAY_IMPL=python`; the
simulation entry [`sim/host.py`](sim/host.py) runs as a direct child. Both load
the RunPlan
published by ProductControl, build and start the selected Module graph, and
stop it on exit. Host carries Gateway, semantic/Agent tasks, and native-state
adapters; native Rust services (`src/kernels/`) own field LiDAR, SLAM, map state,
terrain/traversability, navigation, exploration, and driver hot paths.

Host module assembly is local to the Python Host. It does not start those native
services. See [Assembly](assembly/README.md) for the graph, configuration
precedence, and internal path changes.

## Remote Python SDK

The standalone Python SDK (`LingTuClient`, `AsyncLingTuClient`, `lingtu-sdk`)
lives in `src/lingtu/sdk/` and connects to Gateway (`port 5050`) over HTTP,
SSE, and optional WebSockets — including online mode control (`system.mode_status`,
`system.switch_mode`, `system.stop_mode` over `/api/v1/mode*`).

- Shared domain semantics, auth, SSE, WebSocket, and teleop guide: [`sdk/README.md`](../../sdk/README.md)
- Standalone Python wheel packaging and usage: [`sdk/python/README.md`](../../sdk/python/README.md)
- Complete generated HTTP and client method reference: [`docs/api.md`](../../docs/api.md)

## Layout

| Path | Responsibility |
| --- | --- |
| `control.py` | Public persistent-stack CLI (`up`, `mode`, `status`, `down`) |
| `mode_controller.py` | Unified online 5-mode controller (`teleop`, `teleop_avoid`, `map`, `nav`, `explore`) |
| `products.py` | Shared lifecycle parsing through `ProductLifecycle.from_spec` and operator metadata |
| `run_plan.py` | Internal resolved Product data and JSON load/save |
| `real/` | Real-robot switch transaction and systemd ownership |
| `sim/` | Simulation switch transaction and direct child ownership |
| `assembly/` | Product compilation and internal Host module assembly |
| `assembly/compile_plan.py` | Compile one immutable RunPlan and rebuild its declared Host graph |
| `assembly/config/` | Resolve Product/Env inputs, endpoint bindings, native parameters, and simulation data |
| `assembly/graph/` | Product/Env declarations, variant resolution, process contracts, and validation |
| `assembly/host/` | Build selected Modules, connect them, and supply the concrete native-state bridge and plugin catalog |
| `assembly/build_scripts.py` | Select native build scripts from declared process roles |
| `sdk/` | Remote Gateway client |

Product behavior is declared in `config/system/products/*.yaml`.
Assembly translates `host.capabilities` into Modules and contributes the
Product's final topics, capabilities, and navigation values to the private
execution snapshot. ProductControl applies session `parameter_overrides` during compilation;
runners execute that snapshot. `RunPlan` is its current internal file format,
not a second public lifecycle API.

`load_runtime_graph()` returns raw Product declarations, including variants.
The compiler resolves the selected variant and passes Product identity, required
topics/capabilities, and the internal execution snapshot explicitly to Host
assembly. `host.config`
contains Module configuration; it does not carry hidden `_product` or `_run_plan`
metadata.

Variant selection happens once. `product_requirements()` only validates the
already selected declaration; there is no separate `ProductRuntime` object.
The generic runtime does not load this graph. Topic loading is owned by
`message/catalog.py`, shared by the graph, runtime routes, and the generator.

The internal snapshot stores navigation settings in `launch.native_nav` and other process
environment values in `launch.process_environment`. Its
`native_process_environment` property renders the final environment for process
launch. Navigation settings are never decoded back from environment strings.
The internal RunPlan v11 records each process's activation requirement. Regenerate
older plans through ProductControl; callers should not load or edit them directly.
The `map/camera` and `nav/camera` variants explicitly own a nonblocking `video`
process. A preview failure is reported under `degraded`; core process readiness,
rollback and stop requirements remain mandatory. Product status queries inspect
the optional process again, so a later failure or source recovery is visible.

Runtime status and message conversion have separate owners:

| Path | Responsibility |
| --- | --- |
| `gateway/services/runtime_facts.py` | Capture one lock-consistent set of Gateway runtime facts |
| `gateway/navigation/status.py` | Evaluate navigation admission and publish the shared public navigation projection |
| `gateway/services/runtime_status.py` | Project localization and runtime identity |
| `runtime/endpoints/dds/adapters.py` | Convert DDS payloads into Python Module messages |
| `assembly/host/native_state_bridge.py` | Receive, deduplicate, and publish those messages inside Host |

## Testing

```bash
python -m pytest \
  tests/lingtu \
  tests/lingtu/real \
  tests/lingtu/sim \
  tests/lingtu/assembly \
  tests/lingtu/sdk
```
