# src/ - LingTu source layout

`src/` uses one placement rule: code lives with the function that owns it.
Products and operating modes do not get parallel source trees. Mode and profile
declarations live in [`config/system/`](../config/system/README.md), while
[`lingtu/`](lingtu/README.md) resolves them and owns lifecycle control.

## Directory map

The physical layout is intentionally flat (13 functional roots). The category
column is a reading aid only; do not add wrapper directories (`capabilities/`,
`platform/`, `compute/`, `common/`, `misc/`).

| Category | Package guide | Owns |
| --- | --- | --- |
| Product control | [`lingtu/`](lingtu/README.md) | ProductControl public lifecycle (`up`/`mode`/`status`/`down`), assembly, `RuntimeModeController`, and real/sim execution routing. |
| Runtime platform | [`runtime/`](runtime/README.md) | Host Module, typed `In`/`Out` ports, registry, HostBuilder, local delivery, and TF. No Product parsing or process orchestration. |
| Runtime platform | [`message/`](message/README.md) | Canonical topic metadata (`topics/*.yaml`), IDL, and generated Python/Rust contracts. |
| Runtime platform | [`transport/`](transport/README.md) | Native DDS QoS profiles and Python ctypes bridge (`zenoh_client.py`) over `lingtu_zenoh_bus`. |
| Runtime platform | [`gateway/`](gateway/README.md) | REST, SSE, WebSocket, MCP, media, visualization, and external command/status services. |
| Runtime platform | [`diagnostics/`](diagnostics/README.md) | Field readiness, DDS probes, and runtime evidence helpers. |
| Capability | [`drivers/`](drivers/README.md) | Robot and sensor backends plus hardware/simulation adapters. |
| Capability | [`localization/`](localization/README.md) | SLAM, localization, relocalization, and GNSS fusion Host adapters. |
| Capability | [`nav/`](nav/README.md) | Navigation commands, goals, skills, inspection facade, and native client adapters. |
| Capability | [`perception/`](perception/README.md) | Detection, encoding, tracking, scene graph, and reconstruction Host modules. |
| Capability | [`decision/`](decision/README.md) | Goal reasoning, semantic planning, task decomposition, and visual servo. |
| Capability | [`memory/`](memory/README.md) | Semantic, episodic, tagged, vector, temporal, and graph-backed memory ([glossary](memory/GLOSSARY.md)). |
| Shared compute | [`kernels/`](kernels/README.md) | Pure-Rust Cargo workspace ([`Cargo.toml`](../Cargo.toml)) owning field LiDAR, SLAM, maps, terrain, navigation, exploration, recording, native gateway, perception kernels, and driver hot paths. |

`real/` and `sim/` below an owner describe environment implementations, not
Product ownership. Pure-Rust field services live under `src/kernels/` — for
example `navd` (`src/kernels/nav/nav_rt/`), `lingtu_explore_dds`
(`src/kernels/explore/explore_rt/`), `mapd`/`prune` (`src/kernels/maps/`), and
`lingtu_recorder` (`src/kernels/recording/`).

Create lower-level folders only when the owner needs them (`modules/`,
`adapters/<protocol>/`, `real/` or `sim/`). Repository-owned tests live under
root [`tests/`](../tests/README.md), grouped by source owner.

## Source and install boundary

Language does not decide the top-level directory; ownership does. Pure-Rust
crates under `src/kernels/` (built from root [`Cargo.toml`](../Cargo.toml)) own
field hot paths and daemons; Python owns the Host, semantic, and API layers.

```text
src/<owner>/                              checked-in source
  -> build/<component>/                   ignored compilation tree
  -> install/<platform>-<arch>/<config>/  ignored bin/lib/etc/share prefix
  -> dist/                                ignored release archives
```

Do not add `src/bin/`, a tracked root `bin/`, or production references to
`build/`.

### CLI packaging boundary

- Python lifecycle CLI: `pyproject.toml [project.scripts]` exposes `lingtu`
  (`lingtu.control:main`, also wrapped by `scripts/lingtu`) for `up`/`mode`/`status`/`down`.
- Native Rust gateway CLI: `src/kernels/gateway/gateway_rt` builds `lingtu_gateway`
  and a standalone Rust `lingtu` binary (`gateway_rt/src/bin/lingtu.rs`). Do not
  install both `lingtu` executables on the same `PATH` without explicit intent;
  see [`src/kernels/gateway/README.md`](kernels/gateway/README.md).

## Runtime entries & boundaries

- **Lifecycle**: `lingtu up` / `lingtu mode` / `lingtu status` / `lingtu down`
  (`python -m lingtu.control`) -> `ProductControl` -> `real` or `sim`.
- **Host**: `python -m lingtu.real.host` -> `lingtu.assembly` -> managed Host
  Module graph (`src/runtime/host.py`). Development `HostBuilders` keep the same
  native command and status contracts and do not install a second Python planner
  or motion controller.
- **Dataflow & import direction**: Authoritative navigation chain and layer
  import rules live in [`docs/architecture.md`](../docs/architecture.md),
  [`docs/runtime.md`](../docs/runtime.md), and the machine-enforced
  [`config/architecture_layers.yaml`](../config/architecture_layers.yaml).
  Verify changes with `python tools/validate/validate_architecture_boundaries.py`.
