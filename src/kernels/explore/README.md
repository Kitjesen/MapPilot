# Autonomous Exploration (`src/kernels/explore/`)

Pure-Rust autonomous exploration core and standalone Zenoh runtime daemon.

| Crate | Path | Outputs | Role |
| --- | --- | --- | --- |
| `lingtu_explore_core_rs` | [`explore_core/`](explore_core/README.md) | `rlib` | Zero-dependency frontier extraction, keypose graph, and TARE exploration policy (`#![forbid(unsafe_code)]`). |
| `lingtu_explore_rt` | [`explore_rt/`](explore_rt/Cargo.toml) | `rlib`, bin `lingtu_explore_dds` | Standalone Zenoh exploration daemon and control state machine (`lt-explore.service`). |

Exploration goals are dispatched to `navd` over typed Zenoh topics; this group does not own final motion arbitration.
