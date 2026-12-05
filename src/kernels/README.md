# Compute Kernels & Native Rust Workspace

`src/kernels/` is the home for LingTu's Rust workspace crates: portable compute
kernels (`c_abi` / PyO3 / `process_abi`) and native Rust runtime services built
from the root [`Cargo.toml`](../../Cargo.toml).

Owning Python domains (`src/lingtu/`, `src/gateway/`, `src/perception/`,
`src/decision/`, `src/nav/`) orchestrate product lifecycle, HostBuilder wiring,
and fallback paths; hot compute and native services live here.

## Plain Meaning

```text
Python Host Module = owns Host wiring, ports, semantic APIs, and fallbacks
src/kernels/       = Rust compute kernels and native runtime binaries
```

## Domain Map

| Path | Role |
| --- | --- |
| `FILES.md` | Complete crate-by-crate index (mirrors root `Cargo.toml`) |
| `catalog.py` | Python-facing migration catalog (`KERNEL_TARGETS`) |
| `CONTRACT.md` | ABI, fixture, and boundary rules |
| `calibration/` | Camera-LiDAR CT-ICP / CT-GICP optimizer (`camera_lidar_optimizer`) |
| `drivers/` | GNSS DDS, Livox LiDAR stream, motion core (`gnss`, `livox_lidar`, `motion_core`) |
| `explore/` | Exploration frontier & DDS service (`explore_core`) |
| `gateway/` | Native Rust gateway/CLI (`gateway_rt`) & PCLD/voxel codec (`pointcloud_codec`) |
| `maps/` | Map core & `mapd`/`prune` service (`map_core`, `maps_rt`) |
| `media/` | Camera DDS runtime & WHEP/WebRTC streaming (`camera_rt`, `whep_server`) |
| `nav/` | Navigation core, MLS planner, inspection, client FFI & `navd` (`nav_core`, `mls_core`, `inspection_core`, `nav_client`, `nav_rt`) |
| `perception/` | Safe PyO3 zero-copy perception/tracking/scene-graph/goal/frontier kernel (`vision_core`) |
| `recording/` | Native MCAP/DDS recording core & CLI (`recording_core`, `recording_cli`) |
| `sim/` | Simulation adapters (`sim_adapters`) |
| `slam/` | LiDAR frontend, pose-graph optimization & `slamd`/`slamctl` (`lidar_frontend`, `map_opt_core`, `slam_rt`) |
| `transport/` | Zenoh / DDS transport bus (`zenoh_bus`) |

## Build & Test

```bash
# Run default workspace tests (all non-PyO3 crates)
CARGO_TARGET_DIR=build/cargo-target cargo test

# Build & install Python vision_core extension into build/kernels/
bash scripts/build/build_python_kernels.sh

# Run vision_core unit tests (without extension-module so libpython links)
CARGO_TARGET_DIR=build/cargo-target cargo test --manifest-path src/kernels/perception/vision_core/Cargo.toml --no-default-features

# Build full native field workspace via Makefile
make build-rust
```

## Boundary Rule

Keep Python Module lifecycle, HostBuilder wiring, and deployment scripts out of
`src/kernels/`. Cross-process boundaries use typed DDS/Zenoh contracts;
in-process Python boundaries use C ABI (`cdylib`) or safe PyO3 (`vision_core`)
with pure-Python fallbacks preserved where required.
