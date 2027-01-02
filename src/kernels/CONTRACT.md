# LingTu Compute Kernel & Native Runtime Contract

This directory is the Rust workspace root for LingTu's deployable compute
kernels and pure-Rust native runtime services. Core algorithms stay behind
small, deterministic, language-neutral boundaries independent of Python Host
orchestration.

## What Belongs Here

1. **Portable compute kernels** (`*_core`, `nav_geom`, `nav_local`, `nav_ctrl`,
   `map_io`, `map_occ`, `map_dufo`, `pointcloud_codec`, `vision_core`,
   `camera_lidar_optimizer`):
   - Localization math, LiDAR-inertial update, ICP/GICP registration, and PGO.
   - Terrain, elevation, DUFOMap pruning, occupancy, MLS routing, and safety kernels.
   - Local planning (ESDF-MPPI), path safety, exploration, inspection, and tracking kernels.
   - Zero-copy codec, perception, and calibration kernels behind C ABI or PyO3 boundaries.
2. **Native Rust runtime services** (`*_rt`, `drivers/*`, `media/*`,
   `recording_cli`, `sim_adapters`, `transport/zenoh_bus`):
   - Pure-Rust Zenoh/SHM/XCDR1 daemons, sensor/driver bridges, and field CLIs
     that consume the compute kernels above over typed cross-process contracts.

What does **not** belong here:

- ROS2 nodes, launch files, systemd unit files, or shell deployment scripts.
- Python Module lifecycle, HostBuilder wiring, logging dashboards, or UI code.

## Required Boundary

Every in-process or cross-process kernel exposes one of these boundaries:

- `rlib`: internal pure-Rust dependency consumed by native `*_rt` services.
- `c_abi`: hot-path in-process ABI (`cdylib` / `staticlib`, or safe PyO3 in
  `vision_core`) for Python, Rust, Dart FFI, or C++ callers.
- `process_abi`: coarse planner/optimizer or daemon boundary over Zenoh/XCDR1,
  files, JSON lines, or a local service process.

Do not expose C++ classes, Python objects, STL containers, exceptions, or
allocator ownership across a stable `c_abi` boundary.

## C ABI Rules

Use fixed-width fields only:

- `uint32_t`, `uint64_t`, `int32_t`, `float`, `double`.
- Pointers to caller-owned contiguous buffers.
- Explicit count, stride, dtype, frame, timestamp, and unit fields.

Required exported probes:

- ABI version.
- Config struct size.
- Input struct size.
- Output struct size.
- Optional field-offset probes when structs are not trivially obvious.

Required lifecycle:

- `create`
- `destroy`
- `reset`
- `configure`
- `step` or `process`
- `last_error` or diagnostic output

## Language & Workspace Strategy

- Pure Rust (`edition = "2021"`) is the default implementation language for
  both compute kernels and native field runtimes, with `#![forbid(unsafe_code)]`
  preferred on pure algorithm modules.
- Legacy C++ compute kernels in `nav/`, `maps/`, `slam/`, and `recording/` have
  been retired; only thin vendor C/C++ shims remain where required by hardware
  SDKs (`drivers/motion_core/cpp/`, `media/camera_rt/cpp/`).
- All 39 workspace crates inherit shared `version` and `edition` from
  `[workspace.package]` in root [`Cargo.toml`](../../Cargo.toml), and multi-crate
  external dependencies inherit from `[workspace.dependencies]` (with
  `transport/zenoh_bus` pinning its own Zenoh feature-unification block).
- Python remains orchestration and fallback. Python fallback is useful for dev
  and smoke tests, but it is not the production hot path.

## Fixture Rules

Each migrated kernel needs golden fixtures before replacement:

- `manifest.json` with schema version, units, frames, tolerances, and source.
- Binary arrays as `.npy` or `.npz` when NumPy is already available in tests.
- A small JSON fixture is acceptable for scalar/state-machine kernels.
- The reference implementation, Python fallback, and Rust kernel must run the
  same fixture and produce equivalent output within the declared tolerance.

## Current Kernel Catalog

The Python-facing kernel migration catalog is defined in
[`catalog.py`](catalog.py), and the authoritative Rust workspace inventory lives
in root [`Cargo.toml`](../../Cargo.toml) (grouped by domain in
[`README.md`](README.md)).

Do not add placeholder target directories here for speculative rewrites.
