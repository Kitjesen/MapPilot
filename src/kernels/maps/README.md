# Native Maps & DUFOMap Cleanup (`src/kernels/maps/`)

Pure-Rust live 3D mapping daemon (`mapd`), saved-map activation CLI
(`lingtu-mapctl`), DUFOMap dynamic-point cleaner (`prune`), and zero-dependency
3D map/occupancy/surface kernels.

## Crates

| Crate | Path | Binaries / Artifacts | Owns |
| --- | --- | --- | --- |
| `lingtu_map_io` | [`map_io/`](map_io/Cargo.toml) | `rlib` (safe submodules) | Sparse `block_grid`, PCD v0.7 ASCII/binary/LZF I/O, editing/crop, EDT/ESDF grids, 3D `no_go`, spatial chunks |
| `lingtu_map_occ` | [`map_occ/`](map_occ/Cargo.toml) | `rlib` (safe submodules) | Rolling 3D occupancy ring, voxel spatial hash, exploration 2D projection |
| `lingtu_map_dufo` | [`map_dufo/`](map_dufo/Cargo.toml) | `rlib` (safe submodules) | Streaming DUFOMap dynamic-point cleaner, under-floor reflection cleanup, stair & multi-level `SurfaceIndex`, `map_audit` |
| `lingtu_map_core_rs` | [`map_core/`](map_core/README.md) | `rlib`, `prune` | Compatibility facade re-exporting `map_io`/`map_occ`/`map_dufo` plus standalone `prune` CLI |
| `lingtu_maps_rt` | [`maps_rt/`](maps_rt/Cargo.toml) | `mapd`, `lingtu-mapctl` | Resident Zenoh `mapd` daemon, `MapStore`, `ActivationCoordinator`, transactional `SaveCoordinator` (triggers `toponav3d_headless --prebuild`) |

See [`prune.md`](prune.md) for DUFOMap save-time cleanup rules and
[`docs/map-pipeline.md`](../../../docs/map-pipeline.md) for the 4-stage map pipeline.

## Build & Test

```bash
bash scripts/build/build_mapd.sh
cargo test --release -p lingtu_map_io -p lingtu_map_occ -p lingtu_map_dufo -p lingtu_map_core_rs -p lingtu_maps_rt
```
