# `lingtu_map_core_rs` (`src/kernels/maps/map_core`)

Zero-dependency (`std`-only) Rust spatial, voxel, occupancy, surface, DUFOMap dynamic-point cleaning, no-go, stair, PCD, and 2D grid artifact compute kernel for LingTu maps.

## Boundary Contract

- **Crate types**: `rlib` + standalone `prune` binary (`src/bin/prune.rs`).
- **Safety**: Pure algorithm modules carry `#![forbid(unsafe_code)]`.

## Modules

1. `no_go.rs`: AABB, segment, and swept-cylinder `NoGoRegion` intersection geometry (single and batch), region validation, and strict JSON parse/serialization.
2. `stairs.rs`: 3D stair flight tread/landing surface fitting & chain recognition, surface containment checks, stair annotation validation, JSON formatting, and POI TSV parsing.
3. `voxel.rs`: 3D spatial-hash voxel layer with range/Z/retention-window filtering, column carving, decay/pruning, nearest-K ROI & 2D window snapshots, and observed-free clearing.
4. `block_grid.rs`: Sparse persistent 3D block grid with block-cached single/multi-origin 3D DDA ray integration, atomic capacity preflight, column/Z-band clearing, decay, deterministic ROI snapshots, and FNV-1a verified `LTBGRID\0` binary serialization.
5. `rolling_occupancy.rs`: Live 3D ring-buffer rolling occupancy grid with sliding-window roll, 3D raycast log-odds & unresolved-hit integration, hit-bounds tracking, incremental `u16`-refcounted inflation, TTL decay, volume observed-free queries, 2D Z-band projection, and packed bitset snapshots.
6. `pcd.rs`: Memory-safe PCD v0.7 reader/writer/validator/sampler/filter supporting `ascii`, `binary` (including PCL page padding), and `binary_compressed` (safe bounds-checked LZF decompression).
7. `grids.rs`: Slicing-by-8 IEEE 802.3 CRC32, stored-ZIP/NPZ & NPY v1/v2/v3 codecs, 1D/2D Felzenszwalb-Huttenlocher EDT + signed ESDF + finite-difference gradients, traversability cost fusion, and PGM P5 encoding.
8. `spatial_chunks.rs`: `LTCHNK01` spatial tile bucketing, AABB bounds computation, and deterministic sorted manifest/tile binary encoding.
9. `exploration_projection.rs`: Live 3D `RollingOccupancySnapshot` -> 2D `ExplorationGridSnapshot` column projection and conservative circular obstacle inflation.
10. `edit.rs`: Pure-Rust 3D KD-tree, voxel downsampling, statistical outlier removal (SOR), radius outlier filter, DBSCAN clustering, deterministic RANSAC multi-plane crop, AABB box crop, and synthetic plane generation.
11. `surface.rs`: Multi-level 3D `SurfaceIndex` built from point clouds or voxel spans, 2D EDT bounded hole completion with known-free & headroom checks, height/occupancy/region queries, binary serialization, and JSON preview generation.
12. `dufo.rs`: Streaming DUFOMap dynamic-point cleaner with signed voxel-key coordinate math, 3x3x3 bitwise erosion, `std::thread::scope` parallel scan/mask execution, field-preserving ASCII/binary/LZF PCD I/O reusing `crate::pcd`, and transactional save/backup.
13. `under_floor.rs`: Save-time removal of below-floor returns whose ray would pass through an observed floor slab (specular floor reflections, multipath). Runs inside `clean_static_map` after the DUFOMap mask; `prune --keep-under-floor` disables it. See [Under-floor cleanup](#under-floor-cleanup).

## Primary Rust Consumers

- `src/kernels/maps/maps_rt` (`mapd`, `lingtu-mapctl`)
- `src/kernels/slam/slam_rt` (`slamd`, `slamctl`)
- `src/kernels/nav/nav_rt` (`navd`, `lingtu_traversability_dds`)
- `src/kernels/maps/map_core/src/bin/prune.rs` (`prune`)

## Under-floor cleanup

`under_floor.rs` removes saved-map points below the local floor whose sensor-to-point ray contradicts an observed solid floor slab (e.g., specular floor reflections that DUFOMap's free-space test cannot reach), completes co-located strictly-below-floor mirror-ghost clusters across glossy no-return floor patches (local `0.30 m` 3D components with `>=5` and `>=50%` Pass-3-proven voxels), and removes lone deep isolated spikes (`>1.0 m` below local floor with zero neighboring kept `0.1 m` voxels within `0.35 m`). It reuses the scan slices verified during `clean_static_map` with deterministic `std::thread::scope` parallelism, checks area-dense 2D floor evidence plus immediate `3x3` center coverage above grazing rays, uses a `5x5` solid floor patch (with 4-cardinal surrounded holes in `7x7`, plus outer-ring forward-corridor allowance for `13..30 deg` moderate-steep specular rays), falls back to the local fitted floor plane on gentle (`<=3 deg`) slopes, and skips non-planar/stair keyframes. Removed points are written to `map.removed.pcd` alongside DUFOMap removals; pass `--keep-under-floor` to `prune` to disable it.

## Test & Benchmark

```bash
cargo test --manifest-path src/kernels/maps/map_core/Cargo.toml --release -- --nocapture
```
