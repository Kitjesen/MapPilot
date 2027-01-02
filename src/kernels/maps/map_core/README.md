# `lingtu_map_core_rs` (`src/kernels/maps/map_core`)

Compatibility facade crate (`std`-only) re-exporting LingTu's three acyclic map kernel crates (`lingtu_map_io`, `lingtu_map_occ`, and `lingtu_map_dufo`) and providing the standalone `prune` binary (`src/bin/prune.rs`).

## Boundary Contract

- **Crate types**: `rlib` + standalone `prune` binary (`src/bin/prune.rs`).
- **Safety**: Pure algorithm modules in the underlying crates carry `#![forbid(unsafe_code)]`.

## Re-exported Modules

### `lingtu_map_io` (`../map_io`)
1. `block_grid`: Sparse persistent 3D block grid with block-cached single/multi-origin 3D DDA ray integration, atomic capacity preflight, column/Z-band clearing, decay, deterministic ROI snapshots, and FNV-1a verified `LTBGRID\0` binary serialization.
2. `common`: Shared point and map-kernel primitives.
3. `edit`: Pure-Rust 3D KD-tree, voxel downsampling, statistical outlier removal (SOR), radius outlier filter, DBSCAN clustering, deterministic RANSAC multi-plane crop, AABB box crop, and synthetic plane generation.
4. `grids`: Slicing-by-8 IEEE 802.3 CRC32, stored-ZIP/NPZ & NPY v1/v2/v3 codecs, 1D/2D Felzenszwalb-Huttenlocher EDT + signed ESDF + finite-difference gradients, traversability cost fusion, and PGM P5 encoding.
5. `no_go`: AABB, segment, and swept-cylinder `NoGoRegion` intersection geometry (single and batch), region validation, and strict JSON parse/serialization.
6. `pcd`: Memory-safe PCD v0.7 reader/writer/validator/sampler/filter supporting `ascii`, `binary` (including PCL page padding), and `binary_compressed` (safe bounds-checked LZF decompression).
7. `spatial_chunks`: `LTCHNK01` spatial tile bucketing, AABB bounds computation, and deterministic sorted manifest/tile binary encoding.
8. `terrain_semantics`: Shared terrain semantic types and helpers.

### `lingtu_map_occ` (`../map_occ`)
1. `exploration_projection`: Live 3D `RollingOccupancySnapshot` -> 2D `ExplorationGridSnapshot` column projection and conservative circular obstacle inflation.
2. `rolling_occupancy`: Live 3D ring-buffer rolling occupancy grid with sliding-window roll, 3D raycast log-odds & unresolved-hit integration, hit-bounds tracking, incremental `u16`-refcounted inflation, TTL decay, volume observed-free queries, 2D Z-band projection, and packed bitset snapshots.
3. `voxel`: 3D spatial-hash voxel layer with range/Z/retention-window filtering, column carving, decay/pruning, nearest-K ROI & 2D window snapshots, and observed-free clearing.

### `lingtu_map_dufo` (`../map_dufo`)
1. `dufo`: Streaming DUFOMap dynamic-point cleaner with signed voxel-key coordinate math, 3x3x3 bitwise erosion, `std::thread::scope` parallel scan/mask execution, field-preserving ASCII/binary/LZF PCD I/O reusing `lingtu_map_io::pcd`, and transactional save/backup.
2. `stairs`: 3D stair flight tread/landing surface fitting & chain recognition, surface containment checks, stair annotation validation, JSON formatting, and POI TSV parsing.
3. `surface`: Multi-level 3D `SurfaceIndex` built from point clouds or voxel spans, 2D EDT bounded hole completion with known-free & headroom checks, height/occupancy/region queries, binary serialization, and JSON preview generation.
4. `under_floor`: Save-time removal of below-floor returns whose ray would pass through an observed floor slab (specular floor reflections, multipath). Runs inside `clean_static_map` after the DUFOMap mask; `prune --keep-under-floor` disables it. See [Under-floor cleanup](#under-floor-cleanup).

## Primary Rust Consumers

- `src/kernels/maps/maps_rt` (`mapd`, `lingtu-mapctl`)
- `src/kernels/slam/slam_rt` (`slamd`, `slamctl`)
- `src/kernels/nav/nav_rt` (`navd`)
- `src/kernels/nav/traversability_rt` (`lingtu_traversability_dds`)
- `src/kernels/maps/map_core/src/bin/prune.rs` (`prune`)

## Under-floor cleanup

`under_floor.rs` removes saved-map points below the local floor whose sensor-to-point ray contradicts an observed solid floor slab (e.g., specular floor reflections that DUFOMap's free-space test cannot reach), completes co-located strictly-below-floor mirror-ghost clusters across glossy no-return floor patches (local `0.30 m` 3D components with `>=5` and `>=50%` Pass-3-proven voxels), and removes lone deep isolated spikes (`>1.0 m` below local floor with zero neighboring kept `0.1 m` voxels within `0.35 m`). It reuses the scan slices verified during `clean_static_map` with deterministic `std::thread::scope` parallelism, checks area-dense 2D floor evidence plus immediate `3x3` center coverage above grazing rays, uses a `5x5` solid floor patch (with 4-cardinal surrounded holes in `7x7`, plus outer-ring forward-corridor allowance for `13..30 deg` moderate-steep specular rays), falls back to the local fitted floor plane on gentle (`<=3 deg`) slopes, and skips non-planar/stair keyframes. Removed points are written to `map.removed.pcd` alongside DUFOMap removals; pass `--keep-under-floor` to `prune` to disable it.

## Test & Benchmark

```bash
cargo test --manifest-path src/kernels/maps/map_core/Cargo.toml --release -- --nocapture
```
