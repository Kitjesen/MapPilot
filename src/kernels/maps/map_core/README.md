# `lingtu_map_core_rs` (`src/kernels/maps/map_core`)

Zero-dependency (`std`-only) Rust spatial, voxel, occupancy, surface, DUFOMap dynamic-point cleaning, semantic occupancy, no-go, stair, PCD, and 2D grid artifact compute kernel for LingTu maps.

## Boundary Contract

- **Boundary**: `c_abi` (`include/lingtu_map_core.h`, plus modular headers `lingtu_map_core_{surface,dufo,semantic_occ}.h`), conforming to `src/kernels/CONTRACT.md`.
- **Crate types**: `staticlib`, `rlib` (`lto = "thin"`, `codegen-units = 1`).
- **Safety**: All pure algorithm modules carry `#![forbid(unsafe_code)]`. Every `extern "C"` entrypoint validates pointers/lengths/bounds at entry and wraps execution in `std::panic::catch_unwind` so no Rust panic can unwind across FFI.

## Modules

1. `no_go.rs`: AABB, segment, and swept-cylinder `NoGoRegion` intersection geometry (single and batch), region validation, and strict JSON parse/serialization.
2. `stairs.rs`: 3D stair flight tread/landing surface fitting & chain recognition (`RecognizeStairGeometry`), surface containment checks, stair annotation validation, JSON formatting, and POI TSV parsing.
3. `voxel.rs`: 3D spatial-hash voxel layer (`LtMapVoxelLayerHandle`) with range/Z/retention-window filtering, column carving, decay/pruning, nearest-K ROI & 2D window snapshots, and direct cross-handle observed-free clearing.
4. `block_grid.rs`: Sparse persistent 3D block grid (`LtMapBlockGridHandle`) with block-cached single/multi-origin 3D DDA ray integration, atomic capacity preflight, column/Z-band clearing, decay, deterministic ROI snapshots, and FNV-1a verified `LTBGRID\0` binary serialization.
5. `rolling_occupancy.rs`: Live 3D ring-buffer rolling occupancy grid (`LtMapRollingOccHandle`) with sliding-window roll, 3D raycast log-odds & unresolved-hit integration, hit-bounds tracking, incremental `u16`-refcounted inflation, TTL decay, volume observed-free queries, 2D Z-band projection, and packed bitset snapshots.
6. `pcd.rs`: Memory-safe PCD v0.7 reader/writer/validator/sampler/filter supporting `ascii`, `binary` (including PCL page padding), and `binary_compressed` (safe bounds-checked LZF decompression).
7. `grids.rs`: Slicing-by-8 IEEE 802.3 CRC32, stored-ZIP/NPZ & NPY v1/v2/v3 codecs, 1D/2D Felzenszwalb-Huttenlocher EDT + signed ESDF + finite-difference gradients, traversability cost fusion, and PGM P5 encoding.
8. `spatial_chunks.rs`: `LTCHNK01` spatial tile bucketing, AABB bounds computation, and deterministic sorted manifest/tile binary encoding.
9. `exploration_projection.rs`: Live 3D `RollingOccupancySnapshot` -> 2D `ExplorationGridSnapshot` column projection and conservative circular obstacle inflation (`lt_map_project_exploration_grid`).
10. `edit.rs`: Pure-Rust 3D KD-tree, voxel downsampling, statistical outlier removal (SOR), radius outlier filter, DBSCAN clustering, deterministic RANSAC multi-plane crop, AABB box crop, and synthetic plane generation (`lt_map_edit_*`).
11. `surface.rs`: Multi-level 3D `SurfaceIndex` (`LtMapSurfaceIndexHandle`) built from point clouds or voxel spans, 2D EDT bounded hole completion with known-free & headroom checks, height/occupancy/region queries, binary serialization, and JSON preview generation (`lt_map_surface_*`).
12. `dufo.rs`: Streaming DUFOMap dynamic-point cleaner (`LtMapDufoHandle`) with signed voxel-key coordinate math, 3x3x3 bitwise erosion, `std::thread::scope` parallel scan/mask execution, field-preserving ASCII/binary/LZF PCD I/O reusing `crate::pcd`, and transactional save/backup (`lt_map_dufo_*`).
13. `under_floor.rs`: Save-time removal of below-floor returns whose ray would pass through an observed floor slab (specular floor reflections, multipath). Runs inside `clean_static_map` after the DUFOMap mask; `prune --keep-under-floor` disables it. See [Under-floor cleanup](#under-floor-cleanup).
14. `semantic_occupancy.rs`: Thread-safe 3D semantic occupancy voxel fusion (`LtMapSemOccHandle`) with Welford mean/covariance, log-odds raycasting, multi-class label voting, generation-guarded updates/replacement, capacity eviction, radius queries, and chunked snapshots (`lt_map_sem_occ_*`).
15. `ffi/{mod,no_go,stairs,voxel,block_grid,rolling_occupancy,pcd,grids,spatial_chunks,exploration_edit,surface,dufo,semantic_occupancy}.rs`: Modular non-unwinding C ABI bindings (ABI v2).

## C++ Consumers (`lingtu_maps_artifacts`, `lingtu_maps_surface`, `lingtu_maps`, `prune`)

- `src/maps/include/lingtu/maps/no_go.hpp`, `src/maps/cpp/storage/no_go.cpp`
- `src/maps/cpp/storage/stairs.cpp`, `src/maps/cpp/semantic/stairs.cpp`
- `src/maps/cpp/layers/voxel.cpp`
- `src/maps/cpp/layers/block_grid.cpp`
- `src/maps/cpp/layers/rolling_occupancy.cpp`
- `src/maps/cpp/layers/exploration_projection.cpp`
- `src/maps/include/lingtu/maps/layers/surface.hpp`, `src/maps/cpp/layers/surface.cpp`
- `src/maps/include/lingtu/maps/semantic/occupancy.hpp`, `src/maps/cpp/semantic/occupancy.cpp`
- `src/maps/cpp/io/pcd.cpp`
- `src/maps/cpp/build/grids.cpp`
- `src/maps/cpp/build/spatial_chunks.cpp`
- `src/maps/cpp/edit.cpp`
- `src/maps/prune/cpp/{cleaner,core/dufo,core/io,core/save}.cpp` (standalone `prune`, zero external `liblzf`/`liblz4`/`UFOMap`/`OpenMP` dependencies)

## Under-floor cleanup

`under_floor.rs` removes saved-map points below the local floor whose sensor-to-point ray contradicts an observed solid floor slab (e.g., specular floor reflections that DUFOMap's free-space test cannot reach), completes co-located strictly-below-floor mirror-ghost clusters across glossy no-return floor patches (local `0.30 m` 3D components with `>=5` and `>=50%` Pass-3-proven voxels), and removes lone deep isolated spikes (`>1.0 m` below local floor with zero neighboring kept `0.1 m` voxels within `0.35 m`). It reuses the scan slices verified during `clean_static_map` with deterministic `std::thread::scope` parallelism, checks area-dense 2D floor evidence plus immediate `3x3` center coverage above grazing rays, uses a `5x5` solid floor patch (with 4-cardinal surrounded holes in `7x7`, plus outer-ring forward-corridor allowance for `13..30 deg` moderate-steep specular rays), falls back to the local fitted floor plane on gentle (`<=3 deg`) slopes, and skips non-planar/stair keyframes. Removed points are written to `map.removed.pcd` alongside DUFOMap removals; pass `--keep-under-floor` to `prune` to disable it.

## Test & Benchmark

```bash
cargo test --manifest-path src/kernels/maps/map_core/Cargo.toml --release -- --nocapture
```
