# LingTu Maps

Live mapping (`mapd`), saved-map activation (`lingtu-mapctl`), saved-map
storage/RPC services, and DUFOMap cleanup (`prune`) are pure Rust crates under
`src/kernels/maps/`:

- `src/kernels/maps/maps_rt/`: `mapd` daemon, `lingtu-mapctl` CLI, live 3D
  occupancy/collision engine, Zenoh `rt/maps/query` service, `MapStore`,
  `ActivationCoordinator`, and `SaveCoordinator`.
- `src/kernels/maps/map_core/`: zero-dependency compute kernels (`dufo`,
  `no_go`, `stairs`, `pcd`, `grids`, `surface`, `voxel`, `rolling_occupancy`,
  `semantic_occupancy`, `spatial_chunks`, `edit`) and standalone `prune` CLI.

Build and test the maps runtime with:

```bash
bash scripts/build/build_mapd.sh
cargo test --release -p lingtu_maps_rt -p lingtu_map_core_rs
```

See [prune/README.md](prune/README.md) for DUFOMap cleanup details and
[SURFACE_NOTICE](SURFACE_NOTICE) / [LICENSE-Apache-2.0](LICENSE-Apache-2.0) for
surface-index attribution.

## Retained C++ Compile Seams

Only two minimal C++ compile seams remain in `src/maps/` for external native
C++ consumers:

1. **No-go policy seam (`lingtu_maps_artifacts`)** — consumed by portable
   `octoplanner3d_runtime` (`src/nav/cpp/planning/global/octoplanner/`) and
   local planner headers (`src/nav/cpp/planning/local/planner.hpp`):
   - `CMakeLists.txt` (`lingtu_maps_contract`, `lingtu_map_core_rs`,
     `lingtu_maps_artifacts`)
   - `include/lingtu/maps/no_go.hpp`
   - `include/lingtu/maps/cloud.hpp`
   - `cpp/storage/no_go.cpp`
   - `cpp/internal/map_core_ffi.hpp`
2. **Semantic map binary seam** — compiled directly by `slamd`
   (`src/localization/slam/cpp/CMakeLists.txt`):
   - `include/lingtu/maps/semantic/store.hpp`
   - `include/lingtu/maps/semantic/occupancy.hpp`
   - `include/lingtu/maps/cloud.hpp`
   - `cpp/semantic/store.cpp`
