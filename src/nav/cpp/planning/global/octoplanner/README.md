# OctoPlanner3D Global Planner Backend

Thin C++ integration boundary behind `lingtu::nav::plan::GlobalPlanRequest` / `GlobalPlanResult` over the zero-dependency Rust `lingtu_mls_core` crate (`src/kernels/nav/mls_core/`).

```text
navd
  -> GlobalPlanRequest / GlobalPlanResult
  -> octoplanner3d_runtime (thin C++ shim over LtMlsSession*)
  -> Rust lingtu_mls_core (direct .pcd load, MLS surfaces, sparse graph, .nav/ cache)
```

## Architecture & Runtime Ownership

- **Pure-PCD Rust core**: `lingtu_mls_core` loads `.pcd`/`.PCD` maps directly, extracts multi-level surfaces (observed + per-height morphological closing), and builds a sparse Voronoi corridor graph once per prepared map. Per-query routing searches the graph while applying map bounds, `no_go.json` regions, and request-scoped temporary blockages.
- **Collision ownership**: Global routes own static-map 3D support, step, slope, and no-go constraints. Exact body-to-voxel collision against live observations belongs to SCAN and final control.
- **Persistent preparation & live clearing**: `PlannerSession` caches prepared artifacts under `<map-dir>/.nav/profile-<hash>.bin` keyed by map identity, source file size/mtime, effective preparation parameters, and ABI version. Query-only and inert options do not rebuild. `clearObservedObstacles` updates live cleared columns in memory without touching `map.pcd` or `.nav/`.

## Layout

| Path | Responsibility |
| --- | --- |
| `octoplanner3d_core.hpp/.cpp` | Public C++ runtime contract (`PlannerSession`, `runPlan`, `PlanningMapProjection`, `LiveClearResult`) wrapping Rust `LtMlsSession*`. |
| `CMakeLists.txt` | Builds Rust `lingtu_mls_core`, C++ `octoplanner3d_runtime`, and Rust CLI binaries (`octoplanner3d_headless`, `octoplanner3d_verify_path`). |
| `tests/` | C++ runtime boundary tests (`test_runtime_constraints`, `test_prepared_surface`) and Rust `octoplanner3d_verify_path --self-test`. |
| `LICENSE`, `LICENSE-Apache-2.0`, `SURFACE_NOTICE` | Provenance and licenses for OctoPlanner3D (`9a9cc431`) and DimOS (`26144f7f`) adaptations. |

## Build & Test

```bash
cmake -S src/nav/cpp/planning/global/octoplanner -B build/global \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/global --parallel 4
ctest --test-dir build/global --output-on-failure
```

Offline acceptance against pinned public clouds is driven by `tools/bench/official_global_planner.py`.
