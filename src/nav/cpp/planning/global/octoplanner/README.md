# OctoPlanner3D Global Planner Backend

Product-owned 3D global planner integration boundary behind `lingtu::nav::plan::GlobalPlanRequest` / `GlobalPlanResult`.

```text
navd
  -> GlobalPlanRequest / GlobalPlanResult
  -> octoplanner3d_runtime (PlannerSession, disk cache .nav/profile-N.bin)
  -> octoplanner3d_global_planner (OctoPlanner3D + Rust lingtu_mls_core)
  -> system liboctomap
```

## Architecture & Runtime Ownership

- **Graph-only route query (DimOS `mls_planner` shape)**: `lingtu_mls_core` (Rust) extracts multi-level surfaces (observed + per-height L1 closing) and builds a sparse Voronoi corridor graph once per prepared map. Support, step height, and slope rules are encoded at preparation time; per-query routing searches the graph while applying only map bounds, `no_go.json` regions, and request-scoped temporary preblocked cells.
- **Collision ownership**: Global routes provide static-map 3D guidance (support, step, slope, no-go). Exact compound body-to-voxel collision against live observations belongs to SCAN and final control (`body_collision` defaults to `false`).
- **Persistent preparation**: `PlannerSession` caches the prepared Rust MLS artifact under `<map-dir>/.nav/profile-N.bin` keyed by map identity, source file size/mtime, preparation parameters (`PlannerConfig::preparation()`), and Rust ABI version. Query-only changes (`max_iterations`, snap radius, goal tolerances, same-floor preference) update the live query without rebuilding.
- **No PCL in online runtime**: Online `navd` consumes immutable `octomap.ot`/`.bt` snapshots and links only system `liboctomap-dev`. Optional PCL support is isolated to the standalone offline `octoplanner3d_pcd_to_octomap` tool.

## Directory Layout

| Path | Responsibility |
| --- | --- |
| `octoplanner3d_core.hpp/.cpp` | Public runtime contract (`PlannerSession`, `runPlan`, `PlanningMapProjection`), OctoMap loading, and temporary-overlay validation. |
| `prepared_cache.hpp/.cpp` | Versioned binary persistence of prepared Rust MLS artifacts in `.nav/profile-N.bin`. |
| `mls_backend.hpp/.cpp` | Rust `lingtu_mls_core` C ABI ownership, query marshalling, and artifact serialization. |
| `planner.hpp` / `planner.cpp` | `OctoPlanner3D` lifecycle, Rust MLS query orchestration, and incremental region updates. |
| `planner_geometry.cpp` | Surface support, metric limit checks, no-go / preblocked policy checks, clearance costs, and 2D planning-slice projection. |
| `route_smoothing.hpp/.cpp` | Surface-constrained route shortcutting and elastic relaxation. |
| `tools/` | Standalone offline CLIs: `pcd_to_octomap` (installed), `headless`, `verify_path`, `edit_octomap`, `dump_octomap`, `make_test_octomap`. |
| `tests/` | Unit/integration test suites (`test_mls_backend`, `test_prepared_surface`, `test_grid_and_geometry`, `test_runtime_constraints`, `test_route_smoothing`, `test_pcd_tools`) and `testdata/`. |
| `LICENSE`, `LICENSE-Apache-2.0`, `SURFACE_NOTICE` | Provenance and licenses for OctoPlanner3D (`9a9cc431`) and DimOS (`26144f7f`) adaptations. |

## Build & Test

```bash
cmake -S src/nav/cpp/planning/global/octoplanner -B build/global \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/global --parallel 4
ctest --test-dir build/global --output-on-failure
```

Offline acceptance against pinned public clouds is driven by `tools/bench/official_global_planner.py`.
