# OctoPlanner3D Backend

This directory is the complete product-owned integration boundary for the
default 3D global planner.

```text
navd
  -> GlobalPlanRequest / GlobalPlanResult
  -> octoplanner3d_runtime
  -> vendor/planner
  -> system liboctomap
```

`vendor/` contains only the four OctoPlanner3D files used by the product:
the constrained planner header/source and the optional offline PCD converter
header/source. The ROS2/RViz wrapper, duplicate runtime, sample assets, build
directories, and precompiled libraries are not product inputs.

The online `navd` path reads an immutable, Maps-validated `octomap.ot` snapshot
and does not link PCL. PCL is limited to the standalone offline
`octoplanner3d_pcd_to_octomap` tool. OctoMap must come from the target system
(`liboctomap-dev`); checked-in `.so` files are intentionally rejected so an
x86_64 binary cannot leak into an aarch64 release.

The vendored code derives from
[JackJu-HIT/OctoPlanner3D](https://github.com/JackJu-HIT/OctoPlanner3D), commit
`9a9cc431ea905a5878975cc6fbbce6c9618b31a4`, under the MIT license. LingTu's
copy includes robot-envelope, ground-support, floor-continuity, step/slope,
terminal-tolerance, and cancellation changes. See `LICENSE`.

FAR is a separate optional 2D global planner under `../far`; it is not part of
this vendor tree and does not replace OctoPlanner3D as the product default.

## Runtime ownership

OctoPlanner3D consumes the static, activated OctoMap and returns one global
route. SCAN owns live LiDAR collision checks, local obstacle avoidance and
recovery while that route is being executed. The production `navd` runtime no
longer converts SCAN/local-collision observations into a temporary global
preblocked overlay or asks OctoPlanner3D to reinterpret the same live
obstacle. A local recovery failure is reported to the goal runtime as a local
recovery replan; the global planner is called again only through that explicit
goal-level replan path. The temporary-overlay request remains available for
offline planner tests and explicit callers, but it is not produced by the
field local-obstacle loop.

## Saved point-cloud conversion

`octoplanner3d_pcd_to_octomap` consumes saved, voxel-sampled point clouds.
Save-time pruning owns persistent-map cleanup. The converter preserves each
finite, in-bounds occupied voxel; point multiplicity after voxel sampling is
not an observation count. Requiring several points per voxel or applying a
second small-cluster filter can erase both ground and thin obstacles.

PCL supplies the ASCII/binary reader when available; the no-PCL ASCII reader
feeds the same occupancy, support dilation, and free-envelope builder. Free
envelopes are generated only above detected support surfaces. A cloud with no
usable occupied voxels fails without writing an empty OctoMap. The optional
direct-PCD backend preserves one occupied voxel per sampled point location,
without a second point-count/cluster filter or invented support/free padding.
Like the PCD import in
[jie_3d_nav](https://github.com/6-robot/jie_3d_nav/blob/995a3a544ce6e7bec6f205569339d5125843d727/jie_octomap/src/pcd_to_octomap_node.cpp),
this is geometry conversion, not ray evidence. It cannot itself establish
navigation readiness; normal Product navigation consumes the saved OctoMap.
The PCL-enabled sampled-PCD regression covers both converter entry points.

Support seeds must be exposed (no occupied voxel immediately above) and have
exposed neighbors in at least three of the four directly adjacent XY cells,
allowing one voxel of height difference for treads. Do not probe across several
empty cells: nearby parallel walls can otherwise satisfy the horizontal-support
test together and acquire incorrect padding and free envelopes. Sparse points
that fail this support test remain occupied; they are not deleted. The generated
free envelope is a configured surface-based inference, not measured ray clearing.
Support padding also checks the original target column: if an occupied surface
already exists more than one voxel below, it does not invent an upper surface
there. This prevents raised object tops from growing into aisles above observed
floor. Existing upper-floor and obstacle points remain occupied.

`octoplanner3d_sampled_pcd_smoke` checks one-point-per-voxel ground, an isolated
thin obstacle, support-only free space, and empty-result rejection. It exercises
support/free dilation of both zero and one cell, preserves obstacles inside the
free envelope, rejects isolated/parallel vertical walls as support, and retains
one-voxel stair transitions. When PCL
is available it checks both ASCII and binary PCD, while
`octoplanner3d_sampled_ascii_pcd_smoke` checks the no-PCL reader as well.

Footprint support samples use the cells containing the physical radius edges.
For a 0.43 m radius at 0.2 m resolution, the offset is two cells (0.4 m);
rounding up to three queried a cell entirely outside the footprint. The grid
query regression checks both a supported narrow floor and a genuinely missing
edge support. Collision-envelope sampling is unchanged.

## Search neighborhoods

Search follows upstream commit `9a9cc431ea905a5878975cc6fbbce6c9618b31a4`:
one A* frontier with the fixed 26 adjacent offsets. Candidate vertices use the
existing 3D occupancy and ground-support predicate. There is no large stair
neighborhood, separate stage budget, or slope filtering of adjacent offsets.
A voxel-centre height jump is not a measured terrain slope. A disconnected
riser stays disconnected; search does not invent a long step across it.
In particular, the former 20 cm vertical-riser fixture at Go2 body height
requires a long edge and is no longer a positive search case. Its metric
motion-query checks remain covered separately. This change is not a claim of
upstream-equivalent robot stair-climbing capability.

LingTu retains map/query caches, cancellation, endpoint tolerances, route costs
and raw adjacent-voxel path output. `searchInfo().iterations` counts the
single search; budget exhaustion returns `search_iteration_limit`. Metric
motion queries remain available as separate offline diagnostics.
A returned global route is guidance for SCAN, not proof of executable motion.

## Support surfaces and collision envelopes

Endpoint resolution searches from the nearest traversable start and toward the
nearest traversable goal. The raw-to-snapped start segment is outside the global
route and is not verified by OctoPlanner3D. Global vertices check a 3D route
cylinder. Returned points are the adjacent A* cells, as upstream emits them;
no long shortcuts are introduced. The cylinder radius is half the configured
vehicle width (Go2: 0.155 m), independently configurable through
`octoplanner3d_robot_radius`. SCAN's double-cylinder radius and longitudinal
offset are not global-planner inputs. Ground support, unknown-space evidence,
and vertical clearance remain part of the vertex query. Grid-edge angles do
not impose an additional slope gate on the upstream search.
SCAN owns the full heading-dependent body envelope, local obstacle avoidance
and executable trajectory from the current pose. Its local collision check does
not guarantee support or drop-off safety on the raw-to-snapped segment. A global
preview is a route proposal; it does not authorize an infeasible turn or
override SCAN's stop.

The production route uses OctoPlanner3D's neighbouring occupied-support query
so a single missing floor voxel in a saved scan does not block an otherwise
supported stance. Strict direct support and the optional four-footprint
diagnostic remain available for map-quality tests. The fixed adjacent graph
does not use the metric motion predicate to filter its offsets.

Therefore a headless result with `reached_goal=true` is a discrete graph
result until the continuous verifier also passes. Semantic navigation keeps
that result read-only otherwise. `octoplanner3d_verify_path` accepts
`--planning-anchor x y z` so a snapped first waypoint does not change the
planning lattice used for support queries; the official benchmark passes the
original request start as this anchor.

For an uneven supported stance, the surface-rooted envelope distinguishes a
nearby tread from a taller obstacle. It never ignores occupancy in the route
node's own XY column. Flat-ground clearance and explicit body-centre cylinder
clearance retain their occupied-volume checks. These tests establish geometric
route feasibility, not a foothold sequence or the locomotion policy's ability
to climb the resulting staircase.

## Files

The [official PCD regression](../../../../../../tools/bench/README.md) retains
pinned upstream clouds, fixed routes and negative cases. It runs this runtime
and rechecks the returned graph route through `octoplanner3d_verify_path`.
The tool reports `route_valid` for vertex validity and 26-neighbor connectivity.
Its existing `valid`/`reason` fields separately report continuous sweep and
metric motion diagnostics, which do not run SCAN or certify robot execution.

| File | Responsibility |
| --- | --- |
| `octoplanner3d_core.hpp/.cpp` | Adapts `GlobalPlanRequest/Result` to OctoPlanner3D, loads immutable OctoMaps, caches a map-bound `PlannerSession`, and applies terminal constraints. Explicit temporary overlays remain an offline/request-level capability; the field local-obstacle loop does not provide them. |
| `octoplanner3d_headless.cpp` | Standalone JSON stdin/stdout frontend used by diagnostics and compatibility tooling. |
| `verify_path.cpp` | Offline graph-route check plus separate continuous sweep/motion diagnostics; includes a CTest self-test. |
| `pcd_to_octomap.cpp` | Offline PCD-to-`.ot`/`.bt` conversion CLI with support/free-envelope options; not part of online `navd`. |
| `edit_octomap.cpp` | Offline editor for occupied, free, preblocked, traversable, and cleared regions. |
| `dump_octomap.cpp` | Exports bounded occupied voxel centers for inspection and debugging. |
| `make_test_octomap.cpp` | Generates deterministic two-floor and spiral-stair OctoMaps for tests. |
| `no_air_climb_smoke.cpp` | Checks ground support, body clearance, floor continuity, overlays, and no-air-climb behavior. |
| `neighborhood_smoke.cpp` | Checks 26-neighbor routing, quantized floor changes, stairs, disconnected risers, walls, budgets, cancellation, and runtime failure reasons. |
| `grid_smoke.cpp` | Compares cached grid occupancy and leaf-center queries with OctoMap, including map and overlay invalidation. |
| `queue_node_compare_smoke.cpp` | Checks the vendored planner priority-queue ordering. |
| `edit_octomap_smoke.cmake` | Drives the binary OctoMap edit/read/write smoke test. |
| `vendor/planner/include/global_planner.h` | Vendored constrained search types and `OctoPlanner3D` interface. |
| `vendor/planner/src/global_planner.cpp` | Vendored 3D grid/A* search implementation with LingTu constraints. |
| `vendor/octomap/include/pcd2octomap_converter.h` | Optional vendored PCD converter interface. |
| `vendor/octomap/src/pcd2octomap_converter.cpp` | Optional vendored PCD converter implementation. |
| `CMakeLists.txt` | Wires system OctoMap, optional PCL, runtime library, CLIs, and smoke tests. |
| `LICENSE` | MIT license and provenance for the vendored subset. |
