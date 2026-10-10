# Offline benchmarks

## Official point-cloud global planning

`official_global_planner.py` runs LingTu's native global planner on the upstream
[OctoPlanner3D sample clouds](https://github.com/JackJu-HIT/OctoPlanner3D/tree/9a9cc431ea905a5878975cc6fbbce6c9618b31a4/octomap/pcd_files).
The [manifest](../../config/acceptance/official_global_planner.json) fixes the
upstream commit, conversion parameters, robot geometry, endpoints and expected
outcomes. The two building routes use the author's `main.cpp` endpoints;
the plaza route is a LingTu regression scenario on the author's map.

Run on Linux/WSL with the existing C++ compiler, CMake, OctoMap, PCL and Python 3:

```bash
# From the repository root. A Linux-only PATH avoids WSL searching Windows SDKs.
export PATH=/usr/local/bin:/usr/bin:/bin
export LINGTU_OCTOPLANNER3D_BUILD_DIR=build/official-global-planner
export LINGTU_BUILD_JOBS=4
bash scripts/build/build_octoplanner3d.sh --require-pcl
cmake --build "$LINGTU_OCTOPLANNER3D_BUILD_DIR" --target \
  octoplanner3d_verify_path octoplanner3d_neighborhood_smoke \
  octoplanner3d_no_air_climb_smoke octoplanner3d_make_test_octomap -j4
ctest --test-dir "$LINGTU_OCTOPLANNER3D_BUILD_DIR" \
  -R 'octoplanner3d_(verify_path_self_test|neighborhood_smoke|no_air_climb_smoke|edit_octomap_binary_ot_smoke)' \
  --output-on-failure

python3 tools/bench/official_global_planner.py \
  --build-dir "$LINGTU_OCTOPLANNER3D_BUILD_DIR" \
  --upstream-dir third_party/OctoPlanner3D \
  --output-dir artifacts/official-global-planner-local
```

If the upstream checkout is absent, replace `--upstream-dir ...` with
`--download`. Both methods retrieve files at the pinned commit, including the
MIT license (copyright 2026 Chunyu Ju), into
`build/official-global-planner-data/`. Subsequent runs can use that cache without
either option. The runner uses Python's standard library; it does not install
packages or access a robot.

### What the cases establish

| Case | Required behavior |
| --- | --- |
| Building cross-building route | Reach the other building; equal endpoint heights do not imply a level route. |
| Building stairs | Reach the upper floor through supported, collision-free 26-neighbor vertices. |
| Plaza route | Reach the target across the central plaza. |
| Building geometry only | Reject the start when the PCD supplies no known-free body cells. |
| Plaza occupied goal | Reject a goal enclosed by an injected occupied box. |
| Plaza missing support | Reject a goal whose surrounding floor has been replaced by explicit free space. |

The source clouds have 853,227 and 1,675,994 points. They contain sampled
surfaces, not a time series of laser rays and sensor origins. Conversion uses
0.2 m voxels and **no support dilation**. Positive cases explicitly model five
free layers above exposed, locally connected surface cells using the existing
offline converter; original occupied cells are retained. This inferred free
space is a benchmark assumption, not measured free-space evidence. The
geometry-only negative case disables it. Field saved-scan ray replay remains
the source of real navigation maps.

The fixed profile uses a 0.155 m route radius, body clearance of 0.10 m above
and below its center, support height 0.35 +/- 0.05 m, neighboring support radius
one cell, maximum step 0.45 m and maximum slope 0.57735. Terminal 3D/XY/Z error
is limited to 0.20 m, and the test independently limits start snapping to
0.45 m. Endpoints describe the body center, not floor contact points.

Success requires a normal process exit, `ok`, `reached_goal`, a nonempty finite
path, recomputed endpoint errors, and a separate path-verifier invocation.
The verifier checks the returned vertices with the planner's 3D map predicate
and verifies 26-neighbor connectivity. It shares the planner predicate and is
not an independent proof of its implementation. Its synthetic tests also
check that continuous-motion diagnostics remain separate: a quantized rising
route can be graph-valid and fail the diagnostic slope check. Deliberately
colliding vertices and non-adjacent shortcuts are rejected as routes.

Negative cases require the exact rejection reason and no returned route.
A crash, timeout or malformed JSON is a test failure. The command exits
nonzero for any mismatch. Each run retains requests, results, native logs,
converted maps, path XYZ files and `summary.json` under the output directory.
Use a fresh output directory when retaining evidence from different revisions.

This is offline algorithm evidence. It does not validate SLAM scan coverage,
saved-map ray construction, localization, SCAN trajectory execution or robot
locomotion. The raw-to-snapped start connection is outside the returned global
path and is only distance-bounded here. No physical motion is authorized by
these tests.

## Camera-LiDAR optimizer

`camera_lidar_optimizer_abi_smoke.py` checks the optional Rust optimizer C ABI.
It is separate from the navigation benchmark.

## Geometry-semantic PCD view

Build a reproducible geometry-semantic scene from a binary PCD. The command
detects dominant horizontal surface levels and writes a compact scene graph;
it does not infer object names without RGB/RGB-D evidence:

```powershell
.venv/Scripts/python.exe tools/bench/semantic_pcd_scene.py `
  sim/evaluation/data/octoplanner3d/building2_9.pcd `
  --output-dir build/semantic-building2-9
```

The output is an inspection and planning-support layer. Native occupancy,
collision geometry, saved-map activation, and motion remain owned by the
native map/navigation contracts.

Global route validation follows the current fixed 26-neighbor search: each
vertex must pass the planner query and each edge must connect adjacent cells.
`route_valid` is the benchmark verdict. The verifier also retains continuous
sweep and metric motion checks in `valid`/`reason`; these results remain in
`verifier.stdout.json` and must not be reported as SCAN or field acceptance.
A planner that snaps its start must pass the original request pose to
`octoplanner3d_verify_path --planning-anchor x y z`; deriving the lattice
offset from the first snapped waypoint can change a boundary voxel query.
A 30-degree diagnostic rejection of a quantized edge does not change the
upstream graph's connectivity. No unknown-space policy is changed by this
separation, and negative obstacle/support cases remain required.

## Text query slice: “帮我找一瓶水”

`water_bottle_slice.py` is the first paper-aligned vertical slice for an
open-vocabulary object request. It follows the OVI-MAP ownership boundary:
the text becomes a canonical label, the label must match a persisted semantic
instance, that instance must have map-frame geometry, and only then are
standoff poses sent to the native planner in read-only preview mode.

```powershell
$env:PYTHONPATH = "src"
python tools/bench/water_bottle_slice.py `
  build/datasets/replicacad/lingtu_replicacad.json `
  --output build/datasets/replicacad/water_bottle_slice.json
```

The current official ReplicaCAD `apt_0` graph contains `cup`, `box`, `table`
and other labels, but no `water_bottle`, `water bottle`, `bottle of water`, or
`水` instance. The command therefore returns `target_unavailable` and emits
no approach pose. This is a data result, not a planner failure. A small
contract fixture with explicit `semantic_evidence=["water bottle"]` produces
eight geometry-backed standoff hypotheses; when those hypotheses are passed
through the current floor-sampled map, the native planner admits one discrete
route but the independent swept-route gate returns `verifier_blocked`. The
retained fixture is labelled synthetic and is not evidence that a physical
water bottle was seen.

Render the visual trace, including the map, target instance, candidate poses,
planner preview cursor and the final verifier gate:

```powershell
python tools/bench/render_water_bottle_video.py `
  --map-image build/datasets/replicacad/lingtu_replicacad_topdown.png `
  --slice-report build/datasets/replicacad/water_bottle_contract_slice_start.json `
  --output artifacts/water-bottle-search-demo-20261005/water_bottle_search_diagnostic.mp4 `
  --report artifacts/water-bottle-search-demo-20261005/report.json `
  --cover artifacts/water-bottle-search-demo-20261005/cover.png
```

This is a diagnostic simulation visualization. The dashed route is the native
planner's returned preview; it is not an executed robot trajectory. The video
report records `robot_motion_executed=false` and `motion_authorization=false`.
