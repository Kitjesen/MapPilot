# OctoPlanner3D Simulation Fixtures

These PCD files are simulation and offline conversion fixtures. They are not
runtime planner assets and are excluded from field releases and Git tracking.

The fixtures originated with the MIT-licensed OctoPlanner3D project
(`octomap/pcd_files/building2_9.pcd` and `octomap/pcd_files/plaza3_10.pcd`).
To run offline benchmarks (`mls_core` `bench_pcd`) or route visualizations
(`sim/tools/planning/octoplanner3d_route_viz.py`), place the upstream PCD files
in this directory locally:

- `sim/evaluation/data/octoplanner3d/building2_9.pcd`
- `sim/evaluation/data/octoplanner3d/plaza3_10.pcd`

Local `*.pcd` files in this directory are ignored by Git.

Product navigation consumes validated Maps artifacts (`octomap.ot` or, for the
optional FAR backend, `occupancy.npz`). It never resolves these fixture paths.
