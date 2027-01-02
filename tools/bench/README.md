# Offline benchmarks

Active offline benchmarks and ABI smoke scripts. Robot compound collision body
exporters live under [`tools/robot/`](../robot/export_navigation_bodies.py)
(`body_model.py`, `body_export.py`, `export_navigation_bodies.py`). See the
[architecture guide](../../docs/architecture.md) for ownership boundaries.

| Script | Purpose |
| --- | --- |
| [`official_global_planner.py`](official_global_planner.py) | Official point-cloud global planning regression pinned by [manifest](../../config/acceptance/official_global_planner.json) |
| [`toponav_regression.py`](toponav_regression.py) | Saved-map cases run through the headless planner and geometry verifier |
| [`follow_camera.py`](follow_camera.py) | Real-size synthetic RGB-D SHM → tracking → Follow load test with and without native encoding (Linux-only) |
| [`camera_lidar_optimizer_abi_smoke.py`](camera_lidar_optimizer_abi_smoke.py) | C ABI smoke check for the Rust camera-LiDAR optimizer |
| [`vision_geometry.py`](vision_geometry.py) | Timing comparison for frame geometry across Python and Rust `vision_core` bindings |

## Reproduce official global planner

```bash
cargo build --release -p lingtu_toponav --bins
python3 tools/bench/official_global_planner.py \
  --build-dir build/cargo-target/release \
  --output-dir build/official-global --download
```
