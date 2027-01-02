# Native SLAM & Pose-Graph Optimization (`src/kernels/slam/`)

Pure-Rust LiDAR-inertial SLAM frontend, pose-graph optimization, and field daemon (`slamd`).

## Crates

| Crate | Path | Binaries / Artifacts | Owns |
| --- | --- | --- | --- |
| `lingtu_slam_core` | [`lidar_frontend/`](lidar_frontend/Cargo.toml) | `rlib` | Zero-dep LTLIO ESKF, deskew, `VoxelMap` (`IkdMap` facade), 1° M-detector dynamic filter, localizability, 3D-BBS, planar ICP |
| `lingtu_map_opt_core` | [`map_opt_core/`](map_opt_core/Cargo.toml) | `rlib` | Zero-dep keyframe pose-graph optimization, loop-closure ICP verification, map-bundle optimization & PCD/pose I/O |
| `lingtu_slam_rt` | [`slam_rt/`](slam_rt/Cargo.toml) | `slamd`, `slamctl` | Resident Zenoh SLAM daemon (`slamd`) and control CLI (`slamctl`) |

See [`src/localization/README.md`](../../localization/README.md) for the Host adapter boundary.

## Build & Test

```bash
bash scripts/build/build_slam_core.sh
cargo test -p lingtu_slam_core -p lingtu_map_opt_core -p lingtu_slam_rt
```
