# `lingtu_slam_core` (`src/kernels/slam/lidar_frontend`)

Zero-dependency (`std`-only) Rust LiDAR SLAM front-end and ICP compute kernel for LingTu.

## Boundary Contract

- **Crate type**: `rlib` (pure Rust, zero external crates).

## Modules

1. `deskew.rs`: Livox raw timed-point filtering and piecewise IMU motion undistortion into the scan-end frame.
2. `voxelizer.rs`: Generation-stamped open-addressing spatial-hash `ScaleAwareVoxelizer`, deterministic first-seen voxel centroid downsampling, and power-law `AdaptiveVoxelPController`.
3. `icp_core.rs`: 5-point / N-point PCA plane fitting, GenZ-LIO/LTLIO probabilistic plane fitting with rank-2 `6x6` normal-center covariance, IESKF 6-DoF pose normal equations, CSR 3D spatial-voxel NN/k-NN index, flat immutable 3D KD-tree, SE(3) `6x6` normal-equation accumulation, and bounded 4-DoF planar Gauss-Newton ICP.
4. `spatial_point_grid.rs` (`#![forbid(unsafe_code)]`): Clean-room uniform `1.0 m` 3D spatial hash point container with voxel-center downsampling, O(1) root-cube lookup, box deletion, and expanding-shell exact k-NN (replaces the retired GPL `ikd_tree.rs`).
5. `voxel_map.rs` (`#![forbid(unsafe_code)]`): Production default GenZ-style adaptive probabilistic voxel map (`voxel_map_enabled: true`).
6. `esekf.rs`: Deterministic 21-state transport-augmented Error-State EKF propagation, Pose6 Woodbury / Full21 IEKF updates, and Joseph-form EKF updates.
7. `ikd_map.rs` (`#![forbid(unsafe_code)]`): Adaptive probability-plane map backed by `VoxelMap` (default) or `SpatialPointGrid`, per-point covariances, local-cube & point-budget pruning, lazy hybrid point buckets, and deterministic `std::thread::scope` parallel root plane refreshes.
8. `correspondence.rs` (`#![forbid(unsafe_code)]`): 6-DoF weighted information localizability eigensolver, GenZ-LIO hybrid point matching/linearization/gate, and single-call batch scan-to-map correspondence + Pose6/Full21 IEKF accumulation.
9. `bbs3d.rs` (`#![forbid(unsafe_code)]`): Pure-Rust 3D-BBS global localizer with 64-bit dense bit-grid pyramid and immediate-leaf BnB pruning.
10. `math.rs`: Pure-Rust fixed-dimension Rutishauser cyclic Jacobi symmetric eigensolver (`3x3`, `4x4`, `6x6`), `3x3` SPD `L D L^T` solver, and `SO(3)` / quaternion helpers.

## Primary Rust Consumers

- `src/kernels/slam/slam_rt` (`ltlio_frontend.rs`, `ltlio_backend.rs`, `slamd_runtime.rs`)
