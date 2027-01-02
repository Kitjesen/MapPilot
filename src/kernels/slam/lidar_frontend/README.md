# `lingtu_slam_core` (`src/kernels/slam/lidar_frontend`)

Zero-dependency (`std`-only) Rust LiDAR SLAM front-end and ICP compute kernel for LingTu.

## Boundary Contract

- **Crate type**: `rlib` (pure Rust, zero external crates).

## Modules

1. `deskew.rs`: Livox raw timed-point filtering and piecewise IMU motion undistortion into the scan-end frame.
2. `voxelizer.rs`: Generation-stamped open-addressing spatial-hash `ScaleAwareVoxelizer`, deterministic first-seen voxel centroid downsampling, and power-law `AdaptiveVoxelPController`.
3. `icp_core.rs`: 5-point / N-point PCA plane fitting, GenZ-LIO/LTLIO probabilistic plane fitting with rank-2 `6x6` normal-center covariance, IESKF 6-DoF pose normal equations, CSR 3D spatial-voxel NN/k-NN index, flat immutable 3D KD-tree, SE(3) `6x6` normal-equation accumulation, and bounded 4-DoF planar Gauss-Newton ICP.
4. `voxel_map.rs` (`#![forbid(unsafe_code)]`): Production GenZ-style adaptive probabilistic voxel map.
5. `esekf.rs`: Deterministic 21-state transport-augmented Error-State EKF propagation, Pose6 Woodbury / Full21 IEKF updates, and Joseph-form EKF updates.
6. `ikd_map.rs` (`#![forbid(unsafe_code)]`): Adaptive probability-plane map facade delegating exclusively to `VoxelMap` (retired `ikd_tree` / `spatial_point_grid`), with per-point covariances, local-cube & point-budget pruning, and deterministic `std::thread::scope` parallel plane refreshes.
7. `correspondence.rs` (`#![forbid(unsafe_code)]`): 6-DoF weighted information localizability eigensolver, GenZ-LIO hybrid point matching/linearization/gate, and single-call batch scan-to-map correspondence + Pose6/Full21 IEKF accumulation.
8. `bbs3d.rs` (`#![forbid(unsafe_code)]`): Pure-Rust 3D-BBS global localizer with 64-bit dense bit-grid pyramid and immediate-leaf BnB pruning.
9. `chunk_store.rs`, `dynamic_filter.rs`, `elevator.rs`, `reloc_core.rs`: Spatial chunk storage, 1° spherical M-detector dynamic point filtering, elevator-motion detection, and global relocalization core.
10. `math.rs`: Pure-Rust fixed-dimension Rutishauser cyclic Jacobi symmetric eigensolver (`3x3`, `4x4`, `6x6`), `3x3` SPD `L D L^T` solver, and `SO(3)` / quaternion helpers.

## Primary Rust Consumers

- `src/kernels/slam/slam_rt` (`ltlio_frontend.rs`, `ltlio_backend.rs`, `slamd_runtime.rs`)
