# `lingtu_slam_core` (`src/kernels/slam/lidar_frontend`)

Zero-dependency (`std`-only) Rust LiDAR SLAM front-end and ICP compute kernel for LingTu.

## Boundary Contract

- **Boundary**: `c_abi` (`include/lingtu_slam_core.h`), conforming to `src/kernels/CONTRACT.md`.
- **Crate types**: `staticlib`, `rlib` (`lto = "thin"`, `codegen-units = 1`).
- **Safety**: Every `extern "C"` entrypoint validates pointer/capacity arguments at entry and wraps execution in `std::panic::catch_unwind` so no Rust panic can unwind into C/C++.

## Modules

1. `deskew.rs`: Livox raw timed-point filtering (`lt_slam_select_timed_points`) and piecewise IMU motion undistortion into the scan-end frame (`lt_slam_undistort_scan_points`, `lt_slam_undistort_scan_strided`, `lt_slam_undistort_scan_raw`).
2. `voxelizer.rs`: Generation-stamped open-addressing spatial-hash `ScaleAwareVoxelizer` (`lt_slam_scale_voxelizer_*`, `lt_slam_scale_voxelize_*`), deterministic first-seen voxel centroid downsampling (`lt_slam_voxel_centroid_filter*`), and power-law `AdaptiveVoxelPController` (`lt_slam_adaptive_voxel_*`).
3. `icp_core.rs`: 5-point / N-point PCA plane fitting (`lt_slam_fit_plane_5pt`, `lt_slam_fit_plane_pca`), GenZ-LIO/LTLIO probabilistic plane fitting with rank-2 `6x6` normal-center covariance (`lt_slam_fit_probability_plane`), IESKF 6-DoF pose normal equations (`lt_slam_ieskf_pack_and_accumulate_pose6`), CSR 3D spatial-voxel NN/k-NN index (`lt_slam_voxel_index_*`), flat immutable 3D KD-tree (`lt_slam_kdtree_*`), SE(3) `6x6` normal-equation accumulation (`lt_slam_icp_accumulate_*`), and bounded 4-DoF planar Gauss-Newton ICP (`lt_slam_icp_evaluate_fixed`, `lt_slam_icp_align_planar`).
4. `ikd_tree.rs`: Safe arena-indexed dynamic 3D `ikd-Tree` with lock-free concurrent k-NN/box/radius queries (`lt_slam_ikdtree_*`).
5. `esekf.rs`: Deterministic 21-state transport-augmented Error-State EKF propagation, Pose6 Woodbury / Full21 IEKF updates, and Joseph-form EKF updates (`lt_slam_esekf_*`).
6. `ikd_map.rs` (ABI v3, `#![forbid(unsafe_code)]`): 3-level adaptive probability-plane octree map owning `IkdTree`, per-point covariances, KNN insertion filter, local-cube & point-budget pruning, lazy hybrid point buckets, and deterministic `std::thread::scope` parallel root plane refreshes (`lt_slam_ikdmap_*`, `lt_slam_plane_batch_*`).
7. `correspondence.rs` (ABI v3, `#![forbid(unsafe_code)]`): 6-DoF weighted information localizability eigensolver (`lt_slam_analyze_localizability`), GenZ-LIO hybrid point matching/linearization/gate (`lt_slam_hybrid_*`, `lt_slam_linearize_hybrid_point`, `lt_slam_find_hybrid_point_match`), and single-call batch scan-to-map correspondence + Pose6/Full21 IEKF accumulation (`lt_slam_ikdmap_evaluate_matches_and_accumulate_pose6`, `lt_slam_match_cache_*`).
8. `math.rs`: Pure-Rust fixed-dimension Rutishauser cyclic Jacobi symmetric eigensolver (`3x3`, `4x4`, `6x6`), `3x3` SPD `L D L^T` solver, and `SO(3)` / quaternion helpers.

## C++ Consumers

- `src/localization/ltlio/frontend.cpp` (`selectPoints`)
- `src/localization/ltlio/detail/LidarPipeline.cpp` (`undistortFrame`, `applyVoxelFilter`)
- `src/localization/ltlio/detail/ScaleAwareVoxelizer.hpp` (`ScaleAwareVoxelizer`)
- `src/localization/ltlio/detail/AdaptiveVoxelPController.hpp` (`AdaptiveVoxelPController`)
- `src/localization/ltlio/detail/ProbabilityPlane.hpp` (`fitProbabilityPlane`, `planeResidualVariance`, `scaledPlaneInformation`)
- `src/localization/ltlio/detail/ikd_Tree.cpp` (`KD_TREE`)
- `src/localization/ltlio/detail/IkdMap.hpp` (`IkdMap`)
- `src/localization/ltlio/detail/Localizability.hpp` (`analyzeLocalizability`)
- `src/localization/ltlio/detail/HybridCorrespondence.hpp` (`hybridPointGateSquared`, `hybridDiscretizationVariance`, `linearizeHybridPoint`, `findHybridPointMatch`)
- `src/localization/ltlio/detail/ESEKF.cpp` (`UpdateByLidarIESKF` batch scan-to-map correspondence, localizability, Pose6/Full21 IEKF, `mapPointCovariances`)
- `src/localization/relocalization/src/localizers/icp_localizer.cpp` (`RefineKdTree`, `evaluate`, `align`, `alignPlanarConst`)
