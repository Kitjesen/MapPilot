# `lingtu_map_opt_core`

Zero-dependency (`std`-only) Rust compute kernel (`staticlib` + `rlib`) for LingTu's SLAM backend pose-graph optimization, loop-closure registration/verification, online LIO-SAM incremental loop-closure backend, and map assembly.

## Submodules (`#[forbid(unsafe_code)]`)

| Module | Responsibilities |
| --- | --- |
| `src/se3.rs` | SE(3) / SO(3) Lie algebra (`exp`, `log`, `Ad`, `Jr_inv`), pose composition/RPY/gravity helpers, cyclic Jacobi eigensolver, SE(3) relative pose & fixed-gravity analytic Jacobians. |
| `src/pgo.rs` | Pivoted Schur-complement upper-21 PSD validation, BFS reachability, block-sparse Cholesky (`L L^T` with Minimum-Degree ordering), Block-Jacobi PCG, L2/Huber/Cauchy robust kernels, 4-DoF fixed-gravity LM solver, and full 6-DoF SE(3) LM solver with gravity priors. |
| `src/loop_icp.rs` | Deterministic voxel downsampling, exact-tie flat KD-tree, PCA surface normals, cylindrical directional descriptors, spatial-hash candidate queries, trimmed 4-DoF ICP + point-to-plane Fisher/Hessian observability + inverse consistency + consensus, and 6-DoF Huber point-to-plane registration. |
| `src/assembly.rs` | Pose-corrected cloud transformation, deterministic voxel deduplication, save-time dynamic/outlier map assembly, constraint merging, and sequential bridge selection. |
| `src/online_backend.rs` | Online incremental LIO-SAM pose-graph backend (gauge-anchored sparse Cholesky LM with Huber loops, uncapped voxel submaps, 32-hypothesis 3-step Kabsch-SVD coarse matching, point-to-point SVD ICP + unbounded fitness + overlap/RMSE verification, ambiguity & 4-pose raw-odometry SE(3) cycle consistency, deterministic archive restore) and adaptive resolution-doubling preview voxel accumulator. |

FFI entrypoints live under `src/ffi/{se3,pgo,loop_icp,assembly,online_backend}.rs` with a lean `src/lib.rs` root.

## C ABI Contract

Header: `include/lingtu_map_opt_core.h` (`LT_MAP_OPT_CORE_ABI_VERSION = 2`).

- Non-unwinding `extern "C"` boundary (`catch_unwind` guard on every entry point).
- Entry null, bounds, and `checked_mul`/`checked_add` overflow validation.
- Struct-size probes for all 16 `#[repr(C)]` types and thread-local `lt_map_opt_last_error()`.
- Zero GTSAM, PCL, or Eigen runtime dependencies.

## Build & Test

```bash
cargo test --manifest-path src/kernels/slam/map_opt_core/Cargo.toml --release -- --nocapture
```
