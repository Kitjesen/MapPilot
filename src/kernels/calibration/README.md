# Calibration Kernel (`src/kernels/calibration/`)

Portable camera-LiDAR calibration math kernel consumed by `tools/calibration/`.

| Crate | Path | Outputs | Role |
| --- | --- | --- | --- |
| `lingtu_camera_lidar_optimizer` | [`camera_lidar_optimizer/`](camera_lidar_optimizer/Cargo.toml) | `rlib`, `cdylib`, `staticlib` | CT-ICP / CT-GICP extrinsic optimization math behind a C ABI boundary. |

See [`tools/calibration/README.md`](../../../tools/calibration/README.md) for calibration procedures and verification.
