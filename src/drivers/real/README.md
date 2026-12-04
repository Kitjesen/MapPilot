# Real Hardware Drivers

This package holds physical robot and sensor drivers. Normal business modules
should consume their Module ports or native typed contracts, not vendor SDK APIs
directly.

## Native Robot Motion (`src/kernels/drivers/motion_core/`)

- The unified pure-Rust `lingtu_driver` binary reads typed Zenoh `rt/nav/cmd_vel`,
  enforces frame/finite/watchdog/sequence and single-writer rules, and owns status
  plus fail-closed shutdown behavior.
- DOSO/Thunder V4 uses pure-Rust Tonic gRPC (`src/runtime/doso.rs`); Unitree Go2
  uses `src/runtime/go2.rs` with the optional `--features go2` SDK2 bridge.
- `RobotConfig.driver.backend` selects one adapter at build and runtime; Products
  do not encode robot vendor identity.
- Python Host code has no physical motion client. Real motion is owned by the
  Product's native `lingtu_driver` process under `lt-driver.service`.

## `camera/` - Orbbec RGB-D Camera

- `module.py` - `OrbbecNativeCameraModule` (also aliased as `CameraModule`):
  starts/monitors the native C++ capture service and republishes validated SHM
  frames into `color_image`, `depth_image`, `camera_info`, and `alive` ports.
  Registered as `("camera", "orbbec")`.
- `dds_module.py` - `DdsCameraModule`, registered as `("camera", "dds")`,
  reads the native SHM/DDS path. Full image payloads use POSIX SHM by default;
  typed DDS image publishing is opt-in diagnostics, while CameraInfo can
  remain on DDS.
- `native/capture_process.cpp` - native Orbbec SDK capture process.
- `native/camera.cpp`, `native/camera_dds.cpp` - C++ camera and DDS
  publishing sources; `native/shm_frame_ring.hpp` defines the binary SHM ring.
- `native/sdk.cpp` / `sdk.hpp` - C++ SDK wrapper.
- `impl/orbbec/camera.cpp` / `camera.hpp` - Orbbec SDK C++ implementation.
- `build/deps/orbbec-sdk/` - ignored Orbbec SDK package fetched by
  `scripts/build/fetch_orbbec_sdk.sh`.

The camera runtime uses the native capture and SHM/DDS path. Product dataflow
selects the canonical `camera` role with the `orbbec` or `dds` backend.

## LiDAR (`src/kernels/drivers/livox_lidar/`)

- Product LiDAR/IMU ingestion is owned by the pure-Rust `livox_sdk2_stream`
  executable (`src/kernels/drivers/livox_lidar/`), publishing typed Zenoh
  pointcloud and IMU streams directly without a Python LiDAR module.

## IMU ownership

The Livox MID-360 native service publishes LiDAR and IMU DDS topics from one
device connection. There is no separate Python IMU Module or second reader.

## `gnss/` - GNSS Native DDS

- `native/module.hpp` / `module.cpp` - C++ GNSS service boundary.
- `native/dds_module.hpp` / `dds_module.cpp` - C++ DDS publisher for GNSS
  topics (`/gnss/fix`, `/gnss/status`, `/gnss/odom`).
- `native/gnss_dds.cpp` - process entrypoint.
- `native/sdk.hpp` - C++ `FixSample`, `StatusSample`, and `FixType` types.
- `impl/wtrtk980/` - WTRTK-980 serial/NMEA backend (`nmea.cpp`, `serial.cpp`).
- The real GNSS Product uses only this native DDS path.

## Teleop ownership

Field teleop does not use a Python driver Module. The Web panel sends typed
physical velocity intent through Gateway to the native navigation endpoint;
the native endpoint owns arbitration and final safety, and `lingtu_driver` is
the only physical motion writer. See
[`docs/operations.md`](../../../docs/operations.md).
